//===-- MC6809NarrowLogic.cpp - Byte-wide logic on byte-sized values ------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 IR pass that computes in bytes a web of
// logical operations and phis whose every value fits in a signed byte.
//
// C does its arithmetic in int, 16 bits here, and a loop that keeps flags or
// masks in ints carries them in 16-bit phis even when every value is 0, 1 or
// -1:
//
//     int res = 0, done = 0;
//     for (...) { int lt = (a[i] - b[i]) >> 8, gt = ...;
//                 res |= (lt - gt) & ~done; done |= lt | gt; }
//
// InstCombine does not narrow a phi whose incoming values are not all
// extensions, and a loop-carried value never is. On the 6809 every 16-bit
// operation is two byte operations, or one in D, which the loop then cannot
// use for anything else; timingsafe_memcmp's loop was about 60 instructions.
//
// AND, OR and XOR commute with truncation, and of values that are sign
// extensions of bytes give sign extensions of bytes. So a web of phis and
// those operations, all of one integer type wider than a byte, whose inputs
// from outside -- constants, and values with enough sign bits -- each fit in
// a signed byte, has every value fitting in a signed byte, and can be
// computed in i8: each input truncated, each value used outside the web
// sign-extended once, where those uses are.
//
// Only a web that carries a value round a loop is narrowed: there the work
// saved is done on every iteration. Straight-line logic is left to
// InstCombine and the legalizer; narrowed, its values would only be
// extended back for their uses.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SetVector.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/ValueTracking.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"
#include "llvm/Support/CommandLine.h"

#include <functional>

#define DEBUG_TYPE "mc6809-narrow-logic"

using namespace llvm;

STATISTIC(NumWebs, "Webs of phis and logical operations computed in bytes");
STATISTIC(NumNarrowed, "Phis and logical operations computed in bytes");

static cl::opt<bool> EnableNarrowLogic("mc6809-enable-narrow-logic", cl::init(true), cl::Hidden, cl::desc("Compute in bytes a web of phis and logical operations whose values fit in a signed byte"));

namespace {

struct MC6809NarrowLogic : public FunctionPass {
  static char ID;

  MC6809NarrowLogic() : FunctionPass(ID) { initializeMC6809NarrowLogicPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<DominatorTreeWrapperPass>();
    AU.addRequired<LoopInfoWrapperPass>();
    AU.addPreserved<DominatorTreeWrapperPass>();
    AU.addPreserved<LoopInfoWrapperPass>();
    AU.setPreservesCFG();
  }

  StringRef getPassName() const override { return "MC6809 Narrow Logic"; }

private:
  bool gatherWeb(PHINode &Root, bool Users, SetVector<Instruction *> &Web);
  bool narrowWeb(PHINode &Root, SmallPtrSetImpl<Instruction *> &Seen);

  const DataLayout *DL = nullptr;
  DominatorTree *DT = nullptr;
  LoopInfo *LI = nullptr;
};

} // namespace

// A member of a web: a phi, or an AND, OR or XOR, of the web's type.
static bool isWebKind(const Value *V, Type *Ty) {
  if (V->getType() != Ty)
    return false;
  if (isa<PHINode>(V))
    return true;
  if (const auto *BO = dyn_cast<BinaryOperator>(V))
    return BO->getOpcode() == Instruction::And || BO->getOpcode() == Instruction::Or || BO->getOpcode() == Instruction::Xor;
  return false;
}

// Gather the web from Root: everything of the web's kinds reached through
// operands, and, if Users, through uses too -- a loop's exit phi, so that
// the value leaves in a byte and is extended once, outside the loop, and
// the logic on a second value carried beside it. False if an input does
// not fit in a signed byte.
bool MC6809NarrowLogic::gatherWeb(PHINode &Root, bool Users, SetVector<Instruction *> &Web) {
  auto *Ty = cast<IntegerType>(Root.getType());
  unsigned BW = Ty->getBitWidth();
  SmallVector<Instruction *, 16> Work{&Root};
  while (!Work.empty()) {
    Instruction *I = Work.pop_back_val();
    if (!Web.insert(I))
      continue;
    if (Users)
      for (User *U : I->users())
        if (isWebKind(U, Ty))
          Work.push_back(cast<Instruction>(U));
    for (Value *Op : I->operands()) {
      if (isWebKind(Op, Ty)) {
        Work.push_back(cast<Instruction>(Op));
        continue;
      }
      // An input: a byte's worth, sign-extended.
      if (auto *C = dyn_cast<ConstantInt>(Op)) {
        if (!C->getValue().isSignedIntN(8))
          return false;
        continue;
      }
      if (isa<PoisonValue>(Op) || isa<UndefValue>(Op))
        return false;
      // Its truncation goes after it, which a terminator (invoke) has not.
      if (auto *In = dyn_cast<Instruction>(Op); In && In->isTerminator())
        return false;
      if (ComputeNumSignBits(Op, *DL, nullptr, I, DT) < BW - 7)
        return false;
    }
  }
  return true;
}

// Whether an operation of the web reaches itself through the web's
// operands: a value computed round a loop (in SSA the cycle passes a phi).
static bool carriesRoundLoop(const SetVector<Instruction *> &Web) {
  for (Instruction *I : Web) {
    if (!isa<BinaryOperator>(I))
      continue;
    SmallPtrSet<const Instruction *, 16> Visited;
    SmallVector<const Instruction *, 16> Work{I};
    while (!Work.empty()) {
      const Instruction *J = Work.pop_back_val();
      for (const Value *Op : J->operands()) {
        auto *In = dyn_cast<Instruction>(Op);
        if (!In || !Web.contains(In))
          continue;
        if (In == I)
          return true;
        if (Visited.insert(In).second)
          Work.push_back(In);
      }
    }
  }
  return false;
}

bool MC6809NarrowLogic::narrowWeb(PHINode &Root, SmallPtrSetImpl<Instruction *> &Seen) {
  auto *Ty = cast<IntegerType>(Root.getType());
  Type *I8 = Type::getInt8Ty(Root.getContext());

  // The web with the operations that take its values; failing that,
  // without.
  SetVector<Instruction *> Web;
  if (!gatherWeb(Root, /*Users=*/true, Web)) {
    Web.clear();
    // A phi in a web that failed may yet root one that does not reach
    // the failing input: only the root is done with.
    if (!gatherWeb(Root, /*Users=*/false, Web)) {
      Seen.insert(&Root);
      return false;
    }
  }
  Seen.insert_range(Web);

  // Only a web that carries a value round a loop: there the 16-bit work it
  // saves is done on every iteration. Straight-line flags narrowed would
  // be extended back for their uses, at no gain or a loss.
  if (!carriesRoundLoop(Web))
    return false;

  // Uses outside the web take the byte sign-extended, once per value, where
  // the uses are: in the block that dominates them all, before the first
  // of them there. A value carried round a loop and used after it is then
  // extended after it, not on every iteration.
  struct Extension {
    Instruction *Value;
    BasicBlock *At;
    SmallVector<Use *, 8> Uses;
  };
  SmallVector<Extension, 8> Extensions;
  for (Instruction *I : Web) {
    Extension E{I, nullptr, {}};
    for (Use &U : I->uses()) {
      auto *User = cast<Instruction>(U.getUser());
      if (Web.contains(User))
        continue;
      E.Uses.push_back(&U);
      // A phi uses its value at the end of the incoming block.
      BasicBlock *BB = isa<PHINode>(User) ? cast<PHINode>(User)->getIncomingBlock(U) : User->getParent();
      E.At = E.At ? DT->findNearestCommonDominator(E.At, BB) : BB;
    }
    if (!E.Uses.empty())
      Extensions.push_back(std::move(E));
  }
  // And none inside a loop the web carries its values round: a value used
  // in 16 bits on every iteration would be extended on every iteration,
  // costing what the bytes save (scanf's format flags).
  for (Instruction *I : Web)
    if (auto *P = dyn_cast<PHINode>(I); P && LI->isLoopHeader(P->getParent())) {
      const Loop *L = LI->getLoopFor(P->getParent());
      if (any_of(Extensions, [&](const Extension &E) { return L->contains(E.At); }))
        return false;
    }

  // The byte-wide copies: phis first, filled in once every value has one.
  // Each input is truncated once, where it is defined; the GlobalISel
  // combiner folds a truncation of an extension.
  DenseMap<Value *, Value *> Narrow;
  Function &F = *Root.getFunction();
  auto Leaf = [&](Value *V) -> Value * {
    if (auto *C = dyn_cast<ConstantInt>(V))
      return ConstantInt::get(I8, C->getValue().trunc(8));
    auto It = Narrow.find(V);
    if (It != Narrow.end())
      return It->second;
    BasicBlock::iterator At;
    if (auto *Def = dyn_cast<Instruction>(V))
      At = isa<PHINode>(Def) ? Def->getParent()->getFirstInsertionPt() : std::next(Def->getIterator());
    else
      At = F.getEntryBlock().getFirstInsertionPt();
    IRBuilder<> B(&*At);
    Value *T = B.CreateTrunc(V, I8, V->getName() + ".b");
    Narrow[V] = T;
    return T;
  };
  for (Instruction *I : Web)
    if (auto *P = dyn_cast<PHINode>(I))
      Narrow[P] = PHINode::Create(I8, P->getNumIncomingValues(), P->getName() + ".b", P->getIterator());
  // Each operation's copy goes where the operation is, so it is dominated
  // by its operands' copies as the operation is by its operands.
  std::function<Value *(Value *)> Get = [&](Value *V) -> Value * {
    auto It = Narrow.find(V);
    if (It != Narrow.end())
      return It->second;
    if (auto *BO = dyn_cast<BinaryOperator>(V); BO && Web.contains(BO)) {
      Value *L = Get(BO->getOperand(0)), *R = Get(BO->getOperand(1));
      auto *New = BinaryOperator::Create(BO->getOpcode(), L, R, BO->getName() + ".b", BO->getIterator());
      Narrow[BO] = New;
      return New;
    }
    return Leaf(V);
  };
  for (Instruction *I : Web)
    if (isa<BinaryOperator>(I))
      Get(I);
  for (Instruction *I : Web)
    if (auto *P = dyn_cast<PHINode>(I)) {
      auto *NP = cast<PHINode>(Narrow[P]);
      for (unsigned K = 0, E = P->getNumIncomingValues(); K != E; ++K) {
        BasicBlock *BB = P->getIncomingBlock(K);
        NP->addIncoming(Get(P->getIncomingValue(K)), BB);
      }
    }

  for (Extension &E : Extensions) {
    auto *N = cast<Instruction>(Narrow[E.Value]);
    Instruction *Before = E.At->getTerminator();
    for (Use *U : E.Uses) {
      auto *User = cast<Instruction>(U->getUser());
      if (!isa<PHINode>(User) && User->getParent() == E.At && User->comesBefore(Before))
        Before = User;
    }
    // The definition dominates its uses, so it comes first in its block;
    // and a phi is never Before: phi users are placed at a terminator.
    assert((E.At != N->getParent() || N->comesBefore(Before)) && "extension above its byte");
    IRBuilder<> B(Before);
    Value *Ext = B.CreateSExt(N, Ty, E.Value->getName() + ".x");
    for (Use *U : E.Uses)
      U->set(Ext);
  }
  for (Instruction *I : Web)
    I->dropAllReferences();
  for (Instruction *I : Web)
    I->eraseFromParent();
  ++NumWebs;
  NumNarrowed += Web.size();
  return true;
}

bool MC6809NarrowLogic::runOnFunction(Function &F) {
  if (!EnableNarrowLogic || skipFunction(F))
    return false;
  DL = &F.getDataLayout();
  DT = &getAnalysis<DominatorTreeWrapperPass>().getDomTree();
  LI = &getAnalysis<LoopInfoWrapperPass>().getLoopInfo();
  bool Changed = false;
  SmallPtrSet<Instruction *, 32> Seen;
  SmallVector<PHINode *, 16> Phis;
  for (BasicBlock &BB : F)
    for (PHINode &P : BB.phis())
      if (auto *IT = dyn_cast<IntegerType>(P.getType()); IT && IT->getBitWidth() > 8)
        Phis.push_back(&P);
  for (PHINode *P : Phis)
    if (!Seen.count(P))
      Changed |= narrowWeb(*P, Seen);
  return Changed;
}

char MC6809NarrowLogic::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809NarrowLogic, DEBUG_TYPE, "MC6809: byte-wide logic on byte-sized values", false, false)
INITIALIZE_PASS_DEPENDENCY(DominatorTreeWrapperPass)
INITIALIZE_PASS_DEPENDENCY(LoopInfoWrapperPass)
INITIALIZE_PASS_END(MC6809NarrowLogic, DEBUG_TYPE, "MC6809: byte-wide logic on byte-sized values", false, false)

FunctionPass *llvm::createMC6809NarrowLogicPass() { return new MC6809NarrowLogic(); }
