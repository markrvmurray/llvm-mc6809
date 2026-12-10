//===-- MC6809CarryMasks.cpp - Unsigned compares as values, no branch ------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 IR pass that keeps the value of an unsigned
// compare out of branches.
//
// An unsigned compare leaves its answer in the carry, and a 0/1 or 0/-1 byte
// comes from the carry with no branch (`ldb #0 ; rolb`, `ldb #0 ; sbcb #0`;
// see ConditionalImm's inserter). This target has no select instruction, so
// CodeGenPrepare makes every select a branch: `x | -(a < b)`, which
// InstCombine writes `select (a < b), -1, x`, branched on the data. A loop
// over secrets must not (timingsafe_memcmp), and the branch is no shorter.
// So, for a select of a byte or a word on an unsigned compare of a byte or a
// word:
//
//     select c, -1, x  ->  or  (sext c), x
//     select c, x, -1  ->  or  (sext !c), x
//     select c, x, 0   ->  and (sext c), x
//     select c, 0, x   ->  and (sext !c), x
//
// And the compare is put the way the carry answers it: `a > b` and `a <= b`
// test C or Z, so between two values they become `b < a` and `b >= a`, and
// against a constant k, `a >= k+1` and `a < k+1` -- where every use of the
// compare is an extension, as the selects above leave it.
//
// X is frozen: where the select picks the constant, X may be poison, and the
// OR or AND would be poison too.
//
// A select of i1 is `a && b` or `a || b`, and is not made a mask: a mask
// would make both compares values where branches do better (a byte chosen
// by a range test in a loop). A branch on one is split here into a branch
// on each, as the IRTranslator would split it, before CodeGenPrepare makes
// the select a diamond of 0/1 values to test (`p >= lo && p < hi` in the
// _chk functions). B is branched on only where the select would read it, so
// nothing need be frozen. The same where the branch is on more conditions
// of the same kind and the select is one of them (`c | (a || b)`, the way
// out of strncmp's loop, where the 0/1 value was a flag stored every pass):
// the first branch is on the rest with A in the select's place. Likewise a select on one, choosing two other
// values, becomes a select on each compare (`select (a && b), x, y` is
// `select a, (select b, x, y), y`), which CodeGenPrepare makes a branch on
// each compare, where it would otherwise test a 0/1 value made from the
// first (memset_probe's check loop).
//
// Runs last before CodeGenPrepare, after every InstCombine, which would undo
// the rewrite.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/Analysis/ValueTracking.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Instructions.h"
#include "llvm/IR/PatternMatch.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"
#include "llvm/Support/CommandLine.h"

#define DEBUG_TYPE "mc6809-carry-masks"

using namespace llvm;
using namespace llvm::PatternMatch;

STATISTIC(NumSelects, "Selects on an unsigned compare made a mask");
STATISTIC(NumTurned, "Unsigned compares turned to test the carry");
STATISTIC(NumSplit, "Branches and selects on a logical AND or OR split in two");
STATISTIC(NumRewritten, "Equality and signed compares made unsigned for the carry");

static cl::opt<bool> EnableEqSignedMasks("mc6809-carry-masks-eq-signed", cl::init(true), cl::Hidden, cl::desc("Make byte equality and signed compares, and bools, masks or values from the carry too"));

static cl::opt<unsigned> EqSignedMaxWidth("mc6809-carry-masks-eq-signed-width", cl::init(8), cl::Hidden, cl::desc("Widest equality or signed compare, and mask, made from the carry (8 or 16)"));

static cl::opt<bool> EnableCarryMasks("mc6809-enable-carry-masks", cl::init(true), cl::Hidden, cl::desc("Make a select on an unsigned compare a mask, with no branch"));

namespace {

struct MC6809CarryMasks : public FunctionPass {
  static char ID;

  MC6809CarryMasks() : FunctionPass(ID) { initializeMC6809CarryMasksPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &) const override {}

  StringRef getPassName() const override { return "MC6809 Carry Masks"; }
};

// The split of a branch on several conditions, by itself: run ahead of the
// loop strength reducer, which chooses how a loop's count is stepped and
// tested. A test of the count that is one condition of several is tied to
// the others' block, and the count is tested there as it was before its
// step, a copy of it kept for the purpose; in a block of its own the test
// follows the step (`leay -1,y ; beq`). The passes between may join
// conditions again, so the whole pass still runs last.
struct MC6809SplitLogicalBranches : public FunctionPass {
  static char ID;

  MC6809SplitLogicalBranches() : FunctionPass(ID) { initializeMC6809SplitLogicalBranchesPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &) const override {}

  StringRef getPassName() const override { return "MC6809 Split Logical Branches"; }
};

} // namespace

// An unsigned compare of a byte, a word or a pointer.
static ICmpInst *unsignedCompare(Value *V) {
  auto *C = dyn_cast<ICmpInst>(V);
  if (!C || !C->isUnsigned() || !C->isRelational())
    return nullptr;
  Type *Ty = C->getOperand(0)->getType();
  if (Ty->isPointerTy() || (Ty->isIntegerTy() && Ty->getIntegerBitWidth() <= 16))
    return C;
  return nullptr;
}

// An equality or signed compare of a byte, which the carry does
// not answer, as the unsigned compare that it is (a new instruction before
// InsertPt): `a == b` is `(a - b) <u 1`, `a != b` is `(a - b) >=u 1`, and a
// signed order is the unsigned order with both sign bits flipped (by adding
// 0x80, folded into a constant operand). Null for anything else.
static ICmpInst *asUnsignedCompare(Value *V, Instruction *InsertPt) {
  auto *C = dyn_cast<ICmpInst>(V);
  if (!EnableEqSignedMasks || !C || C->isUnsigned())
    return nullptr;
  // Bytes only: a word's exclusive or, or its sign flips, and the 16-bit
  // AND or OR a word mask then takes (through the stack, on the 6809) cost
  // more than the branch they replace.
  auto *IT = dyn_cast<IntegerType>(C->getOperand(0)->getType());
  if (!IT || IT->getBitWidth() < 8 || IT->getBitWidth() > EqSignedMaxWidth)
    return nullptr;
  IRBuilder<> B(InsertPt);
  Value *L = C->getOperand(0), *R = C->getOperand(1);
  ICmpInst::Predicate P = C->getPredicate();
  Value *NewL, *NewR;
  ICmpInst::Predicate NewP;
  // A difference and a sum rather than exclusive ors: the 6309 can add to
  // and subtract from E and F, which have no EOR.
  if (C->isEquality()) {
    NewL = match(R, m_Zero()) ? L : B.CreateSub(L, R, C->getName() + ".x");
    NewR = ConstantInt::get(IT, 1);
    NewP = P == ICmpInst::ICMP_EQ ? ICmpInst::ICMP_ULT : ICmpInst::ICMP_UGE;
  } else {
    Constant *Sign = ConstantInt::get(IT, APInt::getSignMask(IT->getBitWidth()));
    NewL = B.CreateAdd(L, Sign, L->getName() + ".f");
    NewR = B.CreateAdd(R, Sign, R->getName() + ".f");
    NewP = ICmpInst::getUnsignedPredicate(P);
  }
  return cast<ICmpInst>(B.CreateICmp(NewP, NewL, NewR, C->getName() + ".u"));
}

// Make C test the carry (ULT or UGE), if every use of it is an extension.
static bool turnToCarry(ICmpInst &C) {
  ICmpInst::Predicate P = C.getPredicate();
  if (P != ICmpInst::ICMP_UGT && P != ICmpInst::ICMP_ULE)
    return false;
  if (!all_of(C.users(), [](User *U) { return isa<SExtInst>(U) || isa<ZExtInst>(U); }))
    return false;
  Value *L = C.getOperand(0), *R = C.getOperand(1);
  const APInt *K;
  if (match(R, m_APInt(K))) {
    // a > k is a >= k+1; a <= k is a < k+1. (k is not the maximum: that
    // compare would have folded to a constant.)
    if (K->isMaxValue())
      return false;
    C.setPredicate(P == ICmpInst::ICMP_UGT ? ICmpInst::ICMP_UGE : ICmpInst::ICMP_ULT);
    C.setOperand(1, ConstantInt::get(R->getType(), *K + 1));
  } else if (isa<Constant>(L)) {
    return false;
  } else {
    C.swapOperands(); // b < a, b >= a
  }
  ++NumTurned;
  return true;
}

// The select to split a branch on Cond at, with its kind and operands:
// Cond itself where it is `select i1 A, B, false` (A && B) or `select i1 A,
// true, B` (A || B), or such a select among the conditions that plain
// `and`s (for &&) or `or`s (for ||) join into Cond, the first of them in
// order. Everything on the way is used only there, as the split rewrites
// it.
static SelectInst *logicalSelectIn(Value *Cond, bool &IsAnd, Value *&A, Value *&B) {
  if (!Cond->hasOneUse() || !Cond->getType()->isIntegerTy(1))
    return nullptr;
  if (auto *S = dyn_cast<SelectInst>(Cond)) {
    IsAnd = match(S, m_LogicalAnd(m_Value(A), m_Value(B)));
    return IsAnd || match(S, m_LogicalOr(m_Value(A), m_Value(B))) ? S : nullptr;
  }
  auto *Op = dyn_cast<BinaryOperator>(Cond);
  if (!Op || (Op->getOpcode() != Instruction::And && Op->getOpcode() != Instruction::Or))
    return nullptr;
  IsAnd = Op->getOpcode() == Instruction::And;
  SmallVector<Value *, 4> Work{Op->getOperand(1), Op->getOperand(0)};
  while (!Work.empty()) {
    Value *V = Work.pop_back_val();
    if (!V->hasOneUse())
      continue;
    if (auto *S = dyn_cast<SelectInst>(V)) {
      if (IsAnd ? match(S, m_LogicalAnd(m_Value(A), m_Value(B))) : match(S, m_LogicalOr(m_Value(A), m_Value(B))))
        return S;
    } else if (auto *Inner = dyn_cast<BinaryOperator>(V); Inner && Inner->getOpcode() == Op->getOpcode()) {
      Work.push_back(Inner->getOperand(1));
      Work.push_back(Inner->getOperand(0));
    }
  }
  return nullptr;
}

// Split each branch on A && B or A || B, written as a select, into a
// branch on A and, in a new block, one on B. Where the select is one of
// several conditions joined by plain `and`s or `or`s of its kind, the first
// branch is on all of them with A in the select's place: for `or`, any of
// them true settles it as before, and with all of them false the answer is
// B's, which is read only then, as the select read it.
static bool splitLogicalBranches(Function &F) {
  bool Changed = false;
  SmallVector<CondBrInst *, 16> Work;
  for (BasicBlock &BB : F)
    if (auto *Br = dyn_cast<CondBrInst>(BB.getTerminator()))
      Work.push_back(Br);
  while (!Work.empty()) {
    CondBrInst *Br = Work.pop_back_val();
    Value *A, *B;
    bool IsAnd;
    SelectInst *S = logicalSelectIn(Br->getCondition(), IsAnd, A, B);
    if (!S)
      continue;
    BasicBlock *BB = Br->getParent(), *T = Br->getSuccessor(0), *E = Br->getSuccessor(1);
    if (T == E)
      continue;
    // A && B: A false goes to E, else B decides. A || B: A true goes to T.
    // The successor A can reach directly gains the new block as a second
    // way in, with the values it had from BB; the other is now reached
    // only from the new block.
    BasicBlock *Shared = IsAnd ? E : T, *Moved = IsAnd ? T : E;
    BasicBlock *NB = BasicBlock::Create(F.getContext(), BB->getName() + ".rhs", &F, BB->getNextNode());
    auto *NBr = CondBrInst::Create(B, T, E, NB);
    NBr->setDebugLoc(Br->getDebugLoc());
    for (PHINode &P : Shared->phis())
      P.addIncoming(P.getIncomingValueForBlock(BB), NB);
    for (PHINode &P : Moved->phis())
      P.replaceIncomingBlockWith(BB, NB);
    // A takes the select's place, as the condition or among the others.
    S->replaceAllUsesWith(A);
    auto *ABr = CondBrInst::Create(Br->getCondition(), IsAnd ? NB : T, IsAnd ? E : NB, Br->getIterator());
    ABr->setDebugLoc(Br->getDebugLoc());
    Br->eraseFromParent();
    S->eraseFromParent();
    Work.push_back(ABr);
    Work.push_back(NBr);
    ++NumSplit;
    Changed = true;
  }
  return Changed;
}

// Split each select whose condition is `A && B` or `A || B` (a select of
// i1 used only there) into a select on A of a select on B.
static bool splitLogicalSelects(Function &F) {
  bool Changed = false;
  SmallVector<SelectInst *, 16> Work;
  for (Instruction &I : instructions(F))
    if (auto *S = dyn_cast<SelectInst>(&I); S && !S->getType()->isIntegerTy(1))
      Work.push_back(S);
  while (!Work.empty()) {
    SelectInst *S = Work.pop_back_val();
    auto *C = dyn_cast<SelectInst>(S->getCondition());
    if (!C || !C->hasOneUse() || !C->getType()->isIntegerTy(1))
      continue;
    Value *A, *B;
    bool IsAnd;
    if (match(C, m_LogicalAnd(m_Value(A), m_Value(B))))
      IsAnd = true;
    else if (match(C, m_LogicalOr(m_Value(A), m_Value(B))))
      IsAnd = false;
    else
      continue;
    Value *X = S->getTrueValue(), *Y = S->getFalseValue();
    IRBuilder<> Bld(S);
    // A && B ? X : Y  is  A ? (B ? X : Y) : Y
    // A || B ? X : Y  is  A ? X : (B ? X : Y)
    auto *Inner = cast<SelectInst>(Bld.CreateSelect(B, X, Y, S->getName() + ".rhs"));
    S->setCondition(A);
    S->setOperand(IsAnd ? 1 : 2, Inner);
    C->eraseFromParent();
    Work.push_back(S);
    Work.push_back(Inner);
    ++NumSplit;
    Changed = true;
  }
  return Changed;
}

bool MC6809CarryMasks::runOnFunction(Function &F) {
  if (!EnableCarryMasks || skipFunction(F))
    return false;
  bool Changed = splitLogicalBranches(F);
  Changed |= splitLogicalSelects(F);
  // An equality or signed compare whose value is only extended: the
  // unsigned compare that it is, which the carry answers.
  for (Instruction &I : make_early_inc_range(instructions(F)))
    if (auto *C = dyn_cast<ICmpInst>(&I); C && !C->use_empty() && all_of(C->users(), [](User *U) { return isa<SExtInst>(U) || isa<ZExtInst>(U); }))
      if (ICmpInst *U = asUnsignedCompare(C, C)) {
        C->replaceAllUsesWith(U);
        C->eraseFromParent();
        ++NumRewritten;
        Changed = true;
      }
  SmallVector<SelectInst *, 16> Selects;
  for (Instruction &I : instructions(F))
    if (auto *S = dyn_cast<SelectInst>(&I))
      if (auto *IT = dyn_cast<IntegerType>(S->getType()); IT && IT->getBitWidth() >= 8 && IT->getBitWidth() <= 16)
        Selects.push_back(S);
  for (SelectInst *S : Selects) {
    Value *T = S->getTrueValue(), *E = S->getFalseValue();
    // Only the mask shapes: a constant -1 or 0 on one side.
    if (!match(T, m_AllOnes()) && !match(E, m_AllOnes()) && !match(E, m_Zero()) && !match(T, m_Zero()))
      continue;
    Value *Cond = S->getCondition();
    Value *OrigCond = Cond;
    auto *C = unsignedCompare(Cond);
    // A bool that is no compare (an argument, a loaded flag): its 0 or -1 is
    // its negation, `negb`.
    bool IsBool = EnableEqSignedMasks && !C && !isa<CmpInst>(Cond) && !isa<SelectInst>(Cond) && S->getType()->getIntegerBitWidth() <= EqSignedMaxWidth;
    if (!C && !IsBool) {
      if (S->getType()->getIntegerBitWidth() > EqSignedMaxWidth)
        continue;
      C = asUnsignedCompare(Cond, S);
      if (!C)
        continue;
      ++NumRewritten;
    }
    bool Or;
    bool Invert;
    Value *X;
    if (match(T, m_AllOnes()))
      Or = true, Invert = false, X = E;
    else if (match(E, m_AllOnes()))
      Or = true, Invert = true, X = T;
    else if (match(E, m_Zero()))
      Or = false, Invert = false, X = T;
    else if (match(T, m_Zero()))
      Or = false, Invert = true, X = E;
    else
      continue;
    IRBuilder<> B(S);
    if (IsBool) {
      if (!isGuaranteedNotToBePoison(X))
        X = B.CreateFreeze(X, X->getName() + ".fr");
      Value *Bit = Cond;
      if (Invert)
        Bit = B.CreateNot(Bit, Cond->getName() + ".not");
      Value *Mask = B.CreateNeg(B.CreateZExt(Bit, S->getType()), S->getName() + ".mask");
      Value *New = Or ? B.CreateOr(Mask, X) : B.CreateAnd(Mask, X);
      New->takeName(S);
      S->replaceAllUsesWith(New);
      S->eraseFromParent();
      ++NumSelects;
      Changed = true;
      continue;
    }
    Cond = C;
    if (Invert) {
      // A compare of its own, the other way: the original may have other
      // uses (a branch) that want it as it is.
      auto *NC = cast<ICmpInst>(C->clone());
      NC->setPredicate(C->getInversePredicate());
      NC->insertBefore(S->getIterator());
      NC->setName(C->getName() + ".inv");
      Cond = NC;
    }
    if (!isGuaranteedNotToBePoison(X))
      X = B.CreateFreeze(X, X->getName() + ".fr");
    Value *Mask = B.CreateSExt(Cond, S->getType(), S->getName() + ".mask");
    Value *New = Or ? B.CreateOr(Mask, X) : B.CreateAnd(Mask, X);
    New->takeName(S);
    S->replaceAllUsesWith(New);
    S->eraseFromParent();
    if (C->use_empty())
      C->eraseFromParent();
    if (auto *OC = dyn_cast<Instruction>(OrigCond); OC && OC != C && OC->use_empty())
      OC->eraseFromParent();
    ++NumSelects;
    Changed = true;
  }
  for (Instruction &I : make_early_inc_range(instructions(F)))
    if (auto *C = dyn_cast<ICmpInst>(&I); C && unsignedCompare(C))
      Changed |= turnToCarry(*C);
  return Changed;
}

bool MC6809SplitLogicalBranches::runOnFunction(Function &F) {
  if (!EnableCarryMasks || skipFunction(F))
    return false;
  return splitLogicalBranches(F);
}

char MC6809CarryMasks::ID = 0;
char MC6809SplitLogicalBranches::ID = 0;

INITIALIZE_PASS(MC6809CarryMasks, DEBUG_TYPE, "MC6809: unsigned compares as values, no branch", false, false)

INITIALIZE_PASS(MC6809SplitLogicalBranches, "mc6809-split-logical-branches", "MC6809: a branch on several conditions is a branch on each", false, false)

FunctionPass *llvm::createMC6809CarryMasksPass() { return new MC6809CarryMasks(); }

FunctionPass *llvm::createMC6809SplitLogicalBranchesPass() { return new MC6809SplitLogicalBranches(); }
