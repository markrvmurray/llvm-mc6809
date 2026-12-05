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
// So, for a select on an unsigned compare of a byte or a word:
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

static cl::opt<bool> EnableCarryMasks("mc6809-enable-carry-masks", cl::init(true), cl::Hidden, cl::desc("Make a select on an unsigned compare a mask, with no branch"));

namespace {

struct MC6809CarryMasks : public FunctionPass {
  static char ID;

  MC6809CarryMasks() : FunctionPass(ID) { initializeMC6809CarryMasksPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override { AU.setPreservesCFG(); }

  StringRef getPassName() const override { return "MC6809 Carry Masks"; }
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

bool MC6809CarryMasks::runOnFunction(Function &F) {
  if (!EnableCarryMasks || skipFunction(F))
    return false;
  bool Changed = false;
  SmallVector<SelectInst *, 16> Selects;
  for (Instruction &I : instructions(F))
    if (auto *S = dyn_cast<SelectInst>(&I))
      if (auto *IT = dyn_cast<IntegerType>(S->getType()); IT && IT->getBitWidth() <= 16 && unsignedCompare(S->getCondition()))
        Selects.push_back(S);
  for (SelectInst *S : Selects) {
    auto *C = unsignedCompare(S->getCondition());
    Value *T = S->getTrueValue(), *E = S->getFalseValue();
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
    Value *Cond = C;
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
    ++NumSelects;
    Changed = true;
  }
  for (Instruction &I : make_early_inc_range(instructions(F)))
    if (auto *C = dyn_cast<ICmpInst>(&I); C && unsignedCompare(C))
      Changed |= turnToCarry(*C);
  return Changed;
}

char MC6809CarryMasks::ID = 0;

INITIALIZE_PASS(MC6809CarryMasks, DEBUG_TYPE, "MC6809: unsigned compares as values, no branch", false, false)

FunctionPass *llvm::createMC6809CarryMasksPass() { return new MC6809CarryMasks(); }
