//===-- MC6809CompareAfterStep.cpp - Compare a count after its step -------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A loop that steps its count and tests it at the bottom
//
//     do { ...; i += 10; } while (i < 340);
//
// arrives here comparing the count as it was before the step:
//
//     %next = add nsw i16 %i, 10
//     %more = icmp slt i16 %i, 330
//
// InstCombine takes the step off the constant, which leaves the compare one
// operation nearer its inputs. But the count before the step and the count
// after it are then both wanted at once, and need a register each:
//
//     tfr x,d ; addd #10 ; cmpx #330 ; ... ; tfr d,x
//
// Where the compare and the step are all that use the count, the compare is
// made of the stepped count here, and the count stays in one register:
//
//     addd #10 ; cmpd #340
//
// The two compares agree when neither the step nor the new constant wraps:
// always for equality, by the step's `nsw` for a signed order and by its
// `nuw` for an unsigned one. A compare with zero is left as it is, since the
// flags of whatever made the count often answer it for nothing; so is the
// compare of a `long`, which has no register to itself either way.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"

#define DEBUG_TYPE "mc6809-compare-after-step"

using namespace llvm;

STATISTIC(NumCompares, "Compares of a count moved to after its step");

namespace {

struct MC6809CompareAfterStep : public FunctionPass {
  static char ID;

  MC6809CompareAfterStep() : FunctionPass(ID) { initializeMC6809CompareAfterStepPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override { AU.setPreservesCFG(); }

  StringRef getPassName() const override { return "MC6809 Compare After Step"; }
};

} // namespace

// The constant the stepped count is compared with, and the predicate, such
// that the answer is the one `Cmp` gives for the count before the step.
static std::optional<std::pair<CmpInst::Predicate, APInt>> afterStep(const ICmpInst &Cmp, const BinaryOperator &Step, const APInt &With, const APInt &By) {
  const CmpInst::Predicate Pred = Cmp.getPredicate();
  if (ICmpInst::isEquality(Pred))
    return std::make_pair(Pred, With + By);
  // Two values of the same sign are in the same order signed and unsigned.
  SmallVector<CmpInst::Predicate, 2> Orders = {Pred};
  if (Cmp.hasSameSign())
    Orders.push_back(ICmpInst::isSigned(Pred) ? ICmpInst::getUnsignedPredicate(Pred) : ICmpInst::getSignedPredicate(Pred));
  for (CmpInst::Predicate Order : Orders) {
    bool Wraps = false;
    APInt Sum = ICmpInst::isSigned(Order) ? With.sadd_ov(By, Wraps) : With.uadd_ov(By, Wraps);
    if (!Wraps && (ICmpInst::isSigned(Order) ? Step.hasNoSignedWrap() : Step.hasNoUnsignedWrap()))
      return std::make_pair(Order, Sum);
  }
  return std::nullopt;
}

bool MC6809CompareAfterStep::runOnFunction(Function &F) {
  if (skipFunction(F))
    return false;
  SmallVector<ICmpInst *, 8> Compares;
  for (Instruction &I : instructions(F))
    if (auto *Cmp = dyn_cast<ICmpInst>(&I))
      Compares.push_back(Cmp);
  bool Changed = false;
  for (ICmpInst *Cmp : Compares) {
    Value *Count = Cmp->getOperand(0);
    auto *With = dyn_cast<ConstantInt>(Cmp->getOperand(1));
    if (!With || With->isZero() || isa<Constant>(Count) || !Count->hasNUses(2))
      continue;
    // A count wider than a register is in memory before its step and after
    // it, and there is no copy to save.
    if (With->getBitWidth() > 16)
      continue;
    // The count's other use: its step, in the same block.
    BinaryOperator *Step = nullptr;
    for (User *U : Count->users())
      if (U != Cmp)
        Step = dyn_cast<BinaryOperator>(U);
    if (!Step || Step->getOpcode() != Instruction::Add || Step->getParent() != Cmp->getParent() || Step->getOperand(0) != Count)
      continue;
    auto *By = dyn_cast<ConstantInt>(Step->getOperand(1));
    if (!By || By->isZero())
      continue;
    auto After = afterStep(*Cmp, *Step, With->getValue(), By->getValue());
    if (!After)
      continue;
    if (!Step->comesBefore(Cmp))
      Step->moveBefore(Cmp->getIterator());
    auto *Stepped = new ICmpInst(Cmp->getIterator(), After->first, Step, ConstantInt::get(With->getType(), After->second));
    Stepped->setDebugLoc(Cmp->getDebugLoc());
    Stepped->takeName(Cmp);
    Cmp->replaceAllUsesWith(Stepped);
    Cmp->eraseFromParent();
    ++NumCompares;
    Changed = true;
  }
  return Changed;
}

char MC6809CompareAfterStep::ID = 0;

INITIALIZE_PASS(MC6809CompareAfterStep, DEBUG_TYPE, "MC6809: compare a count after its step", false, false)

FunctionPass *llvm::createMC6809CompareAfterStepPass() { return new MC6809CompareAfterStep(); }
