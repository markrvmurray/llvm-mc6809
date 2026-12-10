//===-- MC6809BranchConditionValues.cpp - A tested condition's known value -===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A condition a branch has tested is known on each of its edges: true on
// one, false on the other. Where a block reached from both uses it again,
// the comparison is made a second time (CodeGenPrepare sinks it to the use)
// and its 0/1 result built from the flags:
//
//     bool ring_put(...) { ... if (next == r->tail) return false; ...;
//                          return true; }
//     ; IR: br i1 %cmp, ... ; cleanup: ret i1 %cmp
//
// Here such a use becomes a phi of the value along each way in, when every
// way in is reached through only one of the branch's edges. The phi's
// constants are loaded on those ways, where the branch has already gone one
// way or the other.
//
// Not where the block only branches on the condition again: nothing builds
// a 0/1 value for a branch, and testing the condition a second time costs
// less than loading a constant on each way in and holding it to be tested
// (`mbstowcs`: `pwcs == NULL`, tested twice a pass, held B round the loop).
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/IR/CFG.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"

#define DEBUG_TYPE "mc6809-branch-condition-values"

using namespace llvm;

STATISTIC(NumUsesReplaced, "Uses of a tested condition replaced by its value on each way in");

namespace {

struct MC6809BranchConditionValues : public FunctionPass {
  static char ID;

  MC6809BranchConditionValues() : FunctionPass(ID) { initializeMC6809BranchConditionValuesPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<DominatorTreeWrapperPass>();
    AU.addPreserved<DominatorTreeWrapperPass>();
    AU.setPreservesCFG();
  }

  StringRef getPassName() const override { return "MC6809 Branch Condition Values"; }
};

} // namespace

bool MC6809BranchConditionValues::runOnFunction(Function &F) {
  if (skipFunction(F))
    return false;
  DominatorTree &DT = getAnalysis<DominatorTreeWrapperPass>().getDomTree();
  bool Changed = false;
  for (BasicBlock &BB : F) {
    auto *Br = dyn_cast<CondBrInst>(BB.getTerminator());
    if (!Br || isa<Constant>(Br->getCondition()))
      continue;
    Value *C = Br->getCondition();
    BasicBlock *T = Br->getSuccessor(0), *Fs = Br->getSuccessor(1);
    if (T == Fs)
      continue;
    BasicBlockEdge TrueEdge(&BB, T), FalseEdge(&BB, Fs);
    // The value along the edge from P into X, if one edge of the branch
    // leads there and the other does not.
    auto Known = [&](BasicBlock *P, BasicBlock *X) -> std::optional<bool> {
      if (P == &BB)
        return X == T;
      if (DT.dominates(TrueEdge, P))
        return true;
      if (DT.dominates(FalseEdge, P))
        return false;
      return std::nullopt;
    };
    DenseMap<BasicBlock *, Value *> PhiIn;
    SmallVector<Use *, 4> Uses;
    for (Use &U : C->uses())
      Uses.push_back(&U);
    for (Use *U : Uses) {
      auto *I = dyn_cast<Instruction>(U->getUser());
      if (!I || I == Br || isa<PHINode>(I))
        continue;
      BasicBlock *X = I->getParent();
      // Only where the branch's block dominates X; elsewhere C may come in
      // by a way that has not tested it.
      if (X == &BB || !DT.dominates(&BB, X) || pred_size(X) < 2)
        continue;
      auto It = PhiIn.find(X);
      if (It == PhiIn.end()) {
        SmallVector<std::pair<BasicBlock *, bool>, 4> In;
        bool All = true;
        for (BasicBlock *P : predecessors(X)) {
          std::optional<bool> K = Known(P, X);
          if (!K) {
            All = false;
            break;
          }
          In.push_back({P, *K});
        }
        Value *V = nullptr;
        if (All) {
          bool Same = all_of(In, [&](auto &E) { return E.second == In.front().second; });
          if (Same) {
            V = ConstantInt::getBool(C->getContext(), In.front().second);
          } else if (any_of(Uses, [&](Use *O) { auto *OI = dyn_cast<Instruction>(O->getUser()); return OI && OI->getParent() == X && !isa<CondBrInst>(OI) && !isa<PHINode>(OI); })) {
            PHINode *Phi = PHINode::Create(C->getType(), In.size(), C->getName() + ".known");
            Phi->insertBefore(X->begin());
            for (auto &[P, K] : In)
              Phi->addIncoming(ConstantInt::getBool(C->getContext(), K), P);
            V = Phi;
          }
        }
        It = PhiIn.insert({X, V}).first;
      }
      if (!It->second)
        continue;
      U->set(It->second);
      ++NumUsesReplaced;
      Changed = true;
    }
  }
  return Changed;
}

char MC6809BranchConditionValues::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809BranchConditionValues, DEBUG_TYPE, "MC6809: a tested condition's value on each way in", false, false)
INITIALIZE_PASS_DEPENDENCY(DominatorTreeWrapperPass)
INITIALIZE_PASS_END(MC6809BranchConditionValues, DEBUG_TYPE, "MC6809: a tested condition's value on each way in", false, false)

FunctionPass *llvm::createMC6809BranchConditionValuesPass() { return new MC6809BranchConditionValues(); }
