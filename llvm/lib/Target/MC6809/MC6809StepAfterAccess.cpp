//===-- MC6809StepAfterAccess.cpp - Step a pointer after its access -------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// The 6809 steps a pointer upwards after the access through it (`ldb ,x+`)
// and has no mode that steps one first. A loop that is tested at the bottom
// has its pointers the other way about:
//
//     do { c = *++p; ... } while (c);
//     ; loop: %p = phi ptr [ %s, %entry ], [ %q, %loop ]
//     ;       %q = getelementptr i8, ptr %p, i16 1
//     ;       %c = load i8, ptr %q
//
// which is a step and then an access (`leax 1,x ; ldb ,x`). It is also how
// InstCombine writes any pointer it finds stepped after its access when the
// start is a step on from something else: a phi of two pointers plus one is
// to it one plus a phi of two pointers, so the pointers the loop strength
// reducer made for this target's addressing come out of the clean-up after
// it in this shape.
//
// Here the pointer that goes round the loop is made the stepped one. It
// starts a step on, set up once before the loop, the access goes through it
// as it stands, and it is stepped after its last use:
//
//     ; entry: %q.start = getelementptr i8, ptr %s, i16 1
//     ; loop:  %q = phi ptr [ %q.start, %entry ], [ %q.next, %loop ]
//     ;        %c = load i8, ptr %q
//     ;        %q.next = getelementptr i8, ptr %q, i16 1
//
// Only where the step can then be folded into an access (the target says
// which steps an access of which type can take), and only where nothing
// else reads the pointer as it was before the step: such a reader would
// want both, and two index registers are all there are.
//
// The first step is taken by a read through the starting pointer ahead of
// the loop where there is one. Failing that it is an instruction ahead of
// the loop, which is made only where the first time round would have run it
// in any case.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/STLFunctionalExtras.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/TargetTransformInfo.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/Instructions.h"
#include "llvm/InitializePasses.h"
#include "llvm/Pass.h"
#include "llvm/Support/CommandLine.h"

#define DEBUG_TYPE "mc6809-step-after-access"

using namespace llvm;

STATISTIC(NumPointersRestepped, "Loop pointers stepped after their access instead of before");

static cl::opt<bool> EnableStepAfterAccess("mc6809-enable-step-after-access", cl::init(true), cl::Hidden,
                                           cl::desc("Carry a loop's pointer round already stepped, so that the "
                                                    "access through it can step it"));

namespace {

struct MC6809StepAfterAccess : public FunctionPass {
  static char ID;

  MC6809StepAfterAccess() : FunctionPass(ID) { initializeMC6809StepAfterAccessPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<DominatorTreeWrapperPass>();
    AU.addRequired<LoopInfoWrapperPass>();
    AU.addRequired<TargetTransformInfoWrapperPass>();
    AU.addPreserved<DominatorTreeWrapperPass>();
    AU.addPreserved<LoopInfoWrapperPass>();
    AU.setPreservesCFG();
  }

  StringRef getPassName() const override { return "MC6809 Step After Access"; }
};

} // namespace

// Whether U is the address of a plain load or store that can step its
// pointer by Step.
static bool takesStep(const Use &U, int64_t Step, const DataLayout &DL, const TargetTransformInfo &TTI) {
  Type *AccessTy = nullptr;
  if (auto *Load = dyn_cast<LoadInst>(U.getUser()); Load && Load->isSimple())
    AccessTy = Load->getType();
  else if (auto *Store = dyn_cast<StoreInst>(U.getUser()); Store && Store->isSimple() && U.getOperandNo() == StoreInst::getPointerOperandIndex())
    AccessTy = Store->getValueOperand()->getType();
  if (!AccessTy)
    return false;
  // The selector folds a step into the access when it is the size of what
  // is read or written.
  TypeSize Size = DL.getTypeStoreSize(AccessTy);
  if (Size.isScalable() || static_cast<int64_t>(Size.getFixedValue()) != Step)
    return false;
  return TTI.isLegalIndexedStep(TTI::MIM_PostInc, AccessTy, Step);
}

// A block in which an access through Pointer can step it by Step and by the
// end of which every reader of Pointer has read it, so that the stepped
// pointer can take its place there. Counted are the readers Counts accepts,
// and the block has to satisfy Suits. Null if there is none, or if a phi
// reads the pointer: that is a read on the way out of some other block.
static BasicBlock *blockToStepIn(const Value &Pointer, int64_t Step, const DataLayout &DL, const DominatorTree &DT, const TargetTransformInfo &TTI, function_ref<bool(const Instruction &)> Counts, function_ref<bool(const BasicBlock &)> Suits) {
  SmallVector<BasicBlock *, 4> Readers, Candidates;
  for (const Use &U : Pointer.uses()) {
    auto *User = dyn_cast<Instruction>(U.getUser());
    if (!User)
      return nullptr;
    if (!Counts(*User))
      continue;
    if (isa<PHINode>(User))
      return nullptr;
    BasicBlock *BB = User->getParent();
    Readers.push_back(BB);
    if (takesStep(U, Step, DL, TTI) && Suits(*BB))
      Candidates.push_back(BB);
  }
  for (BasicBlock *BB : Candidates)
    if (all_of(Readers, [&](BasicBlock *Reader) { return DT.dominates(Reader, BB); }))
      return BB;
  return nullptr;
}

static bool stepAfterAccess(Loop &L, const LoopInfo &LI, const DominatorTree &DT, const TargetTransformInfo &TTI) {
  BasicBlock *Preheader = L.getLoopPreheader();
  BasicBlock *Latch = L.getLoopLatch();
  if (!Preheader || !Latch)
    return false;
  const DataLayout &DL = L.getHeader()->getDataLayout();
  const bool MinSize = L.getHeader()->getParent()->hasMinSize();

  SmallVector<PHINode *, 4> Pointers;
  for (PHINode &Phi : L.getHeader()->phis())
    if (Phi.getType()->isPointerTy() && Phi.getNumIncomingValues() == 2 && Phi.hasOneUse())
      Pointers.push_back(&Phi);

  bool Changed = false;
  for (PHINode *Carried : Pointers) {
    auto *Stepped = dyn_cast<GetElementPtrInst>(Carried->getIncomingValueForBlock(Latch));
    if (!Stepped || Stepped->getPointerOperand() != Carried || !L.contains(Stepped))
      continue;
    APInt Offset(DL.getIndexTypeSizeInBits(Stepped->getType()), 0);
    if (!Stepped->accumulateConstantOffset(DL, Offset))
      continue;
    const int64_t Step = Offset.getSExtValue();
    // Stepped once each time round, after the last read of it that time.
    BasicBlock *StepIn = blockToStepIn(*Stepped, Step, DL, DT, TTI, [&](const Instruction &I) { return &I != Carried && L.contains(&I); }, [&](const BasicBlock &BB) { return LI.getLoopFor(&BB) == &L && DT.dominates(&BB, Latch); });
    if (!StepIn)
      continue;

    // Past the loop the pointer may be wanted as it was before its last
    // step, and is then stepped back on the way out: an instruction for the
    // one saved, which where size is all that counts is nothing gained.
    if (MinSize && any_of(Stepped->users(), [&](const User *U) { return !L.contains(cast<Instruction>(U)); }))
      continue;

    // The start is a step on from where the loop began. A loop tested at
    // the bottom is usually entered past a first read made ahead of it
    // (`if (*p) do ... while (*++p)`): where nothing wants the pointer as it
    // was after such a read, that read takes the first step (`ldb ,x+` for
    // `ldb ,x`: two cycles, no bytes), whether or not the loop is then
    // entered.
    Value *From = Carried->getIncomingValueForBlock(Preheader);
    BasicBlock *StartIn = nullptr;
    if (!isa<Constant>(From)) {
      // In the loop the pointer is made in, if any: a read further in would
      // come round again with the pointer as it was.
      auto *Def = dyn_cast<Instruction>(From);
      const Loop *MadeIn = Def ? LI.getLoopFor(Def->getParent()) : nullptr;
      StartIn = blockToStepIn(*From, Step, DL, DT, TTI, [&](const Instruction &I) { return &I != Carried; }, [&](const BasicBlock &BB) { return LI.getLoopFor(&BB) == MadeIn && DT.dominates(&BB, Preheader); });
    }

    // A step taken outside a loop that it is wanted in has to be kept the
    // whole of that loop, for each walk to start from: a register, or a slot
    // in the frame and the instructions to fill it, which is more bytes than
    // the step saves.
    if (MinSize && StartIn && LI.getLoopFor(StartIn) != LI.getLoopFor(Preheader))
      StartIn = nullptr;

    // Otherwise the first step is an instruction ahead of the loop. That is
    // the one the first time round would have run, moved, when the loop
    // cannot be left before its step. When it can (`while (*a == *b &&
    // *++a)`, left on the first compare more often than not) the
    // instruction is run for nothing, and the loop is left as it is. Nor is
    // there a byte to be had from an instruction moved: where size is all
    // that counts the step must be one an access takes.
    if (!StartIn) {
      SmallVector<BasicBlock *, 4> Exiting;
      L.getExitingBlocks(Exiting);
      if (MinSize || !all_of(Exiting, [&](BasicBlock *BB) { return DT.dominates(Stepped->getParent(), BB); }))
        continue;
    }

    // What the loop did not compute is not known to stay inside the object:
    // the step after the last access is one the loop never took, and a first
    // step taken ahead of the loop is taken when the loop is not.
    Type *I8 = Type::getInt8Ty(Stepped->getContext());
    Constant *By = ConstantInt::get(DL.getIndexType(Stepped->getType()), Step, /*IsSigned=*/true);
    IRBuilder<> Builder(StartIn ? StartIn->getTerminator() : Preheader->getTerminator());
    Value *Start = Builder.CreateGEP(I8, From, By, Stepped->getName() + ".start", StartIn ? GEPNoWrapFlags::none() : Stepped->getNoWrapFlags());
    auto *Pointer = PHINode::Create(Stepped->getType(), 2, "", Carried->getIterator());
    Builder.SetInsertPoint(StepIn->getTerminator());
    Value *Next = Builder.CreateGEP(I8, Pointer, By, Stepped->getName() + ".next");
    Pointer->addIncoming(Start, Preheader);
    Pointer->addIncoming(Next, Latch);

    Pointer->takeName(Stepped);
    Stepped->replaceAllUsesWith(Pointer);
    Stepped->eraseFromParent();
    Carried->eraseFromParent();
    ++NumPointersRestepped;
    Changed = true;
  }
  return Changed;
}

bool MC6809StepAfterAccess::runOnFunction(Function &F) {
  if (skipFunction(F) || !EnableStepAfterAccess)
    return false;
  const DominatorTree &DT = getAnalysis<DominatorTreeWrapperPass>().getDomTree();
  const LoopInfo &LI = getAnalysis<LoopInfoWrapperPass>().getLoopInfo();
  const TargetTransformInfo &TTI = getAnalysis<TargetTransformInfoWrapperPass>().getTTI(F);
  bool Changed = false;
  for (Loop *L : LI.getLoopsInPreorder())
    Changed |= stepAfterAccess(*L, LI, DT, TTI);
  return Changed;
}

char MC6809StepAfterAccess::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809StepAfterAccess, DEBUG_TYPE, "MC6809 Step After Access", false, false)
INITIALIZE_PASS_DEPENDENCY(DominatorTreeWrapperPass)
INITIALIZE_PASS_DEPENDENCY(LoopInfoWrapperPass)
INITIALIZE_PASS_DEPENDENCY(TargetTransformInfoWrapperPass)
INITIALIZE_PASS_END(MC6809StepAfterAccess, DEBUG_TYPE, "MC6809 Step After Access", false, false)

FunctionPass *llvm::createMC6809StepAfterAccessPass() { return new MC6809StepAfterAccess(); }
