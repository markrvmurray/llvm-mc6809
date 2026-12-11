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
// else reads the pointer as it was before the step but a load or a store
// at a constant offset from it, which reads the new pointer as well:
// any other reader would want both, and two index registers are all there
// are.
//
// The first step is taken by a read through the starting pointer ahead of
// the loop where there is one, and by the loop's own last step where the
// walk starts from where the last one ended. Failing those it is an
// instruction ahead of the loop, which is made only where the first time
// round would have run it in any case.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"

#include "llvm/ADT/SmallPtrSet.h"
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

// The block of the loop in which Stepped, the pointer after its step, can be
// stepped again for the next time round: one that every way round goes
// through, in which an access through it can take the step, and by the end
// of which everything in the loop that reads it has done so. Null if there
// is none, or if a phi in the loop reads it: that is a read on the way out
// of some other block.
static BasicBlock *blockToStepIn(const Instruction &Stepped, const PHINode &Carried, const Loop &L, int64_t Step, const DataLayout &DL, const DominatorTree &DT, const LoopInfo &LI, const TargetTransformInfo &TTI) {
  SmallVector<BasicBlock *, 4> Readers, Candidates;
  for (const Use &U : Stepped.uses()) {
    auto *User = cast<Instruction>(U.getUser());
    if (User == &Carried || !L.contains(User))
      continue;
    if (isa<PHINode>(User))
      return nullptr;
    BasicBlock *BB = User->getParent();
    Readers.push_back(BB);
    if (takesStep(U, Step, DL, TTI) && LI.getLoopFor(BB) == &L && DT.dominates(BB, L.getLoopLatch()))
      Candidates.push_back(BB);
  }
  for (BasicBlock *BB : Candidates)
    if (all_of(Readers, [&](BasicBlock *Reader) { return DT.dominates(Reader, BB); }))
      return BB;
  return nullptr;
}

// What reads Carried, the pointer before its step, besides the step: true
// if each is the address of a plain load or store at a constant offset from
// it, made ahead of the end of StepIn each time round (`p[0] = p[1]` with
// the store through the stepped pointer: the load reads two on from the
// pointer as it was). Such a reader does as well off the pointer that is to
// go round the loop in its place, a step less far, and wants no register of
// its own. Anything else that reads the pointer as it was wants both, and
// two index registers are all there are; and an access through the pointer
// just as it was takes the step itself, the loop being right as it is.
static bool readAtOffsetsAheadOfStep(PHINode &Carried, const Instruction &Stepped, const BasicBlock &StepIn, const Loop &L, const DataLayout &DL, const DominatorTree &DT, const LoopInfo &LI, SmallVectorImpl<std::pair<Use *, APInt>> &Addresses) {
  auto IsAddress = [&](const Use &U) {
    auto *I = cast<Instruction>(U.getUser());
    if (LI.getLoopFor(I->getParent()) != &L || !DT.dominates(I->getParent(), &StepIn))
      return false;
    if (auto *Load = dyn_cast<LoadInst>(I))
      return Load->isSimple();
    auto *Store = dyn_cast<StoreInst>(I);
    return Store && Store->isSimple() && U.getOperandNo() == StoreInst::getPointerOperandIndex();
  };
  const unsigned Bits = DL.getIndexTypeSizeInBits(Carried.getType());
  for (Use &U : Carried.uses()) {
    if (U.getUser() == &Stepped)
      continue;
    auto *GEP = dyn_cast<GetElementPtrInst>(U.getUser());
    APInt Offset(Bits, 0);
    if (!GEP || GEP->getPointerOperand() != &Carried || !GEP->accumulateConstantOffset(DL, Offset))
      return false;
    for (Use &Read : GEP->uses()) {
      if (!IsAddress(Read))
        return false;
      Addresses.emplace_back(&Read, Offset);
    }
  }
  return true;
}

// The blocks that can be reached once BB has been left, without going
// through Remade (which may be null) on the way.
static SmallPtrSet<const BasicBlock *, 32> reachedAfter(const BasicBlock *BB, const BasicBlock *Remade) {
  SmallPtrSet<const BasicBlock *, 32> Reached;
  SmallVector<const BasicBlock *, 16> Work(successors(BB));
  while (!Work.empty()) {
    const BasicBlock *Next = Work.pop_back_val();
    if (Next != Remade && Reached.insert(Next).second)
      append_range(Work, successors(Next));
  }
  return Reached;
}

// A block ahead of the end of At in which a read through Pointer can take
// the pointer's first step, for no instruction more: one that every way to
// At goes through, in which an access through Pointer can step it, and
// after which nothing reads Pointer as it was, the block itself come round
// to again included. Going through the block Pointer is made in makes it anew, and
// what reads it from there on is no reader of the one that was stepped.
// Replaced, the phi that is to get the stepped pointer in its place, is no
// such reader where the stepped pointer reaches it. Null if there is none.
static BasicBlock *blockToStartIn(const Value &Pointer, const BasicBlock &At, const PHINode &Replaced, int64_t Step, const DataLayout &DL, const DominatorTree &DT, const TargetTransformInfo &TTI) {
  // A constant's readers are not all in this function.
  auto *Def = dyn_cast<Instruction>(&Pointer);
  if (!Def && !isa<Argument>(Pointer))
    return nullptr;
  const BasicBlock *Remade = Def ? Def->getParent() : nullptr;
  // Where Pointer is read: in a block, or on the way out of one into a phi.
  SmallVector<const BasicBlock *, 8> ReadIn, ReadLeaving, Replacing;
  SmallVector<BasicBlock *, 4> Candidates;
  for (const Use &U : Pointer.uses()) {
    auto *User = dyn_cast<Instruction>(U.getUser());
    if (!User)
      return nullptr;
    if (auto *Phi = dyn_cast<PHINode>(User)) {
      (Phi == &Replaced ? Replacing : ReadLeaving).push_back(Phi->getIncomingBlock(U));
      continue;
    }
    BasicBlock *BB = User->getParent();
    ReadIn.push_back(BB);
    if (takesStep(U, Step, DL, TTI) && DT.dominates(BB, &At))
      Candidates.push_back(BB);
  }
  for (BasicBlock *BB : Candidates) {
    const auto Reached = reachedAfter(BB, Remade);
    auto After = [&](const BasicBlock *Other) { return Reached.contains(Other); };
    if (After(BB))
      continue;
    if (any_of(ReadIn, [&](const BasicBlock *Reader) { return Reader != BB && After(Reader); }))
      continue;
    if (any_of(ReadLeaving, [&](const BasicBlock *Reader) { return Reader == BB || After(Reader); }))
      continue;
    if (any_of(Replacing, [&](const BasicBlock *Reader) { return !DT.dominates(BB, Reader) && After(Reader); }))
      continue;
    return BB;
  }
  return nullptr;
}

namespace {

// One way into a loop for a pointer that is to arrive there a step on:
// the pointer as it is at the end of the block At, and how it gets its
// step. In the best case an access takes it, in the loop the way comes out
// of (`ViaLoop`: the pointer is that loop's own, stepped by it already) or
// in a block the way goes through (`ReadIn`). Failing both it is an
// instruction at the end of At.
struct WayIn {
  Value *From;
  BasicBlock *At;
  BasicBlock *ReadIn = nullptr;
  bool ViaLoop = false;

  bool isFree() const { return ReadIn || ViaLoop; }
};

} // namespace

// Past the loop a pointer is wanted from its last step on (`p + 1` after
// `while (*(p += 4))`), and InstCombine writes that as a step from where
// the pointer was before its last one (`gep %carried, 5`): one add fewer
// to its eye, though the step is still made for the loop's own sake. The
// pointer as it was then has to be kept beside the stepped one each time
// round, a copy in the loop, for the one use after it. Such a use is put
// back on the stepped pointer, which is there in any case.
//
// A use past the loop of the pointer just as it was costs an instruction
// there to step back, for the copy saved each time round: worth it when
// the loop itself reads the pointer only to step it, and not where size is
// all that counts. The instruction goes in the block that wants it; a phi
// that takes the pointer straight from the loop has no such block, and is
// left.
static bool readExitUsesFromStep(Loop &L, const DominatorTree &DT) {
  BasicBlock *Latch = L.getLoopLatch();
  if (!Latch)
    return false;
  const DataLayout &DL = L.getHeader()->getDataLayout();
  const bool MinSize = L.getHeader()->getParent()->hasMinSize();
  bool Changed = false;
  for (PHINode &Carried : L.getHeader()->phis()) {
    if (!Carried.getType()->isPointerTy())
      continue;
    auto *Stepped = dyn_cast<GetElementPtrInst>(Carried.getIncomingValueForBlock(Latch));
    if (!Stepped || Stepped->getPointerOperand() != &Carried || !L.contains(Stepped))
      continue;
    const unsigned Bits = DL.getIndexTypeSizeInBits(Stepped->getType());
    APInt Step(Bits, 0);
    if (!Stepped->accumulateConstantOffset(DL, Step))
      continue;

    // Every use past the loop has to go, or the pointer is kept for the
    // ones that stay and the stepped one beside it for the ones that went.
    SmallVector<Use *, 4> Outside;
    bool OnlySteppedInLoop = true, Movable = true;
    for (Use &U : Carried.uses()) {
      auto *User = cast<Instruction>(U.getUser());
      if (L.contains(User)) {
        OnlySteppedInLoop &= User == Stepped;
        continue;
      }
      Outside.push_back(&U);
      Movable &= DT.dominates(Stepped, U);
      if (auto *Phi = dyn_cast<PHINode>(User))
        Movable &= !L.contains(Phi->getIncomingBlock(U));
    }
    if (Outside.empty() || !Movable)
      continue;
    auto ConstantStepFrom = [&](const Use &U) -> std::optional<APInt> {
      auto *GEP = dyn_cast<GetElementPtrInst>(U.getUser());
      APInt Offset(Bits, 0);
      if (!GEP || GEP->getPointerOperand() != &Carried || !GEP->accumulateConstantOffset(DL, Offset))
        return std::nullopt;
      return Offset;
    };
    if ((!OnlySteppedInLoop || MinSize) && !all_of(Outside, [&](const Use *U) { return ConstantStepFrom(*U).has_value(); }))
      continue;

    // What is not computed in the loop is not known to stay inside the
    // object, nor to be reached without wrapping. Nor may the step go on
    // promising as much once a use that never relied on the promise reads
    // it: a step past the end of the object, made and not used, was no
    // error while the use past the loop was worked out without it.
    Stepped->dropPoisonGeneratingFlags();
    Type *I8 = Type::getInt8Ty(Stepped->getContext());
    DenseMap<BasicBlock *, Value *> SteppedBack;
    for (Use *U : Outside) {
      auto *User = cast<Instruction>(U->getUser());
      if (auto Offset = ConstantStepFrom(*U)) {
        IRBuilder<> Builder(User);
        Value *Moved = *Offset == Step ? static_cast<Value *>(Stepped) : Builder.CreateGEP(I8, Stepped, ConstantInt::get(Stepped->getContext(), *Offset - Step));
        if (auto *MovedInst = dyn_cast<Instruction>(Moved); MovedInst && MovedInst != Stepped)
          MovedInst->takeName(User);
        User->replaceAllUsesWith(Moved);
        User->eraseFromParent();
        continue;
      }
      // One step back for each block that wants it: at the end of the
      // block a phi's value comes from, ahead of any other reader.
      auto *Phi = dyn_cast<PHINode>(User);
      BasicBlock *BB = Phi ? Phi->getIncomingBlock(*U) : User->getParent();
      Value *&Back = SteppedBack[BB];
      if (!Back) {
        IRBuilder<> Builder(BB, Phi ? BB->getTerminator()->getIterator() : BB->getFirstInsertionPt());
        Back = Builder.CreateGEP(I8, Stepped, ConstantInt::get(Stepped->getContext(), -Step), Carried.getName() + ".back");
      }
      U->set(Back);
    }
    Changed = true;
  }
  return Changed;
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
    if (Phi.getType()->isPointerTy() && Phi.getNumIncomingValues() == 2)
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
    // The loop strength reducer writes the step out again for each thing
    // that reads the stepped pointer. One ahead of the step that goes round
    // the loop is that step, made earlier.
    for (User *U : make_early_inc_range(Carried->users())) {
      auto *Same = dyn_cast<GetElementPtrInst>(U);
      APInt SameOffset(Offset.getBitWidth(), 0);
      if (!Same || Same == Stepped || Same->getPointerOperand() != Carried || !Same->accumulateConstantOffset(DL, SameOffset) || SameOffset != Offset || !DT.dominates(Same, Stepped))
        continue;
      Same->setNoWrapFlags(Same->getNoWrapFlags() & Stepped->getNoWrapFlags());
      Stepped->replaceAllUsesWith(Same);
      Stepped->eraseFromParent();
      Stepped = Same;
      Changed = true;
      break;
    }
    // Stepped once each time round, after the last read of it that time.
    BasicBlock *StepIn = blockToStepIn(*Stepped, *Carried, L, Step, DL, DT, LI, TTI);
    if (!StepIn)
      continue;
    SmallVector<std::pair<Use *, APInt>, 4> Addresses;
    if (!readAtOffsetsAheadOfStep(*Carried, *Stepped, *StepIn, L, DL, DT, LI, Addresses))
      continue;

    // The start is a step on from where the loop began. A loop tested at
    // the bottom is usually entered past a first read made ahead of it
    // (`if (*p) do ... while (*++p)`): where nothing wants the pointer as it
    // was after such a read, that read takes the first step (`ldb ,x+` for
    // `ldb ,x`: two cycles, no bytes), whether or not the loop is then
    // entered.
    auto Way = [&](Value *From, BasicBlock *At, const PHINode &Replaced) {
      WayIn W{From, At};
      // This loop's own pointer, back for another walk: the step that ends
      // the last time round is the first step of the next walk.
      if (From == Stepped && DT.dominates(StepIn, At))
        W.ViaLoop = true;
      else
        W.ReadIn = blockToStartIn(*From, *At, Replaced, Step, DL, DT, TTI);
      // A step taken outside a loop that it is wanted in has to be kept the
      // whole of that loop, for each walk to start from: a register, or a
      // slot in the frame and the instructions to fill it, which is more
      // bytes than the step saves.
      if (MinSize && W.ReadIn && LI.getLoopFor(W.ReadIn) != LI.getLoopFor(At))
        W.ReadIn = nullptr;
      return W;
    };
    Value *From = Carried->getIncomingValueForBlock(Preheader);
    SmallVector<WayIn, 4> Ways{Way(From, Preheader, *Carried)};

    // Where the ways into the loop join ahead of it and the step would cost
    // an instruction there, each way is looked at for itself: a pointer that
    // an access steps on one way in is not made to pay for the others,
    // and the walk that starts where the last one ended (an inner loop gone
    // round again by an outer one) starts with the step that ended it.
    PHINode *Join = nullptr;
    if (auto *Phi = dyn_cast<PHINode>(From); !Ways.front().isFree() && Phi && Phi->hasOneUse() && LI.getLoopFor(Phi->getParent()) == LI.getLoopFor(Preheader)) {
      SmallVector<WayIn, 4> Joined;
      unsigned Paying = 0;
      bool Usable = true;
      for (BasicBlock *At : predecessors(Phi->getParent())) {
        if (any_of(Joined, [&](const WayIn &W) { return W.At == At; })) {
          // Two edges from one block: nowhere to put an instruction for
          // the one alone.
          Usable &= find_if(Joined, [&](const WayIn &W) { return W.At == At; })->isFree();
          continue;
        }
        Joined.push_back(Way(Phi->getIncomingValueForBlock(At), At, *Phi));
        if (Joined.back().isFree())
          continue;
        ++Paying;
        // The instruction goes at the end of the block the way comes out
        // of, which must lead nowhere else.
        Usable &= At->getSingleSuccessor() != nullptr;
      }
      // Something has to be gained by it.
      if (Usable && Paying < Joined.size()) {
        Join = Phi;
        Ways = std::move(Joined);
      }
    }

    // Past the loop the pointer may be wanted as it was before its last
    // step, and is then stepped back on the way out: an instruction for the
    // one saved, which where size is all that counts is nothing gained. The
    // start of this loop's next walk is no such use: it wants the pointer
    // as the step left it.
    if (MinSize && any_of(Stepped->users(), [&](const User *U) { return U != Join && !L.contains(cast<Instruction>(U)); }))
      continue;

    // An instruction ahead of the loop is the one the first time round would
    // have run, moved, when the loop cannot be left before its step. When it
    // can (`while (*a == *b && *++a)`, left on the first compare more often
    // than not) the instruction is run for nothing, and the loop is left as
    // it is. Nor is there a byte to be had from an instruction moved: where
    // size is all that counts the step must be one an access takes.
    if (any_of(Ways, [](const WayIn &W) { return !W.isFree(); })) {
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
    auto *Pointer = PHINode::Create(Stepped->getType(), 2, "", Carried->getIterator());
    IRBuilder<> Builder(StepIn->getTerminator());
    Value *Next = Builder.CreateGEP(I8, Pointer, By, Stepped->getName() + ".next");

    SmallVector<std::pair<BasicBlock *, Value *>, 4> Starts;
    for (const WayIn &W : Ways) {
      if (W.ViaLoop) {
        Starts.emplace_back(W.At, Next);
        continue;
      }
      Builder.SetInsertPoint((W.ReadIn ? W.ReadIn : W.At)->getTerminator());
      Value *Start = Builder.CreateGEP(I8, W.From, By, Stepped->getName() + ".start", W.ReadIn || Join ? GEPNoWrapFlags::none() : Stepped->getNoWrapFlags());
      Starts.emplace_back(W.At, Start);
    }
    Value *Start = Starts.front().second;
    if (Join) {
      auto *Joined = PHINode::Create(Join->getType(), Join->getNumIncomingValues(), Stepped->getName() + ".start", Join->getIterator());
      for (BasicBlock *Pred : Join->blocks())
        Joined->addIncoming(find_if(Starts, [&](const auto &S) { return S.first == Pred; })->second, Pred);
      Start = Joined;
    }
    Pointer->addIncoming(Start, Preheader);
    Pointer->addIncoming(Next, Latch);

    // What read the pointer as it was reads the new one, a step less far.
    for (auto &[Address, Offset] : Addresses) {
      auto *Reader = cast<Instruction>(Address->getUser());
      auto *Old = dyn_cast<GetElementPtrInst>(Address->get());
      Builder.SetInsertPoint(Reader);
      Address->set(Builder.CreateGEP(I8, Pointer, ConstantInt::get(By->getType(), Offset - Step)));
      if (Old && Old != Stepped && Old->use_empty())
        Old->eraseFromParent();
    }

    Pointer->takeName(Stepped);
    Stepped->replaceAllUsesWith(Pointer);
    Stepped->eraseFromParent();
    Carried->eraseFromParent();
    if (Join)
      Join->eraseFromParent();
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
  for (Loop *L : LI.getLoopsInPreorder()) {
    Changed |= readExitUsesFromStep(*L, DT);
    // The pointer that then goes round the loop is another, a step on, and
    // what was a use of the stepped one is a use of it.
    if (stepAfterAccess(*L, LI, DT, TTI)) {
      readExitUsesFromStep(*L, DT);
      Changed = true;
    }
  }
  return Changed;
}

char MC6809StepAfterAccess::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809StepAfterAccess, DEBUG_TYPE, "MC6809 Step After Access", false, false)
INITIALIZE_PASS_DEPENDENCY(DominatorTreeWrapperPass)
INITIALIZE_PASS_DEPENDENCY(LoopInfoWrapperPass)
INITIALIZE_PASS_DEPENDENCY(TargetTransformInfoWrapperPass)
INITIALIZE_PASS_END(MC6809StepAfterAccess, DEBUG_TYPE, "MC6809 Step After Access", false, false)

FunctionPass *llvm::createMC6809StepAfterAccessPass() { return new MC6809StepAfterAccess(); }
