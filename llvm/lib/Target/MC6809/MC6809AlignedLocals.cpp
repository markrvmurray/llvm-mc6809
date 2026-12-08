//===-- MC6809AlignedLocals.cpp - Align locals by rounding ----------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Nothing on the 6809 needs aligning, and the stack is byte-aligned. A local
// can still be declared with an alignment (alignas), and a program may count
// on it: the low bits of its address are then free to carry something else.
//
// The usual way to honour that is to round the stack pointer down in the
// prologue. The frame then needs a second base register, because the
// incoming arguments are no longer at a known distance from S, and a
// register is what this processor has least of: on OS-9, where U is the
// data-area base, a function that gave Y to its frame had one index register
// left and could not store a pointer through a pointer.
//
// So the frame is never realigned. A local aligned to A is given A-1 bytes
// more than it needs, with no alignment, and is used at the first address in
// that room which is a multiple of A:
//
//   %x = alloca T, align 8
// becomes
//   %x.room = alloca [sizeof(T) + 7 x i8], align 1
//   %x = ptrmask(%x.room + 7, -8)
//
// The address is a value like any other from there on. It is worked out once,
// where the local is declared, in about the instructions the prologue would
// have spent rounding S.
//
// A local whose size is known only at run time is left alone: allocating it
// moves S, which is rounded down then.
//
//===----------------------------------------------------------------------===//

#include "MC6809AlignedLocals.h"

#include "MC6809.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/IR/DataLayout.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/IRBuilder.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Instructions.h"
#include "llvm/IR/IntrinsicInst.h"
#include "llvm/IR/Intrinsics.h"

#define DEBUG_TYPE "mc6809-aligned-locals"

using namespace llvm;

namespace {

struct MC6809AlignedLocals : public FunctionPass {
  static char ID;

  MC6809AlignedLocals() : FunctionPass(ID) { initializeMC6809AlignedLocalsPass(*PassRegistry::getPassRegistry()); }

  bool runOnFunction(Function &F) override;

  StringRef getPassName() const override { return "MC6809 Align Locals By Rounding"; }

  void getAnalysisUsage(AnalysisUsage &AU) const override { AU.setPreservesCFG(); }
};

} // namespace

bool MC6809AlignedLocals::runOnFunction(Function &F) {
  const DataLayout &DL = F.getDataLayout();

  SmallVector<AllocaInst *, 4> Aligned;
  for (Instruction &I : instructions(F))
    if (auto *AI = dyn_cast<AllocaInst>(&I))
      if (AI->getAlign() > Align(1) && AI->isStaticAlloca() && !AI->isUsedWithInAlloca() && !AI->isSwiftError())
        Aligned.push_back(AI);

  for (AllocaInst *AI : Aligned) {
    const uint64_t Size = AI->getAllocationSize(DL)->getFixedValue();
    const uint64_t Alignment = AI->getAlign().value();

    IRBuilder<> Builder(AI);
    Type *IndexTy = DL.getIndexType(AI->getType());
    AllocaInst *Room = Builder.CreateAlloca(ArrayType::get(Builder.getInt8Ty(), Size + Alignment - 1), AI->getAddressSpace());
    Room->setAlignment(Align(1));
    Value *Last = Builder.CreateInBoundsGEP(Builder.getInt8Ty(), Room, ConstantInt::get(IndexTy, Alignment - 1));
    Value *Address = Builder.CreateIntrinsic(Intrinsic::ptrmask, {AI->getType(), IndexTy}, {Last, ConstantInt::get(IndexTy, -Alignment, /*IsSigned=*/true)});

    // A lifetime marker names the stack object itself, and that is the room.
    for (Use &U : make_early_inc_range(AI->uses()))
      if (auto *II = dyn_cast<IntrinsicInst>(U.getUser()); II && II->isLifetimeStartOrEnd())
        U.set(Room);

    Address->takeName(AI);
    Room->setName(Address->getName() + ".room");
    AI->replaceAllUsesWith(Address);
    AI->eraseFromParent();
  }
  return !Aligned.empty();
}

char MC6809AlignedLocals::ID = 0;

INITIALIZE_PASS(MC6809AlignedLocals, DEBUG_TYPE, "Align over-aligned locals by rounding their addresses", false, false)

FunctionPass *llvm::createMC6809AlignedLocalsPass() { return new MC6809AlignedLocals(); }
