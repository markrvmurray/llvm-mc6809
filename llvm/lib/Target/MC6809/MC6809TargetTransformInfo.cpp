//===-- MC6809TargetTransformInfo.cpp - MC6809 specific TTI ---------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "MC6809TargetTransformInfo.h"
#include "llvm/IR/Constants.h"
#include "llvm/IR/Instructions.h"

using namespace llvm;

// The 16-bit words in a value of type Ty: one for a byte, a word or a
// pointer, two for a long or a float, four for a long long or a double.
static unsigned wordsIn(const Type *Ty) {
  unsigned Bits = 16;
  if (Ty->isIntegerTy())
    Bits = Ty->getIntegerBitWidth();
  else if (Ty->isFloatingPointTy())
    Bits = Ty->getPrimitiveSizeInBits().getFixedValue();
  return std::max(1u, (Bits + 15) / 16);
}

// Whether the legalizer makes I a call to a routine in the run-time library.
// This follows MC6809LegalizerInfo's rules for the integer operations a C
// program writes; keep the two in step.
static bool becomesLibcall(const Instruction &I, bool Is6309) {
  auto IsConstant = [&](unsigned Op) { return isa<Constant>(I.getOperand(Op)); };
  switch (I.getOpcode()) {
  case Instruction::Mul: {
    unsigned Bits = I.getType()->getScalarSizeInBits();
    // MULD on the 6309; on the 6809 a word times a constant is shifts and
    // adds or MUL, a word times a word __mulhi3.
    return Bits > 16 || (Bits == 16 && !Is6309 && !IsConstant(0) && !IsConstant(1));
  }
  case Instruction::UDiv:
  case Instruction::SDiv:
  case Instruction::URem:
  case Instruction::SRem: {
    unsigned Bits = I.getType()->getScalarSizeInBits();
    return Bits > 16 || (Bits == 16 && !IsConstant(1));
  }
  case Instruction::Shl:
  case Instruction::LShr:
  case Instruction::AShr: {
    // A word shifted by a constant is shifted in place, a long shifted by
    // a whole number of bytes is its bytes moved (on the 6309 only some of
    // those are, today; the rest are calls), a long shifted right by 31 is
    // its sign, taken from the high word, a long or a long long shifted by
    // one bit is a carry chain through its words, and a long long shifted
    // by a whole number of words is its words moved. By an odd number of
    // bytes it is its bytes moved on the 6809, but for a signed shift in a
    // function built for size alone. Every other shift of a word or wider
    // is a call.
    unsigned Bits = I.getType()->getScalarSizeInBits();
    if (Bits == 16)
      return !IsConstant(1);
    if (Bits == 32 || Bits == 64)
      if (const auto *Amt = dyn_cast<ConstantInt>(I.getOperand(1))) {
        if (Bits == 32 && Amt->getZExtValue() == 31 && I.getOpcode() != Instruction::Shl)
          return false;
        if (Amt->getZExtValue() == 1)
          return false;
        if (Bits == 64 && Amt->getZExtValue() % 16 != 0 && (Is6309 || (I.getOpcode() == Instruction::AShr && I.getFunction()->hasMinSize())))
          return true;
        return Amt->getZExtValue() % 8 != 0;
      }
    return Bits > 16;
  }
  case Instruction::ICmp: {
    // Ordered compares of a long long are __cmpdi2 and __ucmpdi2, and of two
    // longs, on the 6309, __cmpsi2 and __ucmpsi2: there a long compared with
    // a constant is subtracted in Q, or its bytes are ORed together. A long
    // long tested for equality is its words compared.
    unsigned Bits = I.getOperand(0)->getType()->getScalarSizeInBits();
    if (Bits == 32 && Is6309)
      return !IsConstant(1);
    return Bits > 32 && !cast<ICmpInst>(I).isEquality();
  }
  default:
    return false;
  }
}

// Whether I shifts a long or a long long by one bit.
static bool isWideShiftByOneBit(const Instruction &I) {
  if (!I.isShift() || I.getType()->getScalarSizeInBits() <= 16)
    return false;
  const auto *Amt = dyn_cast<ConstantInt>(I.getOperand(1));
  return Amt && Amt->isOne();
}

unsigned MC6809TTIImpl::getInliningInstructionCostUnits(const Instruction &I) const {
  if (!MC6809InlineCostByWidth)
    return 1;
  // A call is charged as five instructions (the inliner's penalty for a
  // call it does not see through), and its operands and its result are
  // passed a word at a time: a long long one in memory both ways.
  //
  // A long or a long long shifted by one bit is not a call, but it is
  // charged as the call it used to be. Counted by its width like an add, a
  // loop over the bits of a long long comes in under the threshold of a
  // function built for size: copied into three callers it was measured at
  // 520 bytes on the 6809 at -Os, against 242 left as a function.
  if (becomesLibcall(I, ST->has6309()) || isWideShiftByOneBit(I)) {
    unsigned Words = wordsIn(I.getType());
    for (const Use &Op : I.operands())
      Words += wordsIn(Op->getType());
    return 5 + Words;
  }
  switch (I.getOpcode()) {
  case Instruction::Store:
    return wordsIn(I.getOperand(0)->getType());
  case Instruction::ICmp:
    return wordsIn(I.getOperand(0)->getType());
  case Instruction::Load:
  case Instruction::Select:
  case Instruction::PHI:
  case Instruction::ZExt:
  case Instruction::SExt:
  case Instruction::Trunc:
    return wordsIn(I.getType());
  default:
    if (I.isBinaryOp())
      return wordsIn(I.getType());
    return 1;
  }
}

unsigned MC6809TTIImpl::getInliningCallArgumentCostUnits(const CallBase &Call, unsigned ArgNo) const {
  if (!MC6809InlineCostByWidth)
    return 1;
  return wordsIn(Call.getArgOperand(ArgNo)->getType());
}

bool MC6809TTIImpl::shouldKeepLoopExitTest(const CmpInst &Cond, const Loop &L) const {
  if (!Cond.isEquality())
    return false;
  const auto *Zero = dyn_cast<Constant>(Cond.getOperand(1));
  const auto *Load = dyn_cast<LoadInst>(Cond.getOperand(0));
  if (!Zero || !Zero->isNullValue() || !Load || !L.contains(Load))
    return false;
  // Only a value that fits a register is tested by its load's flags.
  if (DL.getTypeSizeInBits(Load->getType()) > 16)
    return false;
  return !Load->hasOneUse();
}
