//===-- MC6809TargetTransformInfo.h - MC6809 specific TTI -------------*- C++
//-*-===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
/// \file
/// This file a TargetTransformInfo::Concept conforming object specific to the
/// MC6809 target machine. It uses the target's detailed information to
/// provide more precise answers to certain TTI queries, while letting the
/// target independent and default TTI implementations handle the rest.
///
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809TARGETTRANSFORMINFO_H
#define LLVM_LIB_TARGET_MC6809_MC6809TARGETTRANSFORMINFO_H

#include "MC6809TargetMachine.h"
#include "llvm/Analysis/TargetTransformInfo.h"
#include "llvm/CodeGen/BasicTTIImpl.h"
#include "llvm/CodeGen/TargetLowering.h"

namespace llvm {

extern cl::opt<bool> MC6809LSRCostModel;
extern cl::opt<bool> MC6809LSRFormulaRegsFirst;
extern cl::opt<bool> MC6809InlineCostByWidth;

class MC6809TTIImpl : public BasicTTIImplBase<MC6809TTIImpl> {
  typedef BasicTTIImplBase<MC6809TTIImpl> BaseT;
  typedef TargetTransformInfo TTI;
  friend BaseT;

  const MC6809Subtarget *ST;
  const MC6809TargetLowering *TLI;

  const MC6809Subtarget *getST() const { return ST; }
  const MC6809TargetLowering *getTLI() const { return TLI; }
  bool mightUseCTR(BasicBlock *BB, TargetLibraryInfo *LibInfo, SmallPtrSetImpl<const Value *> &Visited);

public:
  explicit MC6809TTIImpl(const MC6809TargetMachine *TM, const Function &F) : BaseT(TM, F.getParent()->getDataLayout()), ST(TM->getSubtargetImpl(F)), TLI(ST->getTargetLowering()) {}

  /// `inline` on a small helper is a request for speed, and -Os is a request
  /// for size that still wants speed where it is cheap. In 64K the second
  /// wins: a caller built for size inlines a helper marked `inline` when it
  /// would inline one that is not, and no sooner. Twelve copies of qsort's
  /// two swap helpers were 1,261 bytes for under 2% of its time.
  bool inlineHintRaisesThresholdAtOptSize() const override { return false; }

  /// An operation on a long is two 16-bit operations and on a long long
  /// four, and a multiply, divide, shift or compare that the legalizer makes
  /// a call is a call with its operands marshalled. Charged a flat one each,
  /// a helper that loops over a long long looked as cheap as one over a
  /// byte, and was inlined into every caller.
  unsigned getInliningInstructionCostUnits(const Instruction &I) const override;

  /// An argument is passed a word at a time, so the call that inlining
  /// removes is worth the words of its arguments, as the body that replaces
  /// it is charged the words it works on. Credited one for each argument
  /// whatever its width, a small function that takes a double or a long
  /// long was dearer inline than the call it replaced only on paper.
  unsigned getInliningCallArgumentCostUnits(const CallBase &Call, unsigned ArgNo) const override;

  /// With one 16-bit accumulator and two index registers, a loop's register
  /// count is what decides whether it spills into imaginary registers: when
  /// the loop strength reducer's own cost model says its solution is worse
  /// than what it started with (`while (*p) p++` rewritten as `p[i]` needs a
  /// second register), keep the original.
  bool shouldDropLSRSolutionIfLessProfitable() const override { return true; }

  /// A load sets N and Z by what it loads, so `while ((c = *s++))` with c
  /// used in the loop tests c with a branch alone (`ldb ,u+ ; beq`). Where
  /// the count is known all the same (the string is a constant, and the
  /// loop has been inlined beside it), a test of the pointer or of a counter
  /// in its place adds a compare or a decrement to every pass, and a counter
  /// is one more value to keep in three index registers, or on the stack
  /// across a call. The test stays. A load with no other use is different:
  /// the replacement lets it go.
  bool shouldKeepLoopExitTest(const CmpInst &Cond, const Loop &L) const override;

  /// A loop that walks memory does it best through `,x+` and `,x++`: the
  /// step costs no instruction and D is left alone. The loop strength
  /// reducer will not look for a pointer of its own for each access unless
  /// it is told so; without it, two strings read at the same index are two
  /// `leax d,x` a time round.
  TTI::AddressingModeKind getPreferredAddressingMode(const Loop *L, ScalarEvolution *SE) const override { return TTI::AMK_PostIndexed; }

  /// The auto-increment modes add one or two and the auto-decrement modes
  /// take one or two away, whatever the size of the access (`ldd ,x+` and
  /// `lda ,x++` are both instructions). No other step folds into an access,
  /// and a register that is not itself the address of one (a counter, a
  /// pointer read at an offset) has no access to fold its step into.
  bool isLegalIndexedStep(TTI::MemIndexedMode Mode, Type *AccessTy, int64_t Step) const override {
    if (!AccessTy)
      return false;
    if (Mode == TTI::MIM_PostInc)
      return Step == 1 || Step == 2;
    if (Mode == TTI::MIM_PreDec)
      return Step == -1 || Step == -2;
    return false;
  }

  /// The 6309's DIVD and DIVQ leave the quotient and the remainder both: a
  /// remainder costs no more than the quotient, up to 16 bits.
  bool hasDivRemOp(Type *DataType, bool IsSigned) const override { return ST->has6309() && DataType->isIntegerTy() && DataType->getIntegerBitWidth() <= 16; }

  /// An address that is a register plus a 16-bit index has no mode (see
  /// isLegalAddressingMode): it is computed with `leax d,x` through D every
  /// time, and D is where a loop's bytes are, saved round it. While a loop's
  /// values fit in the four 16-bit registers (D, X, Y, U), such a base add
  /// costs as much as the register a pointer induction variable would take
  /// instead (`sta ,x+`), and of two solutions that cost the same, the one
  /// with fewer adds is taken. Beyond four, a further register is a value
  /// kept in memory and stepped there, which costs no less than the add, so
  /// only registers count.
  static unsigned lsrWeight(const TTI::LSRCost &C) {
    const unsigned Regs = 4;
    return std::max(C.NumRegs, std::min(C.NumRegs + C.NumBaseAdds, Regs));
  }
  bool isLSRCostLess(const TTI::LSRCost &C1, const TTI::LSRCost &C2) const override {
    if (!MC6809LSRCostModel)
      return BaseT::isLSRCostLess(C1, C2);
    // Over four registers, every further value stepped round the loop is
    // stepped in memory: fewer steps first, then fewer adds.
    if (std::max(C1.NumRegs, C2.NumRegs) > 4)
      return std::make_tuple(lsrWeight(C1), C1.AddRecCost, C1.NumBaseAdds, C1.NumRegs, C1.NumIVMuls, C1.ScaleCost, C1.ImmCost, C1.SetupCost) <
             std::make_tuple(lsrWeight(C2), C2.AddRecCost, C2.NumBaseAdds, C2.NumRegs, C2.NumIVMuls, C2.ScaleCost, C2.ImmCost, C2.SetupCost);
    return std::make_tuple(lsrWeight(C1), C1.NumBaseAdds, C1.NumRegs, C1.AddRecCost, C1.NumIVMuls, C1.ScaleCost, C1.ImmCost, C1.SetupCost) <
           std::make_tuple(lsrWeight(C2), C2.NumBaseAdds, C2.NumRegs, C2.AddRecCost, C2.NumIVMuls, C2.ScaleCost, C2.ImmCost, C2.SetupCost);
  }
  /// A formula rated alone never holds more than four registers, so under
  /// isLSRCostLess a register it adds looks no dearer than an add it saves.
  /// Whether that trade pays depends on the loop's total: past four, the
  /// register is a value stepped in memory. Deleting a formula is for good,
  /// so judge the pair as though the loop were full, which is the order
  /// isLSRCostLess uses there: registers, then steps, then adds.
  bool isLSRFormulaCostLess(const TTI::LSRCost &C1, const TTI::LSRCost &C2) const override {
    if (!MC6809LSRCostModel || !MC6809LSRFormulaRegsFirst)
      return isLSRCostLess(C1, C2);
    return std::make_tuple(C1.NumRegs, C1.AddRecCost, C1.NumBaseAdds, C1.NumIVMuls, C1.ScaleCost, C1.ImmCost, C1.SetupCost) < std::make_tuple(C2.NumRegs, C2.AddRecCost, C2.NumBaseAdds, C2.NumIVMuls, C2.ScaleCost, C2.ImmCost, C2.SetupCost);
  }

  /// There are no vector registers. Saying so stops the SLP and loop
  /// vectorizers and VectorCombine from forming vector operations, which the
  /// legalizer does not handle and which could only be scalarized again.
  unsigned getNumberOfRegisters(unsigned ClassID) const override { return ClassID == 1 ? 0 : BaseT::getNumberOfRegisters(ClassID); }
  TypeSize getRegisterBitWidth(TargetTransformInfo::RegisterKind K) const override {
    if (K == TargetTransformInfo::RGK_Scalar)
      return TypeSize::getFixed(16);
    return K == TargetTransformInfo::RGK_FixedWidthVector ? TypeSize::getFixed(0) : TypeSize::getScalable(0);
  }
};

} // end namespace llvm

#endif
