//===-- MC6809ISelLowering.h - MC6809 DAG Lowering Interface ----------*- C++ -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the interfaces that MC6809 uses to lower LLVM code into a
// selection DAG.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809ISELLOWERING_H
#define LLVM_LIB_TARGET_MC6809_MC6809ISELLOWERING_H

#include "llvm/CodeGen/MachineJumpTableInfo.h"
#include "llvm/CodeGen/TargetLowering.h"

#include "llvm/Target/TargetMachine.h"

namespace llvm {

class MC6809Subtarget;
class MC6809TargetMachine;

class MC6809TargetLowering : public TargetLowering {
public:
  MC6809TargetLowering(const MC6809TargetMachine &TM, const MC6809Subtarget &STI);

  bool isSelectSupported(SelectSupportKind /*kind*/) const override { return false; }

  // While integer division isn't "cheap", long division is not all that much
  // slower than long multiplication, and the division->multiplication
  // optimization this disables performs multiplciation at double the width,
  // which is extraordinarily more expensive.
  bool isIntDivCheap(EVT VT, AttributeList Attr) const override { return true; }

  // The result of a comparison is in the flags, and making a value of it to
  // and with a flag from elsewhere costs several instructions; a branch on
  // each costs one more branch.
  bool branchOnConditionFromOtherBlock() const override { return true; }

  // Every floating-point operation is a call. What reads this is the pass
  // that copies a comparison into each block that uses its result, to save
  // keeping the result in a register: for a floating-point comparison each
  // copy is another call to the compare routine.
  bool useSoftFloat() const override { return true; }

  // CodeGenPrepare asks this of a call followed by a jump to a shared return,
  // and gives the call a return of its own if the answer is yes.
  bool mayBeEmittedAsTailCall(const CallInst *CI) const override;

  // The stack guard is read by LOAD_STACK_GUARD on the way in and on the way
  // out alike, which the selector turns into a volatile read of the global.
  // Without this the read on the way in is that pseudo regardless, and the
  // one on the way out a load whose memory operand names the guard's frame
  // slot in place of the global it reads.
  bool useLoadStackGuardNode(const Module &M) const override { return true; }
  bool areJTsAllowed(const Function *Fn) const override { return !Fn->getFnAttribute("no-jump-tables").getValueAsBool(); }

  // Bug #197: jump tables on MC6809 are *always* emitted as 16-bit
  // (Target − TableBase) label differences via MC6809AsmPrinter::
  // emitJumpTableInfo (regardless of relocation model — the dispatch
  // sequence `LEAX JT,PCR; LDD D,X; JMP D,X` consumes 16-bit
  // relative offsets in both Static and PIC builds). LLVM's default
  // `getJumpTableEncoding` flips to `EK_LabelDifference32` under PIC,
  // which doesn't match what the AsmPrinter actually emits and trips
  // the `EK_BlockAddress` assertion in `emitJumpTableInfo`. Pin the
  // entry kind to `EK_BlockAddress` — it's the kind the rest of the
  // backend has always assumed and the actual layout of the emitted
  // bytes is unaffected by the kind label.
  unsigned getJumpTableEncoding() const override { return MachineJumpTableInfo::EK_BlockAddress; }

  unsigned getNumRegistersForInlineAsm(LLVMContext &Context, EVT VT) const override;

  ConstraintType getConstraintType(StringRef Constraint) const override;

  MVT getRegisterTypeForCallingConv(LLVMContext &Context, CallingConv::ID CC, EVT VT, const ISD::ArgFlagsTy &Flags) const override;

  unsigned getNumRegistersForCallingConv(LLVMContext &Context, CallingConv::ID CC, EVT VT, const ISD::ArgFlagsTy &Flags) const override;

  std::pair<unsigned, const TargetRegisterClass *> getRegForInlineAsmConstraint(const TargetRegisterInfo *TRI, StringRef Constraint, MVT VT) const override;

  bool isLegalAddressingMode(const DataLayout &DL, const AddrMode &AM, Type *Ty, unsigned AddrSpace, Instruction *I = nullptr) const override;

  bool isTruncateFree(Type *SrcTy, Type *DstTy) const override;

  bool isZExtFree(Type *SrcTy, Type *DstTy) const override;

  LLT getOptimalMemOpLLT(const MemOp &Op, const AttributeList &FuncAttributes) const override { return LLT::scalar(8); }

  MachineBasicBlock *EmitInstrWithCustomInserter(MachineInstr &MI, MachineBasicBlock *MBB) const override;
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809ISELLOWERING_H
