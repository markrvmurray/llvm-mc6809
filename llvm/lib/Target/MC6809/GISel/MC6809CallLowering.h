//===-- MC6809CallLowering.h - Call lowering --------------------*- C++ -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file describes how to lower LLVM calls to machine code calls.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_GISEL_MC6809CALLLOWERING_H
#define LLVM_LIB_TARGET_MC6809_GISEL_MC6809CALLLOWERING_H

#include "llvm/CodeGen/FunctionLoweringInfo.h"
#include "llvm/CodeGen/GlobalISel/CallLowering.h"

namespace llvm {

class MC6809CallLowering : public CallLowering {
public:
  explicit MC6809CallLowering(const llvm::TargetLowering *TL) : CallLowering(TL) {}

  bool lowerReturn(MachineIRBuilder &MIRBuiler, const Value *Val, ArrayRef<Register> VRegs, FunctionLoweringInfo &FLI) const override;

  bool lowerFormalArguments(MachineIRBuilder &MIRBuilder, const Function &F, ArrayRef<ArrayRef<Register>> VRegs, FunctionLoweringInfo &FLI) const override;

  bool lowerCall(MachineIRBuilder &MIRBuilder, CallLoweringInfo &Info) const override;

  // MC6809 is big-endian (Motorola byte order). Enable GlobalISel BE support.
  bool enableBigEndian() const override { return true; }

  /// Whether a return that other paths share should be given a copy next to
  /// the call \p CI, so that the call can be made as a jump.
  static bool shouldCopyReturnFor(const CallInst &CI);

private:
  bool isEligibleForTailCall(MachineIRBuilder &MIRBuilder, const CallLoweringInfo &Info, ArrayRef<ArgInfo> OutArgs, MCRegister &Via) const;

  bool lowerTailCall(MachineIRBuilder &MIRBuilder, CallLoweringInfo &Info, SmallVectorImpl<ArgInfo> &OutArgs, MCRegister Via) const;

  void splitToValueTypes(const ArgInfo &OrigArg, SmallVectorImpl<ArgInfo> &SplitArgs, const DataLayout &DL) const;
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_GISEL_MC6809CALLLOWERING_H
