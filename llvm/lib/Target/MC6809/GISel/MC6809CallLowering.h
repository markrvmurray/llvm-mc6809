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

  /// A stack argument of a call made as a jump that is written into the slot
  /// of the caller's own argument at the same offset and of the same size.
  struct TailStore {
    int64_t Offset;
    uint64_t Size;
    int FrameIndex;
  };

private:
  /// How a call made as a jump reaches its target: by name; through X or D,
  /// which the target is copied to; or by reading it from memory in the jump
  /// itself, at an offset from X, from a global, or from S as this function
  /// found it (an argument of its own).
  struct TailTarget {
    enum Kind { Named, InX, InD, AtX, AtGlobal, AtStack } How = Named;
    /// For AtX, the address to put in X; none if an argument is that address.
    Register Base;
    const GlobalValue *Global = nullptr;
    int64_t Offset = 0;
    /// For AtGlobal on OS-9, MO_OS9_DATA or MO_OS9_BSS: read at an offset
    /// from U, the data pointer.
    unsigned Flags = 0;
    /// The stack arguments that are not already in place, each written into
    /// the slot of this function's own argument it exactly covers.
    SmallVector<TailStore, 2> Stores;
  };

  bool isEligibleForTailCall(MachineIRBuilder &MIRBuilder, const CallLoweringInfo &Info, ArrayRef<ArgInfo> OutArgs, TailTarget &Target) const;

  bool lowerTailCall(MachineIRBuilder &MIRBuilder, CallLoweringInfo &Info, SmallVectorImpl<ArgInfo> &OutArgs, const TailTarget &Target) const;

  void splitToValueTypes(const ArgInfo &OrigArg, SmallVectorImpl<ArgInfo> &SplitArgs, const DataLayout &DL) const;
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_GISEL_MC6809CALLLOWERING_H
