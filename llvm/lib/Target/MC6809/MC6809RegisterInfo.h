//===-- MC6809RegisterInfo.h - MC6809 Register Information Impl -------*- C++
//-*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file contains the MC6809 implementation of the TargetRegisterInfo class.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809REGISTERINFO_H
#define LLVM_LIB_TARGET_MC6809_MC6809REGISTERINFO_H

#include "MC6809InstrCost.h"

#include "llvm/CodeGen/TargetRegisterInfo.h"

#define GET_REGINFO_HEADER
#include "MC6809GenRegisterInfo.inc"

namespace llvm {

class MC6809Subtarget;

class Triple;

namespace MC6809RI {
// Target register-allocation hint types (MachineRegisterInfo hint pairs).
enum HintType : unsigned {
  // A 16-bit value worked on in place on the 6809, which wants D. Set by
  // MC6809AccumulatorHints; the hinted register is AD.
  PreferD = 1,
  // A 16-bit value only ever compared in place, and defined outside every
  // loop it is compared in (a loop's bound), which wants a direct-page
  // register. Set by MC6809AccumulatorHints; no register is named.
  CompareBound = 2,
};
/// Whether Reg is used only as the second operand of 16-bit compares (and
/// by its own two-address computation).
bool onlyComparedInPlace(Register Reg, const MachineRegisterInfo &MRI);
} // namespace MC6809RI

class MC6809RegisterInfo : public MC6809GenRegisterInfo {
  std::unique_ptr<std::string[]> Imag8SymbolNames;

public:
  MC6809RegisterInfo();
  explicit MC6809RegisterInfo(const Triple &TT);

  const char *getImag8SymbolName(Register Reg) const { return Imag8SymbolNames[Reg].c_str(); }

  // What a register is called in assembly, which is not what it is called in
  // TableGen: `AD` is written `d`, `IX` is written `x`.  The default returns
  // the record name, and its own comment admits the assumption ("we are
  // assuming that the assembly name is equal to the TableGen name converted
  // to lower case") -- true for x86's EAX/eax, false here.  Inline-asm
  // clobbers are matched against this, so without the override `~{d}` finds
  // no register and is silently dropped.
  StringRef getRegAsmName(MCRegister Reg) const override;

  StringRef getDwarfMemoryRegister(MCRegister Reg, SmallVectorImpl<uint64_t> &Ops, unsigned &SizeInBytes) const override;

  const MCPhysReg *getCalleeSavedRegs(const MachineFunction *MF) const override;

  const uint32_t *getCallPreservedMask(const MachineFunction &MF, CallingConv::ID) const override;

  const TargetRegisterClass *getCrossCopyRegClass(const TargetRegisterClass *RC) const override;

  const TargetRegisterClass *getSubClassWithSubReg(const TargetRegisterClass *RC, unsigned Idx) const override;

  bool requiresRegisterScavenging(const MachineFunction &MF) const override {
    // Saving/restoring to stack may require temporary registers.
    return true;
  }

  bool requiresFrameIndexScavenging(const MachineFunction &MF) const override {
    // Saving/restoring to stack may require temporary registers.
    return true;
  }

  bool eliminateFrameIndex(MachineBasicBlock::iterator MI, int SPAdj, unsigned FIOperandNum, RegScavenger *RS = nullptr) const override;

  Register getFrameRegister(const MachineFunction &MF) const override;

  unsigned getCostlyRegEdgeWeight(const MachineFunction &MF) const override;

  bool isCostlyOutsideHints(Register VirtReg, MCRegister PhysReg, const MachineFunction &MF) const override;
  bool getRegAllocationHints(Register VirtReg, ArrayRef<MCPhysReg> Order, SmallSetVector<MCPhysReg, 16> &Hints, const MachineFunction &MF, const VirtRegMap *VRM = nullptr, const LiveRegMatrix *Matrix = nullptr) const override;

  void updateRegAllocHint(Register Reg, Register NewReg, MachineFunction &MF) const override;

  unsigned getRegAllocationPriority(Register Reg, const MachineRegisterInfo &MRI) const override;

  using TargetRegisterInfo::getSpillWeightScaleFactor;
  float getSpillWeightScaleFactor(Register Reg, const MachineRegisterInfo &MRI) const override;
  float getSpillWeightScaleFactor(const MachineInstr &MI, Register Reg) const override;

  bool shouldCoalesce(MachineInstr *MI, const TargetRegisterClass *SrcRC, unsigned SubReg, const TargetRegisterClass *DstRC, unsigned DstSubReg, const TargetRegisterClass *NewRC, LiveIntervals &LIS) const override;

  BitVector getReservedRegs(const MachineFunction &MF) const override;

  MC6809InstrCost copyCost(Register DestReg, Register SrcReg, const MC6809Subtarget &STI) const;
};

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809REGISTERINFO_H
