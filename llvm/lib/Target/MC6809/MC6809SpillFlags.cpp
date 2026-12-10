//===-- MC6809SpillFlags.cpp - Flags of what the allocator puts in --------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Every load and store on the 6809 sets N and Z and clears V. The register
// allocator puts a spill, a reload or a constant loaded again wherever it
// needs the value, and takes it that an instruction of its own clobbers
// nothing: it will put one between a compare and the branch or the byte
// made from it,
//
//     cmpd #5 ; ldb 3,s ; bgt ...
//
// So what the target gives it are loads and stores that define no flags
// (the KeepCC forms), which is the truth as far as the allocator needs it:
// wherever the flags matter they are kept. This pass runs as soon as the
// registers are assigned, when the flags are ordinary registers and what
// tests them can be seen. One after which nothing tests a flag that it sets
// becomes the plain, flag-setting instruction, which is all but every one,
// and every later pass sees what it always has. One that stays is expanded
// with the flags saved round it,
//
//     cmpd #5 ; pshs cc ; ldb 4,s ; puls cc ; bgt ...
//
// A load or store leaves C alone, so one between an unsigned compare and
// the carry taken from it is plain.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809InstrInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"

#define DEBUG_TYPE "mc6809-spill-flags"

using namespace llvm;

STATISTIC(NumPlain, "Instructions from the register allocator after which no flag they set is tested");
STATISTIC(NumKeepFlags, "Instructions from the register allocator that have to keep the flags");

namespace {

class MC6809SpillFlags : public MachineFunctionPass {
public:
  static char ID;

  MC6809SpillFlags() : MachineFunctionPass(ID) { initializeMC6809SpillFlagsPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;

  MachineFunctionProperties getRequiredProperties() const override { return MachineFunctionProperties().setNoVRegs(); }
};

// The flags among those of Regs.
template <typename RangeT> unsigned flagsAmong(RangeT &&Regs, const TargetRegisterInfo &TRI) {
  unsigned Flags = 0;
  for (MCRegister Reg : Regs)
    for (auto [Flag, Bit] : MC6809::FlagRegs)
      if (TRI.regsOverlap(Reg, Flag))
        Flags |= Bit;
  return Flags;
}

#ifndef NDEBUG
// A compare's result is the whole of CC, and nothing between the compare
// and what takes the result may set a flag that the taker tests. The
// instruction selector sees to its own; of what the allocator puts in, the
// KeepCC forms are safe wherever they are, and a copy is safe unless it is
// to or from a direct-page register, which is a load or a store.
void checkCompareResultsArrive(MachineFunction &MF, const TargetRegisterInfo &TRI) {
  auto IsDirectPage = [](const MachineOperand &MO) { return MO.isReg() && MO.getReg().isPhysical() && (MC6809::Imag8RegClass.contains(MO.getReg()) || MC6809::Imag16RegClass.contains(MO.getReg())); };
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &Compare : MBB) {
      if (none_of(Compare.operands(), [](const MachineOperand &MO) { return MO.isReg() && MO.isDef() && !MO.isImplicit() && MO.getReg() == MC6809::CC; }))
        continue;
      auto Taker = std::find_if(std::next(MachineBasicBlock::iterator(Compare)), MBB.end(), [&](const MachineInstr &MI) { return MI.readsRegister(MC6809::CC, &TRI); });
      if (Taker == MBB.end())
        continue;
      unsigned Tested = MC6809::flagsTestedBy(*Taker);
      for (auto It = std::next(MachineBasicBlock::iterator(Compare)); It != Taker; ++It) {
        if (MC6809InstrInfo::getFlagSettingOpcode(It->getOpcode()))
          continue;
        unsigned Sets = 0;
        for (auto [Flag, Bit] : MC6809::FlagRegs)
          if (It->modifiesRegister(Flag, &TRI))
            Sets |= Bit;
        if (It->isCopy() && any_of(It->operands(), IsDirectPage))
          Sets |= MC6809CC::FlagsNZV;
        if (Sets & Tested) {
          errs() << "In " << MF.getName() << ", between a compare and what takes its result:\n  " << Compare << "  " << *It << "  " << *Taker;
          report_fatal_error("An instruction sets flags that a compare's result is still to be read from");
        }
      }
    }
  }
}
#endif

} // namespace

bool MC6809SpillFlags::runOnMachineFunction(MachineFunction &MF) {
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
#ifndef NDEBUG
  checkCompareResultsArrive(MF, TRI);
#endif
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &MI : MBB) {
      unsigned Plain = MC6809InstrInfo::getFlagSettingOpcode(MI.getOpcode());
      if (!Plain)
        continue;
      MC6809::FlagUse After = MC6809::flagUseAfter(MBB, MI, TRI);
      if (After.Tested & flagsAmong(TII.get(Plain).implicit_defs(), TRI)) {
        LLVM_DEBUG(dbgs() << "Keeps the flags: " << MI);
        ++NumKeepFlags;
        continue;
      }
      MI.setDesc(TII.get(Plain));
      MC6809::addMissingImplicitOperands(MI);
      // A flag that nothing so much as lists as read is dead.
      for (MachineOperand &MO : MI.implicit_operands())
        if (MO.isReg() && MO.isDef() && !(After.Named & flagsAmong(ArrayRef<MCRegister>(MO.getReg().asMCReg()), TRI)))
          MO.setIsDead();
      ++NumPlain;
      Changed = true;
    }
  }
  return Changed;
}

char MC6809SpillFlags::ID = 0;

INITIALIZE_PASS(MC6809SpillFlags, DEBUG_TYPE, "Give what the register allocator put in its flags", false, false)

MachineFunctionPass *llvm::createMC6809SpillFlagsPass() { return new MC6809SpillFlags(); }
