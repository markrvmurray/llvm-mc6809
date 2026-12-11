//===-- MC6809IndexCopy.cpp - Copy an index register with LEA -------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// On the 6809 a transfer between registers is six cycles, and the address of
// "nothing past an index register" is four:
//
//     tfr u,x        ->    leax ,u        (2 bytes each; 6 cycles, 4)
//
// LEAU and LEAS set no flags, like the transfer. LEAX and LEAY set Z, so a
// copy into X or Y is made this way only where Z is not read afterwards.
//
// Not on the 6309, whose transfer is four cycles in native mode.
//
// This is the last thing done to a copy: the copy propagation before it
// has had its turn. What comes after and wants to know a copy (the notes for
// the unwinder, which follow the frame pointer; the tracking of variables'
// locations) asks MC6809InstrInfo::isCopyInstr, which knows both forms.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809InstrInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"

using namespace llvm;

#define DEBUG_TYPE "mc6809-index-copy"

STATISTIC(NumCopies, "Number of index register copies made with LEA");

namespace {

class MC6809IndexCopy : public MachineFunctionPass {
public:
  static char ID;
  MC6809IndexCopy() : MachineFunctionPass(ID) { initializeMC6809IndexCopyPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 copy an index register with LEA"; }
};

} // namespace

char MC6809IndexCopy::ID = 0;

INITIALIZE_PASS(MC6809IndexCopy, DEBUG_TYPE, "MC6809 copy an index register with LEA", false, false)

MachineFunctionPass *llvm::createMC6809IndexCopyPass() { return new MC6809IndexCopy(); }

// The LEA that loads Dst with what a base register holds, and whether it
// sets Z.
static unsigned leaInto(Register Dst, bool &SetsZ) {
  SetsZ = Dst == MC6809::IX || Dst == MC6809::IY;
  if (Dst == MC6809::IX)
    return MC6809::LEAXi_o0;
  if (Dst == MC6809::IY)
    return MC6809::LEAYi_o0;
  if (Dst == MC6809::SU)
    return MC6809::LEAUi_o0;
  if (Dst == MC6809::SS)
    return MC6809::LEASi_o0;
  return 0;
}

bool MC6809IndexCopy::runOnMachineFunction(MachineFunction &MF) {
  const auto &STI = MF.getSubtarget<MC6809Subtarget>();
  if (STI.has6309() || skipFunction(MF.getFunction()))
    return false;
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();

  bool Changed = false;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : make_early_inc_range(MBB)) {
      if (MI.getOpcode() != MC6809::TFRp)
        continue;
      Register Dst = MI.getOperand(0).getReg(), Src = MI.getOperand(1).getReg();
      if (Dst == Src || !MC6809::INDEX16RegClass.contains(Src))
        continue;
      bool SetsZ;
      unsigned Lea = leaInto(Dst, SetsZ);
      if (!Lea || (SetsZ && (MC6809::flagUseAfter(MBB, MI, TRI).Named & MC6809CC::FlagZ)))
        continue;
      MachineInstr *Copy = BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(Lea)).addReg(Src, getKillRegState(MI.getOperand(1).isKill()));
      Copy->setFlags(MI.getFlags());
      if (SetsZ)
        Copy->addRegisterDead(MC6809::Z, &TRI);
      if (MI.getOperand(0).isDead())
        Copy->addRegisterDead(Dst, &TRI);
      MI.eraseFromParent();
      ++NumCopies;
      Changed = true;
    }
  return Changed;
}
