//===-- MC6809IndexToAccumulator.cpp - Move a plain value from U to D ----===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A 16-bit value that is only loaded, stored, compared or stepped by a
// constant has an index-register form for all of it, so it is banked as an
// index value. When X is taken it gets U, which the function must then save
// and restore, though D may be free all along:
//
//     pshs u ; ldu 1,x ; leau 1,u ; stu 1,x ; puls u,pc
//
// After register allocation, and before the prologue is made, this pass
// moves such a value from U to D when D is neither live nor written
// anywhere U is live, and every instruction that touches U has an
// accumulator form with the same operands. U is then unused and not saved:
//
//     ldd 1,x ; addd #1 ; std 1,x ; rts
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809FrameLowering.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/LivePhysRegs.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"

#define DEBUG_TYPE "mc6809-index-to-acc"

using namespace llvm;

STATISTIC(NumMoved, "Functions whose U value moved to D");

namespace {

class MC6809IndexToAccumulator : public MachineFunctionPass {
public:
  static char ID;

  MC6809IndexToAccumulator() : MachineFunctionPass(ID) { initializeMC6809IndexToAccumulatorPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;

  MachineFunctionProperties getRequiredProperties() const override { return MachineFunctionProperties().setNoVRegs(); }
};

} // namespace

// The accumulator form of an index-register pseudo, and the operand that
// holds the value (every other register operand is an address or a label).
static unsigned accumulatorForm(unsigned Opc, unsigned &ValueOp) {
  ValueOp = 0;
  switch (Opc) {
  case MC6809::Load_iPtr_Imm:
    return MC6809::Load_i16_Imm;
  case MC6809::Load_iPtr_ImmKeepCC:
    return MC6809::Load_i16_ImmKeepCC;
  case MC6809::Load_iPtr_Mem:
    return MC6809::Load_i16_Mem;
  case MC6809::Load_iPtr_MemIndirect:
    return MC6809::Load_i16_MemIndirect;
  case MC6809::Load_iPtr_Sym:
    return MC6809::Load_i16_Sym;
  case MC6809::Store_iPtr_Mem:
    return MC6809::Store_i16_Mem;
  case MC6809::Store_iPtr_MemIndirect:
    return MC6809::Store_i16_MemIndirect;
  case MC6809::Store_iPtr_Sym:
    return MC6809::Store_i16_Sym;
  case MC6809::LEAPtrAdd_Imm:
    return MC6809::Add_i16_Imm;
  case MC6809::CompareBranch_ptr_Imm:
    ValueOp = 1;
    return MC6809::CompareBranch_i16_Imm;
  case MC6809::CompareBranch_ptr_Mem:
    ValueOp = 1;
    return MC6809::CompareBranch_i16_Mem;
  case MC6809::CompareBranch_ptr_Sym:
    ValueOp = 1;
    return MC6809::CompareBranch_i16_Sym;
  default:
    return 0;
  }
}

static bool isFlag(Register R) { return R == MC6809::NZ || R == MC6809::N || R == MC6809::Z || R == MC6809::V || R == MC6809::C || R == MC6809::CC; }

bool MC6809IndexToAccumulator::runOnMachineFunction(MachineFunction &MF) {
  if (skipFunction(MF.getFunction()))
    return false;
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const Register U = MC6809::SU, D = MC6809::AD;
  if (MRI.isReserved(U) || !MRI.isPhysRegModified(U) || MF.getFunction().getCallingConv() != CallingConv::C)
    return false;
  // An interrupt handler saves D as well; leave it alone.
  if (MF.getSubtarget<MC6809Subtarget>().getFrameLowering()->isISR(MF))
    return false;

  // Every instruction that touches U: a copy, a debug value, or one with an
  // accumulator form in which U is the value and nothing else.
  SmallVector<MachineInstr *, 16> Users;
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &MI : MBB) {
      bool Touches = false;
      for (const MachineOperand &MO : MI.operands())
        if (MO.isReg() && MO.getReg() && TRI.regsOverlap(MO.getReg(), U))
          Touches = true;
        else if (MO.isRegMask() && MO.clobbersPhysReg(U))
          Touches = true;
      if (!Touches)
        continue;
      if (MI.isCall() || MI.isInlineAsm())
        return false;
      if (MI.isDebugInstr()) {
        Users.push_back(&MI);
        continue;
      }
      if (MI.isCopy() || MI.isKill() || MI.isImplicitDef()) {
        for (const MachineOperand &MO : MI.operands())
          if (MO.isReg() && MO.getReg() && !TRI.regsOverlap(MO.getReg(), U) && TRI.regsOverlap(MO.getReg(), D))
            return false;
        if (MI.isCopy() && MI.getOperand(0).getSubReg() + MI.getOperand(1).getSubReg())
          return false;
        Users.push_back(&MI);
        continue;
      }
      unsigned ValueOp;
      if (!accumulatorForm(MI.getOpcode(), ValueOp))
        return false;
      for (unsigned I = 0, E = MI.getNumOperands(); I != E; ++I) {
        const MachineOperand &MO = MI.getOperand(I);
        if (!MO.isReg() || !MO.getReg())
          continue;
        bool IsValue = I == ValueOp || (MI.getOpcode() == MC6809::LEAPtrAdd_Imm && I == 1);
        if (TRI.regsOverlap(MO.getReg(), U) ? !IsValue : TRI.regsOverlap(MO.getReg(), D))
          return false;
      }
      Users.push_back(&MI);
    }
  }

  // D must be free wherever U is live: not live, and not written, by any
  // instruction other than U's own. LEA sets no flags and ADDD does, so the
  // flags must be dead after a step.
  for (MachineBasicBlock &MBB : MF) {
    LivePhysRegs Live(TRI);
    Live.addLiveOuts(MBB);
    auto DLive = [&]() { return !Live.available(MRI, D); };
    for (MachineInstr &MI : reverse(MBB)) {
      if (MI.isDebugInstr())
        continue;
      bool ULiveAfter = !Live.available(MRI, U);
      bool Own = is_contained(Users, &MI);
      if ((ULiveAfter || Own) && DLive())
        return false;
      if (ULiveAfter && !Own) {
        for (const MachineOperand &MO : MI.operands())
          if ((MO.isReg() && MO.isDef() && MO.getReg() && TRI.regsOverlap(MO.getReg(), D)) || (MO.isRegMask() && MO.clobbersPhysReg(D)))
            return false;
      }
      // A direct-page register loaded or stored while D holds something
      // else goes by way of another register. With U saved anyway, a later
      // pass carries it in U (`ldu 10,s ... tfr u,d ; std ,s`); without it,
      // D is pushed and pulled round the access, which costs more than the
      // save. Leave U where it is.
      if (MI.mayLoadOrStore() && !MI.modifiesRegister(D, &TRI) && DLive() && any_of(MI.operands(), [](const MachineOperand &MO) {
            return MO.isReg() && MO.getReg().isPhysical() && (MC6809::Imag16RegClass.contains(MO.getReg()) || MC6809::Imag8RegClass.contains(MO.getReg()));
          }))
        return false;
      if (MI.getOpcode() == MC6809::LEAPtrAdd_Imm)
        for (MCRegister F : {MCRegister(MC6809::N), MCRegister(MC6809::Z), MCRegister(MC6809::V), MCRegister(MC6809::C)})
          if (!Live.available(MRI, F))
            return false;
      Live.stepBackward(MI);
    }
    if (!Live.available(MRI, U) && DLive())
      return false;
  }
  if (!MRI.isReserved(D) && MF.front().isLiveIn(U))
    return false;

  for (MachineInstr *MI : Users) {
    unsigned ValueOp;
    if (unsigned Opc = MI->isDebugInstr() || MI->isCopy() || MI->isKill() || MI->isImplicitDef() ? 0 : accumulatorForm(MI->getOpcode(), ValueOp)) {
      bool IsStep = MI->getOpcode() == MC6809::LEAPtrAdd_Imm;
      MI->setDesc(TII.get(Opc));
      if (IsStep)
        for (MCRegister F : {MCRegister(MC6809::NZ), MCRegister(MC6809::V), MCRegister(MC6809::C)})
          MI->addOperand(MF, MachineOperand::CreateReg(F, /*isDef=*/true, /*isImp=*/true, /*isKill=*/false, /*isDead=*/true));
    }
    for (MachineOperand &MO : MI->operands())
      if (MO.isReg() && MO.getReg() == U)
        MO.setReg(D);
  }
  for (MachineBasicBlock &MBB : MF)
    if (MBB.isLiveIn(U)) {
      MBB.removeLiveIn(U);
      MBB.addLiveIn(D);
    }
  ++NumMoved;
  return true;
}

char MC6809IndexToAccumulator::ID = 0;

INITIALIZE_PASS(MC6809IndexToAccumulator, DEBUG_TYPE, "Move a plain value from U to D", false, false)

MachineFunctionPass *llvm::createMC6809IndexToAccumulatorPass() { return new MC6809IndexToAccumulator(); }
