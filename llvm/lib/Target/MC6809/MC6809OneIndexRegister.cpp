//===-- MC6809OneIndexRegister.cpp - Make do with one index register -----===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// On OS-9 U is the base of the process's data area, so a function that needs
// a frame pointer takes Y for it and is left with X as its only index
// register. A register class of one is more than the register allocator can
// be relied on to manage: an instruction that reads two index registers has
// no allocation at all, and one value kept in X across an instruction that
// reads another through X leaves it nothing to spill. It reports that it
// ran out of registers.
//
// This pass runs last before register allocation, in such functions only,
// and leaves the allocator nothing to decide about X:
//
//   * Every 16-bit value that was to live in an index register lives in an
//     accumulator register instead: D, or one of the 16-bit registers in
//     the direct page, of which there are enough to share and to spill.
//
//   * An instruction that works on such a value in an index register and
//     has a form that does the same from the accumulator takes that form
//     (`stx ,y` becomes `std ,x`; `cmpx 2,y` becomes `cmpd 2,x`).
//
//   * Where an instruction must have an index register -- the base of an
//     address, the result of an LEA -- it is given X by name: the value is
//     copied into X before the instruction, or out of X after it. X is
//     remembered to hold the value for as long as nothing writes X, so a
//     second access through the same pointer costs no second copy.
//
//   * Where X is already carrying something across that instruction (an
//     argument on its way to a call), it is put back afterwards.
//
//   * An indirect call whose first argument is in X cannot have its target
//     in a register. The target is stored in a slot of the frame before the
//     arguments are set up, and the call is made through the slot
//     (`jsr [n,y]`).
//
//   * Inline assembly that names Y is refused: Y is the frame pointer.
//
// No virtual register is left that has to be X, so whatever the passes
// between here and the allocator do, and however the allocator splits what
// it is given, X is never asked for twice. An instruction that itself needs
// two index registers and has no accumulator form is reported here by name.
//
// The stack pointer and the other reserved registers are not values to be
// moved: an address formed from one of them in the same block is used from
// it directly, as the coalescer would have arranged.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809FrameLowering.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/IR/DiagnosticInfo.h"

#define DEBUG_TYPE "mc6809-one-index-register"

using namespace llvm;

STATISTIC(NumHomes, "Index values given an accumulator register to live in");
STATISTIC(NumForms, "Instructions changed to their accumulator form");
STATISTIC(NumCopies, "Copies into or out of the index register");
STATISTIC(NumReused, "Uses of a value the index register still held");
STATISTIC(NumInFlight, "Words on their way from memory to memory hinted to D");
STATISTIC(NumRestored, "Times the index register was put back after an instruction borrowed it");
STATISTIC(NumCalls, "Indirect calls made through a frame slot");

namespace {

class MC6809OneIndexRegister : public MachineFunctionPass {
public:
  static char ID;

  MC6809OneIndexRegister() : MachineFunctionPass(ID) { initializeMC6809OneIndexRegisterPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;

  StringRef getPassName() const override { return "MC6809 make do with one index register"; }

private:
  MachineRegisterInfo *MRI = nullptr;
  const TargetInstrInfo *TII = nullptr;
  const TargetRegisterInfo *TRI = nullptr;

  bool isIndexOnly(const TargetRegisterClass *RC) const { return RC && MC6809::INDEX16RegClass.hasSubClassEq(RC); }
  Register reservedSource(Register V, const MachineInstr &User) const;
  bool callThroughSlot(MachineInstr &MI);
  void accumulatorForm(MachineInstr &MI, Register Holds);
  void indexOperands(MachineInstr &MI, bool LiveAfter, Register &Holds);
  void rewriteBlock(MachineBasicBlock &MBB);
  void hintWordsInFlight(MachineBasicBlock &MBB);
  void refuse(MachineInstr &MI) const;
};

} // namespace

// The form of an index-register pseudo that takes the same operand in an
// accumulator register, and which operand that is. The two differ in the
// class of that operand and in nothing else: the other operands, the flags
// written and read, and the tied operands are the same.
static unsigned accumulatorTwin(unsigned Opc, unsigned &Op) {
  switch (Opc) {
  case MC6809::Load_iPtr_Imm:
    Op = 0;
    return MC6809::Load_i16_Imm;
  case MC6809::Load_iPtr_ImmKeepCC:
    Op = 0;
    return MC6809::Load_i16_ImmKeepCC;
  case MC6809::Load_iPtr_Mem:
    Op = 0;
    return MC6809::Load_i16_Mem;
  case MC6809::Load_iPtr_MemIndirect:
    Op = 0;
    return MC6809::Load_i16_MemIndirect;
  case MC6809::Load_iPtr_Sym:
    Op = 0;
    return MC6809::Load_i16_Sym;
  case MC6809::Load_iPtr_PostInc:
    Op = 0;
    return MC6809::Load_i16_PostInc;
  case MC6809::Load_iPtr_PreDec:
    Op = 0;
    return MC6809::Load_i16_PreDec;
  case MC6809::Store_iPtr_Mem:
    Op = 0;
    return MC6809::Store_i16_Mem;
  case MC6809::Store_iPtr_MemIndirect:
    Op = 0;
    return MC6809::Store_i16_MemIndirect;
  case MC6809::Store_iPtr_Sym:
    Op = 0;
    return MC6809::Store_i16_Sym;
  case MC6809::Store_iPtr_PostInc:
    Op = 1;
    return MC6809::Store_i16_PostInc;
  case MC6809::Store_iPtr_PreDec:
    Op = 1;
    return MC6809::Store_i16_PreDec;
  case MC6809::Compare_ptr_Imm:
    Op = 2;
    return MC6809::Compare_i16_Imm;
  case MC6809::Compare_ptr_Mem:
    Op = 2;
    return MC6809::Compare_i16_Mem;
  case MC6809::Compare_ptr_MemIndirect:
    Op = 2;
    return MC6809::Compare_i16_MemIndirect;
  case MC6809::Compare_ptr_Sym:
    Op = 2;
    return MC6809::Compare_i16_Sym;
  case MC6809::Compare_ptr_MemStep:
    Op = 3;
    return MC6809::Compare_i16_MemStep;
  case MC6809::Compare_ptr_Reg:
  case MC6809::Compare_ptr_RegIdx:
    Op = 2;
    return MC6809::Compare_i16_RegIdx;
  case MC6809::CompareBranch_ptr_Imm:
    Op = 1;
    return MC6809::CompareBranch_i16_Imm;
  case MC6809::CompareBranch_ptr_Mem:
    Op = 1;
    return MC6809::CompareBranch_i16_Mem;
  case MC6809::CompareBranch_ptr_Sym:
    Op = 1;
    return MC6809::CompareBranch_i16_Sym;
  case MC6809::CompareBranch_ptr_Reg:
    Op = 1;
    return MC6809::CompareBranch_i16_RegIdx;
  // The second source of a 16-bit operation, read from an index register.
  case MC6809::Add_i16_RegIdx:
    Op = 2;
    return MC6809::Add_i16_Reg;
  case MC6809::Sub_i16_RegIdx:
    Op = 2;
    return MC6809::Sub_i16_Reg;
  case MC6809::AddSetCarry_i16_RegIdx:
    Op = 2;
    return MC6809::AddSetCarry_i16_Reg;
  case MC6809::SubSetCarry_i16_RegIdx:
    Op = 2;
    return MC6809::SubSetCarry_i16_Reg;
  case MC6809::AddSetCarryUse_i16_RegIdx:
    Op = 2;
    return MC6809::AddSetCarryUse_i16_Reg;
  case MC6809::SubSetCarryUse_i16_RegIdx:
    Op = 2;
    return MC6809::SubSetCarryUse_i16_Reg;
  case MC6809::AddSetOverflow_i16_RegIdx:
    Op = 2;
    return MC6809::AddSetOverflow_i16_Reg;
  case MC6809::SubSetOverflow_i16_RegIdx:
    Op = 2;
    return MC6809::SubSetOverflow_i16_Reg;
  case MC6809::AddSetOverflowUse_i16_RegIdx:
    Op = 2;
    return MC6809::AddSetOverflowUse_i16_Reg;
  case MC6809::SubSetOverflowUse_i16_RegIdx:
    Op = 2;
    return MC6809::SubSetOverflowUse_i16_Reg;
  case MC6809::AND_i16_RegIdx:
    Op = 2;
    return MC6809::AND_i16_Reg;
  case MC6809::OR_i16_RegIdx:
    Op = 2;
    return MC6809::OR_i16_Reg;
  case MC6809::XOR_i16_RegIdx:
    Op = 2;
    return MC6809::XOR_i16_Reg;
  case MC6809::Compare_i16_RegIdx:
    Op = 3;
    return MC6809::Compare_i16_Reg;
  case MC6809::CompareBranch_i16_RegIdx:
    Op = 2;
    return MC6809::CompareBranch_i16_Reg;
  default:
    return 0;
  }
}

// The index-register instructions that read their operand as a value, to
// store it or to compare it, and never as an address.
static bool readsValueInIndex(unsigned Opc) {
  switch (Opc) {
  case MC6809::Store_iPtr_Mem:
  case MC6809::Store_iPtr_MemIndirect:
  case MC6809::Store_iPtr_Sym:
  case MC6809::Compare_ptr_Imm:
  case MC6809::Compare_ptr_Mem:
  case MC6809::Compare_ptr_MemIndirect:
  case MC6809::Compare_ptr_Sym:
  case MC6809::CompareBranch_ptr_Imm:
  case MC6809::CompareBranch_ptr_Mem:
  case MC6809::CompareBranch_ptr_Sym:
    return true;
  default:
    return false;
  }
}

// If V is nothing but a reserved register's value -- its one definition a
// copy of S, say -- and that register still holds it where User reads V,
// the register.
Register MC6809OneIndexRegister::reservedSource(Register V, const MachineInstr &User) const {
  if (!V.isVirtual() || !MRI->hasOneDef(V))
    return Register();
  const MachineInstr &Def = *MRI->def_instr_begin(V);
  if (!Def.isCopy() || Def.getOperand(0).getSubReg() || Def.getParent() != User.getParent())
    return Register();
  Register Source = Def.getOperand(1).getReg();
  if (!Source.isPhysical() || !MRI->isReserved(Source))
    return Register();
  MachineBasicBlock::const_iterator I = std::next(Def.getIterator()), E = Def.getParent()->end();
  for (; I != E && &*I != &User; ++I)
    if (I->modifiesRegister(Source, TRI))
      return Register();
  return I != E ? Source : Register();
}

bool MC6809OneIndexRegister::callThroughSlot(MachineInstr &MI) {
  if (MI.getOpcode() != MC6809::JSRi_o0 || !MI.getOperand(0).isReg() || !MI.getOperand(0).getReg().isVirtual())
    return false;
  // With nothing passed in X the target can be there.
  if (!MI.readsRegister(MC6809::IX, TRI))
    return false;

  // The arguments are set up between the call-frame marker and the call, X
  // among them: the target is put away before the marker.
  MachineFunction &MF = *MI.getMF();
  MachineBasicBlock &MBB = *MI.getParent();
  MachineBasicBlock::iterator Setup = MI.getIterator();
  while (Setup != MBB.begin() && Setup->getOpcode() != TII->getCallFrameSetupOpcode())
    --Setup;
  if (Setup->getOpcode() != TII->getCallFrameSetupOpcode())
    return false;

  Register Target = MI.getOperand(0).getReg();
  int Slot = MF.getFrameInfo().CreateStackObject(2, Align(1), /*isSpillSlot=*/false);
  MachinePointerInfo Where = MachinePointerInfo::getFixedStack(MF, Slot);
  BuildMI(MBB, Setup, MI.getDebugLoc(), TII->get(MC6809::Store_i16_Mem)).addReg(Target).addFrameIndex(Slot).addImm(0).addMemOperand(MF.getMachineMemOperand(Where, MachineMemOperand::MOStore, LLT::pointer(0, 16), Align(1)));

  MachineInstrBuilder Call = BuildMI(MBB, MI, MI.getDebugLoc(), TII->get(MC6809::JSR_iPtr_Mem)).addFrameIndex(Slot).addImm(0);
  // The register mask and the argument and result registers follow the
  // target.
  for (const MachineOperand &MO : drop_begin(MI.operands()))
    Call.add(MO);
  Call.addMemOperand(MF.getMachineMemOperand(Where, MachineMemOperand::MOLoad, LLT::pointer(0, 16), Align(1)));
  Call->setFlags(MI.getFlags());
  if (MI.shouldUpdateAdditionalCallInfo())
    MF.moveAdditionalCallInfo(&MI, Call);
  MI.eraseFromParent();
  ++NumCalls;
  return true;
}

// Take the accumulator form, for as long as there is one, of an instruction
// whose operand now lives in an accumulator register.
//
// Not where the operand is a value to be stored or compared that X has a
// copy of, and the instruction wants X for nothing else: `stx 2,s` and
// `cmpx #5` read it where it is, and an address just formed in X need not
// go through D to be stored.
void MC6809OneIndexRegister::accumulatorForm(MachineInstr &MI, Register Holds) {
  unsigned Op;
  while (unsigned Twin = accumulatorTwin(MI.getOpcode(), Op)) {
    const MachineOperand &MO = MI.getOperand(Op);
    if (!MO.isReg() || !MO.getReg().isVirtual() || MO.getSubReg() || MRI->getRegClass(MO.getReg()) != &MC6809::ACC16RegClass || reservedSource(MO.getReg(), MI))
      return;
    if (MO.getReg() == Holds && readsValueInIndex(MI.getOpcode()) && (!MI.isTerminator() || MI.getIterator() == MI.getParent()->getFirstTerminator()) && !MI.readsRegister(MC6809::IX, TRI) && !MI.modifiesRegister(MC6809::IX, TRI)) {
      bool OnlyThat = true;
      for (unsigned I = 0, E = MI.getNumOperands(); I != E && OnlyThat; ++I) {
        const MachineOperand &Other = MI.getOperand(I);
        if (!Other.isReg() || !Other.getReg().isVirtual() || Other.getReg() == Holds)
          continue;
        OnlyThat = !isIndexOnly(MI.getRegClassConstraint(I, TII, TRI)) || (Other.isUse() && !Other.getSubReg() && reservedSource(Other.getReg(), MI));
      }
      if (OnlyThat)
        return;
    }
    MI.setDesc(TII->get(Twin));
    ++NumForms;
  }
}

// MI cannot be had with one index register. Say so, and leave it well
// formed, each of its index operands in a register of its own, for the
// rest of the compilation to get through.
void MC6809OneIndexRegister::refuse(MachineInstr &MI) const {
  const Function &F = MI.getMF()->getFunction();
  F.getContext().diagnose(DiagnosticInfoUnsupported(F, Twine("an operation that needs two index registers (") + TII->getName(MI.getOpcode()) + ") in a function with a frame pointer on OS-9", MI.getDebugLoc()));

  MachineBasicBlock &MBB = *MI.getParent();
  MachineBasicBlock::iterator Before = MI.isTerminator() ? MBB.getFirstTerminator() : MI.getIterator();
  for (unsigned I = 0, E = MI.getNumOperands(); I != E; ++I) {
    MachineOperand &MO = MI.getOperand(I);
    if (!MO.isReg() || !MO.getReg().isVirtual() || MO.getSubReg())
      continue;
    const TargetRegisterClass *Wanted = MI.getRegClassConstraint(I, TII, TRI);
    if (!isIndexOnly(Wanted) || (MO.isDef() && MI.isTerminator()))
      continue;
    Register Index = MRI->createVirtualRegister(Wanted);
    if (MO.isDef())
      BuildMI(MBB, std::next(MI.getIterator()), MI.getDebugLoc(), TII->get(TargetOpcode::COPY), MO.getReg()).addReg(Index);
    else
      BuildMI(MBB, Before, MI.getDebugLoc(), TII->get(TargetOpcode::COPY), Index).addReg(MO.getReg());
    MO.setReg(Index);
  }
}

// Give X to the operands of MI that must be in an index register. LiveAfter
// says that X, as the function stood, carries a value past MI; Holds is the
// value X is known to have a copy of, coming in and going out.
void MC6809OneIndexRegister::indexOperands(MachineInstr &MI, bool LiveAfter, Register &Holds) {
  MachineBasicBlock &MBB = *MI.getParent();
  const DebugLoc &DL = MI.getDebugLoc();
  const bool ReadsX = MI.readsRegister(MC6809::IX, TRI), WritesX = MI.modifiesRegister(MC6809::IX, TRI);

  Register In, Out;
  SmallVector<MachineOperand *, 4> Ins, Outs;
  for (unsigned I = 0, E = MI.getNumOperands(); I != E; ++I) {
    MachineOperand &MO = MI.getOperand(I);
    if (!MO.isReg() || !MO.getReg().isVirtual() || MO.getSubReg())
      continue;
    const TargetRegisterClass *Wanted = MI.getRegClassConstraint(I, TII, TRI);
    if (!isIndexOnly(Wanted))
      continue;
    if (MO.isUse())
      if (Register Source = reservedSource(MO.getReg(), MI); Source && Wanted->contains(Source) && !MI.isRegTiedToDefOperand(I)) {
        MO.setReg(Source);
        MO.setIsKill(false);
        continue;
      }
    // One value in and one out share X: the first ends where the second
    // begins. Two in, or two out, are one too many.
    Register &Which = MO.isDef() ? Out : In;
    if (!Wanted->contains(MC6809::IX) || (Which.isValid() && Which != MO.getReg()))
      return refuse(MI);
    Which = MO.getReg();
    (MO.isDef() ? Outs : Ins).push_back(&MO);
  }
  if (!In.isValid() && !Out.isValid()) {
    if (WritesX)
      Holds = Register();
    return;
  }

  // X is in use by MI itself for something else.
  if (In.isValid() && ReadsX)
    return refuse(MI);
  // X is on its way past MI with something else in it: to be put back.
  const bool Borrowed = LiveAfter && (Out.isValid() || (!WritesX && Holds != In));
  MachineBasicBlock::iterator Before = MI.getIterator(), After = std::next(MI.getIterator());
  if (MI.isTerminator()) {
    // Nothing goes between the instructions that end a block, or after them.
    Before = MBB.getFirstTerminator();
    if (Out.isValid() || Borrowed || any_of(make_range(Before, MachineBasicBlock::iterator(MI)), [&](const MachineInstr &T) { return T.readsRegister(MC6809::IX, TRI) || T.modifiesRegister(MC6809::IX, TRI); }))
      return refuse(MI);
  }
  Register Carried = Holds;
  if (Borrowed && !Carried.isValid()) {
    Carried = MRI->createVirtualRegister(&MC6809::ACC16RegClass);
    BuildMI(MBB, Before, DL, TII->get(TargetOpcode::COPY), Carried).addReg(MC6809::IX);
  }

  if (In.isValid()) {
    if (Holds != In) {
      BuildMI(MBB, Before, DL, TII->get(TargetOpcode::COPY), MC6809::IX).addReg(In);
      ++NumCopies;
    } else {
      ++NumReused;
    }
    for (MachineOperand *MO : Ins) {
      MO->setReg(MC6809::IX);
      MO->setIsKill(false);
    }
    Holds = In;
  }
  if (Out.isValid()) {
    for (MachineOperand *MO : Outs) {
      MO->setReg(MC6809::IX);
      MO->setIsDead(false);
    }
    BuildMI(MBB, After, DL, TII->get(TargetOpcode::COPY), Out).addReg(MC6809::IX);
    ++NumCopies;
    Holds = Out;
  } else if (WritesX) {
    Holds = Register();
  }
  if (Borrowed) {
    BuildMI(MBB, After, DL, TII->get(TargetOpcode::COPY), MC6809::IX).addReg(Carried);
    ++NumRestored;
    Holds = Carried;
  }
}

void MC6809OneIndexRegister::rewriteBlock(MachineBasicBlock &MBB) {
  // Where X, as the block stands, carries a value past an instruction: an
  // argument on its way to a call, a result on its way out of one.
  SmallPtrSet<const MachineInstr *, 16> LiveAfter;
  bool Live = any_of(MBB.successors(), [](const MachineBasicBlock *Succ) { return Succ->isLiveIn(MC6809::IX); });
  for (const MachineInstr &MI : reverse(MBB)) {
    if (MI.isDebugInstr())
      continue;
    if (Live)
      LiveAfter.insert(&MI);
    if (MI.modifiesRegister(MC6809::IX, TRI))
      Live = false;
    if (MI.readsRegister(MC6809::IX, TRI))
      Live = true;
  }

  // The value X has a copy of. Values are defined once, so it stays true
  // until X is written.
  Register Holds;
  for (MachineInstr &MI : make_early_inc_range(MBB)) {
    if (MI.isDebugInstr() || MI.isPHI())
      continue;
    if (MI.isCopy()) {
      const MachineOperand &To = MI.getOperand(0), &From = MI.getOperand(1);
      if (To.getReg() == MC6809::IX)
        Holds = From.getReg().isVirtual() && !From.getSubReg() ? From.getReg() : Register();
      else if (MI.modifiesRegister(MC6809::IX, TRI))
        Holds = Register();
      else if (From.getReg() == MC6809::IX && To.getReg().isVirtual() && !To.getSubReg() && !Holds.isValid())
        Holds = To.getReg();
      continue;
    }
    // Nothing but the frame code may touch the frame pointer, and inline
    // assembly that asks for Y, or says it destroys it, would.
    if (MI.isInlineAsm() && (MI.readsRegister(MC6809::IY, TRI) || MI.modifiesRegister(MC6809::IY, TRI))) {
      const Function &F = MBB.getParent()->getFunction();
      F.getContext().diagnose(DiagnosticInfoUnsupported(F, "inline assembly that uses Y in a function with a frame pointer on OS-9, where Y is the frame pointer", MI.getDebugLoc()));
    }
    if (callThroughSlot(MI)) {
      Holds = Register();
      continue;
    }
    accumulatorForm(MI, Holds);
    indexOperands(MI, LiveAfter.count(&MI), Holds);
  }
}

// A word on its way from one place in memory to another is loaded into D and
// stored from D, whatever register it is given. In a direct-page register it
// goes there from D and comes back to D, and when D has something else in it
// that is pushed and pulled around each:
//     pshs d ; ldd ,x++ ; std <__rs2 ; puls d
//     pshs d ; ldd <__rs2 ; std ,x++ ; puls d
// The allocator weighs uses, and a count with three outweighs the word's
// two; that the count only passes through here, read by nothing between the
// load and the store, it does not see. With both pointers out of the index
// registers, a copying loop has nothing else to give the count.
//
// The word is hinted to D (MC6809RI::PreferD), which places it first.
// Whatever else would have had D waits in the direct page, where a use of it
// outside these few instructions finds D free. The hint is kept to where it
// was measured to pay:
//   - a block that is a loop by itself, where the push and the pull are
//     paid every time round (elsewhere the hint moved other values out of
//     D for as much as it saved);
//   - one word at a time: of words in flight together (a swap), the one
//     stored first, then the next loaded after that store. The other waits
//     in the direct page, read and written through D where D is free.
void MC6809OneIndexRegister::hintWordsInFlight(MachineBasicBlock &MBB) {
  if (!MBB.isSuccessor(&MBB))
    return;
  struct Flight {
    Register Word;
    unsigned From, To;
  };
  SmallVector<Flight, 4> Flights;
  DenseMap<const MachineInstr *, unsigned> At;
  for (const MachineInstr &MI : MBB)
    At[&MI] = At.size();
  for (MachineInstr &Load : MBB) {
    if (Load.isDebugInstr() || !Load.mayLoad() || Load.mayStore() || Load.isCall() || !Load.getNumOperands())
      continue;
    const MachineOperand &Def = Load.getOperand(0);
    if (!Def.isReg() || !Def.isDef() || !Def.getReg().isVirtual())
      continue;
    Register Word = Def.getReg();
    if (MRI->getRegClass(Word) != &MC6809::ACC16RegClass || !MRI->hasOneDef(Word) || !MRI->hasOneNonDBGUse(Word))
      continue;
    MachineInstr &Store = *MRI->use_instr_nodbg_begin(Word);
    if (Store.getParent() != &MBB || !Store.mayStore() || Store.mayLoad() || Store.isCall() || At[&Store] < At[&Load])
      continue;
    Flights.push_back({Word, At[&Load], At[&Store]});
  }
  // D holds one word at a time: of words in flight together, the one stored
  // first is taken, then the next that is loaded after that store.
  llvm::sort(Flights, [](const Flight &A, const Flight &B) { return A.To < B.To; });
  unsigned Free = 0;
  for (const Flight &F : Flights) {
    if (F.From < Free || MRI->getRegAllocationHint(F.Word).first)
      continue;
    Free = F.To;
    MRI->setRegAllocationHint(F.Word, MC6809RI::PreferD, MC6809::AD);
    ++NumInFlight;
  }
}

bool MC6809OneIndexRegister::runOnMachineFunction(MachineFunction &MF) {
  const auto &TFI = static_cast<const MC6809FrameLowering &>(*MF.getSubtarget().getFrameLowering());
  if (!TFI.hasOneIndexRegister(MF))
    return false;
  MRI = &MF.getRegInfo();
  TII = MF.getSubtarget().getInstrInfo();
  TRI = MF.getSubtarget().getRegisterInfo();

  // The values first, so that each instruction is looked at knowing where
  // all of its operands live.
  for (unsigned I = 0, E = MRI->getNumVirtRegs(); I != E; ++I) {
    Register V = Register::index2VirtReg(I);
    if (!isIndexOnly(MRI->getRegClassOrNull(V)) || MRI->reg_nodbg_empty(V))
      continue;
    MRI->setRegClass(V, &MC6809::ACC16RegClass);
    ++NumHomes;
  }

  for (MachineBasicBlock &MBB : MF)
    rewriteBlock(MBB);

  // A copy that nothing reads any more: of a reserved register whose
  // readers now name it, or out of X of a value whose every use found it
  // still there.
  SmallVector<MachineInstr *, 8> Unread;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB)
      if (MI.isCopy() && MI.getOperand(0).getReg().isVirtual() && MI.getOperand(1).getReg().isPhysical() && MRI->use_nodbg_empty(MI.getOperand(0).getReg()) && (MI.getOperand(1).getReg() == MC6809::IX || MRI->isReserved(MI.getOperand(1).getReg())))
        Unread.push_back(&MI);
  for (MachineInstr *MI : Unread) {
    for (MachineOperand &MO : make_early_inc_range(MRI->use_operands(MI->getOperand(0).getReg())))
      MO.getParent()->setDebugValueUndef();
    MI->eraseFromParent();
  }

  for (MachineBasicBlock &MBB : MF)
    hintWordsInFlight(MBB);
  return true;
}

char MC6809OneIndexRegister::ID = 0;

INITIALIZE_PASS(MC6809OneIndexRegister, DEBUG_TYPE, "MC6809 make do with one index register", false, false)

MachineFunctionPass *llvm::createMC6809OneIndexRegisterPass() { return new MC6809OneIndexRegister(); }
