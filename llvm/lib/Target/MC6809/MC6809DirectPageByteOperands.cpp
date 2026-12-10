//===-- MC6809DirectPageByteOperands.cpp - Read a byte where it is -------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A wide add or subtract is done a byte at a time, each byte of an operand
// extracted into A or B. On the 6809 the first operand's word fills D, so an
// operand the allocator keeps in a direct-page register has its bytes
// extracted one by one and spilled to the stack, then read back by the
// operations:
//
//     ldd 2,x ; stb 1,s ; ldb <__rs1lo ; stb ,s ; ldb <__rs1hi ; stb 2,s ;
//     ldb 1,s ; addb ,s ; adca 2,s ; std 2,x
//
// The bytes were in the direct page all along. After register allocation,
// and before the frame is laid out, this pass finds a store to a spill slot
// of a byte just extracted from a direct-page register, whose every read --
// in the same block, with that register unchanged, and none reachable
// beyond it -- can take the byte in place: a byte add, subtract or carry-chain operation reads it
// as its second operand (`addb <__rs1lo`), and a reload becomes a copy from
// it. The extract, the store and the slot go:
//
//     ldd 2,x ; addb <__rs1lo ; adca <__rs1hi ; std 2,x
//
// and the late pass then makes the pair `addd <__rs1`.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/IR/DebugInfoMetadata.h"

#define DEBUG_TYPE "mc6809-dp-byte-operands"

using namespace llvm;

STATISTIC(NumSlotsRemoved, "Spilled direct-page bytes read in place instead");

namespace {

class MC6809DirectPageByteOperands : public MachineFunctionPass {
public:
  static char ID;

  MC6809DirectPageByteOperands() : MachineFunctionPass(ID) { initializeMC6809DirectPageByteOperandsPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;

  MachineFunctionProperties getRequiredProperties() const override { return MachineFunctionProperties().setNoVRegs(); }
};

} // namespace

// The register form of a byte operation that reads its second operand from
// a stack slot: same operands, with a register for the slot and offset.
static unsigned registerForm(unsigned Opc) {
  switch (Opc) {
  case MC6809::Add_i8_Mem:
    return MC6809::Add_i8_Reg;
  case MC6809::Sub_i8_Mem:
    return MC6809::Sub_i8_Reg;
  case MC6809::AddSetCarry_i8_Mem:
    return MC6809::AddSetCarry_i8_Reg;
  case MC6809::AddSetCarryUse_i8_Mem:
    return MC6809::AddSetCarryUse_i8_Reg;
  case MC6809::SubSetCarry_i8_Mem:
    return MC6809::SubSetCarry_i8_Reg;
  case MC6809::SubSetCarryUse_i8_Mem:
    return MC6809::SubSetCarryUse_i8_Reg;
  case MC6809::AddSetOverflow_i8_Mem:
    return MC6809::AddSetOverflow_i8_Reg;
  case MC6809::AddSetOverflowUse_i8_Mem:
    return MC6809::AddSetOverflowUse_i8_Reg;
  case MC6809::SubSetOverflow_i8_Mem:
    return MC6809::SubSetOverflow_i8_Reg;
  case MC6809::SubSetOverflowUse_i8_Mem:
    return MC6809::SubSetOverflowUse_i8_Reg;
  default:
    return 0;
  }
}

static bool isSlotAt(const MachineInstr &MI, unsigned OpIdx, int FI) {
  return MI.getNumOperands() > OpIdx + 1 && MI.getOperand(OpIdx).isFI() && MI.getOperand(OpIdx).getIndex() == FI && MI.getOperand(OpIdx + 1).isImm() && MI.getOperand(OpIdx + 1).getImm() == 0;
}

// Whether a store fills the slot's first byte, ending the life of what the
// slot held there: a store of any register, of any width (`sty` as much as
// `stb`), to the slot's start, that reads nothing of the slot.
static bool overwritesByte0(const MachineInstr &MI, int FI, const TargetInstrInfo &TII) {
  int Slot;
  return !MI.mayLoad() && TII.isStoreToStackSlot(MI, Slot) && Slot == FI && isSlotAt(MI, 1, FI);
}

// Whether the slot's first byte, as it stands at the end of MBB, can be read:
// some block reachable from it refers to the slot before overwriting that
// byte. Stack-slot colouring gives one slot to values whose lives do not
// meet, so another block naming the slot need not read this value.
static bool slotReadAfter(MachineBasicBlock &MBB, int FI, const TargetInstrInfo &TII) {
  SmallVector<MachineBasicBlock *, 8> Work(MBB.successors());
  SmallPtrSet<MachineBasicBlock *, 16> Seen;
  while (!Work.empty()) {
    MachineBasicBlock *B = Work.pop_back_val();
    if (!Seen.insert(B).second)
      continue;
    const MachineInstr *First = nullptr;
    for (const MachineInstr &MI : instructionsWithoutDebug(B->begin(), B->end()))
      if (any_of(MI.operands(), [&](const MachineOperand &MO) { return MO.isFI() && MO.getIndex() == FI; })) {
        First = &MI;
        break;
      }
    if (!First) {
      append_range(Work, B->successors());
      continue;
    }
    if (!overwritesByte0(*First, FI, TII))
      return true;
  }
  return false;
}

// A debug value that found its variable in the slot finds it in Reg. Where
// that cannot be said (no register given, an expression that works on the
// slot's address, a list of locations) the variable has no location from
// here on.
static void moveDebugValueOffSlot(MachineInstr &Dbg, int FI, Register Reg) {
  const bool Plain = Reg && Dbg.isNonListDebugValue() && Dbg.isDebugOffsetImm() && Dbg.getDebugOperand(0).isFI() && Dbg.getDebugExpression()->getNumElements() == 0;
  for (MachineOperand &MO : Dbg.debug_operands())
    if (MO.isFI() && MO.getIndex() == FI)
      MO.ChangeToRegister(Plain ? Reg : Register(), /*isDef=*/false, /*isImp=*/false, /*isKill=*/false, /*isDead=*/false, /*isUndef=*/false, /*isDebug=*/true);
  if (Plain)
    Dbg.getDebugOffset().ChangeToRegister(Register(), /*isDef=*/false, /*isImp=*/false, /*isKill=*/false, /*isDead=*/false, /*isUndef=*/false, /*isDebug=*/true);
}

bool MC6809DirectPageByteOperands::runOnMachineFunction(MachineFunction &MF) {
  if (skipFunction(MF.getFunction()))
    return false;
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  MachineFrameInfo &MFI = MF.getFrameInfo();

  // Every instruction that names each frame index. Debug values are kept
  // apart: they decide nothing here, or the code would depend on them.
  DenseMap<int, SmallVector<MachineInstr *, 4>> Refs, DebugRefs;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB)
      for (const MachineOperand &MO : MI.operands())
        if (MO.isFI())
          (MI.isDebugInstr() ? DebugRefs : Refs)[MO.getIndex()].push_back(&MI);

  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    for (auto It = MBB.begin(); It != MBB.end();) {
      MachineInstr &Store = *It++;
      if (Store.getOpcode() != MC6809::Store_i8_Mem || !Store.getOperand(1).isFI())
        continue;
      int FI = Store.getOperand(1).getIndex();
      // A compiler temporary: not fixed, not a variable's (no alloca
      // behind it). It may be wider than the byte where colouring gave it
      // to a wider value too; the byte's own reads are checked below.
      if (MFI.isFixedObjectIndex(FI) || MFI.getObjectAllocation(FI) || !isSlotAt(Store, 1, FI) || !Store.getOperand(0).isKill())
        continue;
      Register Byte = Store.getOperand(0).getReg();
      // The byte was just extracted from a direct-page register.
      auto PrevIt = Store.getIterator();
      MachineInstr *Extract = nullptr;
      while (PrevIt != MBB.begin()) {
        --PrevIt;
        if (PrevIt->isDebugInstr())
          continue;
        Extract = &*PrevIt;
        break;
      }
      if (!Extract || (Extract->getOpcode() != MC6809::EXTRACT_LO_i16 && Extract->getOpcode() != MC6809::EXTRACT_HI_i16) || Extract->getOperand(0).getReg() != Byte)
        continue;
      Register Wide = Extract->getOperand(1).getReg();
      if (!MC6809::Imag16RegClass.contains(Wide))
        continue;
      Register Src = TRI.getSubReg(Wide, Extract->getOpcode() == MC6809::EXTRACT_LO_i16 ? MC6809::sub_lo_byte : MC6809::sub_hi_byte);
      if (!Src)
        continue;
      // The store's reads: the references after it in this block, up to the
      // next store to the slot. Each must take the byte in place, and the
      // direct-page register must not change before the last of them. With
      // no later store here, a reference elsewhere could read this value.
      SmallVector<MachineInstr *, 4> Reads;
      // Debug values that find a variable in the stored byte, and whether
      // the direct-page register still held it there.
      SmallVector<std::pair<MachineInstr *, bool>, 2> DebugReads;
      bool OK = true, Covered = false, Changes = false;
      MachineInstr *Last = nullptr;
      for (MachineBasicBlock::iterator J = std::next(MachineBasicBlock::iterator(Store)); J != MBB.end(); ++J) {
        bool Names = any_of(J->operands(), [&](const MachineOperand &MO) { return MO.isFI() && MO.getIndex() == FI; });
        if (J->isDebugInstr()) {
          if (Names)
            DebugReads.push_back({&*J, !Changes});
          continue;
        }
        if (Names && overwritesByte0(*J, FI, TII)) {
          Covered = true;
          break;
        }
        if (Names) {
          bool Load = J->getOpcode() == MC6809::Load_i8_Mem && isSlotAt(*J, 1, FI) && (J->getOperand(0).getReg() == MC6809::AA || J->getOperand(0).getReg() == MC6809::AB);
          bool Op = registerForm(J->getOpcode()) && isSlotAt(*J, 2, FI) && (J->getOperand(0).getReg() == MC6809::AA || J->getOperand(0).getReg() == MC6809::AB);
          // A read after the direct-page register changed, or of a kind
          // that cannot take the byte in place, keeps the slot.
          if (Changes || (!Load && !Op)) {
            OK = false;
            break;
          }
          Reads.push_back(&*J);
          Last = &*J;
          continue;
        }
        if (J->isCall() || J->isInlineAsm() || J->modifiesRegister(Wide, &TRI))
          Changes = true;
      }
      if (!OK || Reads.empty())
        continue;
      if (!Covered && slotReadAfter(MBB, FI, TII))
        continue;
      // The register now lives to the last read: no kill before it.
      for (auto J = Extract->getIterator(); J != std::next(Last->getIterator()); ++J)
        for (MachineOperand &MO : J->operands())
          if (MO.isReg() && MO.isUse() && MO.getReg() && TRI.regsOverlap(MO.getReg(), Wide))
            MO.setIsKill(false);
      for (MachineInstr *R : Reads) {
        if (R->getOpcode() == MC6809::Load_i8_Mem) {
          BuildMI(MBB, R->getIterator(), R->getDebugLoc(), TII.get(TargetOpcode::COPY), R->getOperand(0).getReg()).addReg(Src);
        } else {
          // The read's own implicit operands are carried over, with what
          // they say of the flags: the register form is made without its
          // own, or it would name each of them twice.
          MachineInstr *New = MF.CreateMachineInstr(TII.get(registerForm(R->getOpcode())), R->getDebugLoc(), /*NoImplicit=*/true);
          MBB.insert(R->getIterator(), New);
          MachineInstrBuilder B(MF, New);
          B.add(R->getOperand(0)).add(R->getOperand(1)).addReg(Src);
          for (unsigned I = R->getNumExplicitOperands(), E = R->getNumOperands(); I != E; ++I)
            B.add(R->getOperand(I));
        }
        R->eraseFromParent();
      }
      auto &FIRefs = Refs[FI];
      for (MachineInstr *R : Reads)
        erase(FIRefs, R);
      erase(FIRefs, &Store);
      Store.eraseFromParent();
      Extract->eraseFromParent();
      // The byte is no longer in the slot: a debug value that looked for it
      // there looks in the register while that holds it.
      auto &FIDebugRefs = DebugRefs[FI];
      for (auto [Dbg, InRegister] : DebugReads) {
        moveDebugValueOffSlot(*Dbg, FI, InRegister ? Src : Register());
        erase(FIDebugRefs, Dbg);
      }
      if (FIRefs.empty()) {
        // Nothing else is kept in the slot, and it goes.
        for (MachineInstr *Dbg : FIDebugRefs)
          moveDebugValueOffSlot(*Dbg, FI, Register());
        FIDebugRefs.clear();
        MFI.RemoveStackObject(FI);
      }
      ++NumSlotsRemoved;
      Changed = true;
      It = MBB.begin(); // the iterator may have pointed at an erased read
    }
  }
  return Changed;
}

char MC6809DirectPageByteOperands::ID = 0;

INITIALIZE_PASS(MC6809DirectPageByteOperands, DEBUG_TYPE, "Read a spilled direct-page byte in place", false, false)

MachineFunctionPass *llvm::createMC6809DirectPageByteOperandsPass() { return new MC6809DirectPageByteOperands(); }
