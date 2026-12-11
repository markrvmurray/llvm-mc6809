//===-- MC6809FrameLowering.cpp - MC6809 Frame Information ----------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file contains the MC6809 implementation of TargetFrameLowering class.
//
//===----------------------------------------------------------------------===//

#include "MC6809FrameLowering.h"

#include "MC6809.h"
#include "MC6809InstrBuilder.h"
#include "MC6809InstrInfo.h"
#include "MC6809MachineFunctionInfo.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/CodeGen/RegisterScavenging.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallSet.h"
#include "llvm/CodeGen/GlobalISel/CallLowering.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineOperand.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/PseudoSourceValue.h"
#include "llvm/CodeGen/TargetFrameLowering.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/IR/DiagnosticInfo.h"
#include "llvm/MC/MCContext.h"
#include "llvm/MC/MCDwarf.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/Support/Compiler.h"
#include "llvm/Support/ErrorHandling.h"

#define DEBUG_TYPE "mc6809-framelowering"

using namespace llvm;

MC6809FrameLowering::MC6809FrameLowering()
    // The stack is byte-aligned and stays so: a local declared with an
    // alignment is aligned by MC6809AlignedLocals, which rounds its address,
    // and never by rounding S. Saying the stack cannot be realigned also
    // holds every stack object made later to an alignment of one.
    : TargetFrameLowering(StackGrowsDown, /*StackAlignment=*/Align(1),
                          /*LocalAreaOffset=*/0, /*TransientStackAlignment=*/Align(1), /*StackRealignable=*/false) {}

bool MC6809FrameLowering::assignCalleeSavedSpillSlots(MachineFunction &MF, const TargetRegisterInfo *TRI, std::vector<CalleeSavedInfo> &CSI) const {
  for (CalleeSavedInfo &Info : CSI) {
    // Every callee-saved register is pushed on the hardware stack by
    // spillCalleeSavedRegisters, which PEI does not model as frame objects.
    // (A CSR rewritten to a direct-page location needs no push either.)
    Info.setTargetSpilled();
  }

  return true;
}

uint64_t MC6809FrameLowering::getHardStackCalleeSavedSize(const MachineFunction &MF) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const TargetRegisterInfo *TRI = MF.getRegInfo().getTargetRegisterInfo();

  uint64_t Size = 0;
  for (const CalleeSavedInfo &CSI : MFI.getCalleeSavedInfo()) {
    if (!CSI.isTargetSpilled())
      continue;
    const TargetRegisterClass *RC = TRI->getMinimalPhysRegClass(CSI.getReg());
    Size += TRI->getSpillSize(*RC);
  }
  return Size;
}

Register MC6809FrameLowering::getInitialCFARegister(const MachineFunction &MF) const { return MC6809::SS; }

// What the processor stacked before the first instruction ran.  A call pushes
// the return address.  An IRQ, NMI or software interrupt stacks the whole
// machine state -- CC, A, B, DP, X, Y, U and PC, with E and F after B on a
// 6309 in native mode, the mode a 6309 handler assumes -- and a FIRQ only CC
// and PC.  Listed from S at entry, lowest address first.
static ArrayRef<std::pair<MCRegister, unsigned>> entryFrame(const MachineFunction &MF, const MC6809FrameLowering &TFL) {
  static const std::pair<MCRegister, unsigned> Call[] = {{MC6809::PC, 2}};
  static const std::pair<MCRegister, unsigned> FIRQ[] = {{MC6809::CC, 1}, {MC6809::PC, 2}};
  static const std::pair<MCRegister, unsigned> Full[] = {{MC6809::CC, 1}, {MC6809::AA, 1}, {MC6809::AB, 1}, {MC6809::DP, 1}, {MC6809::IX, 2}, {MC6809::IY, 2}, {MC6809::SU, 2}, {MC6809::PC, 2}};
  static const std::pair<MCRegister, unsigned> Native[] = {{MC6809::CC, 1}, {MC6809::AA, 1}, {MC6809::AB, 1}, {MC6809::AE, 1}, {MC6809::AF, 1}, {MC6809::DP, 1}, {MC6809::IX, 2}, {MC6809::IY, 2}, {MC6809::SU, 2}, {MC6809::PC, 2}};
  if (!TFL.isISR(MF))
    return Call;
  if (TFL.isFIRQ(MF))
    return FIRQ;
  return MF.getSubtarget<MC6809Subtarget>().has6309() ? ArrayRef(Native) : ArrayRef(Full);
}

int64_t MC6809FrameLowering::entryCFAOffset(const MachineFunction &MF) const {
  int64_t Bytes = 0;
  for (const auto &Slot : entryFrame(MF, *this))
    Bytes += Slot.second;
  return Bytes;
}

int MC6809FrameLowering::getReturnAddressIndex(MachineFunction &MF) const {
  auto *FuncInfo = MF.getInfo<MC6809FunctionInfo>();
  if (!FuncInfo->ReturnAddressIndex) {
    // Fixed objects are placed as the incoming arguments are: offset 0 is
    // the first byte beyond a call's return address, two above S at entry.
    // The PC is the last thing in what was stacked before entry, so it is
    // at -2 after a call and further on in an interrupt handler.
    MachineFrameInfo &MFI = MF.getFrameInfo();
    int FI = MFI.CreateFixedObject(2, entryCFAOffset(MF) - 4, /*IsImmutable=*/true);
    // It is not this function's to lay out. Left on the default stack, an
    // object below offset 0 would have the frame's locals start beneath it.
    MFI.setStackID(FI, TargetStackID::NoAlloc);
    FuncInfo->ReturnAddressIndex = FI;
  }
  return *FuncInfo->ReturnAddressIndex;
}

bool MC6809FrameLowering::enableShrinkWrapping(const MachineFunction &MF) const {
  // Shrink-wrapping moves the prologue (LEAS -n,S; PSHS U; TFR S,U) past
  // early-exit blocks. On the MC6809, frame-relative accesses (n,U) require
  // U to be set up first. Shrink-wrapping can place these accesses before
  // the TFR S,U, causing incorrect addressing. Disable until the shrink-wrap
  // analysis understands U-relative addressing constraints.
  return false;
}

static void buildCFI(MachineBasicBlock &MBB, MachineBasicBlock::iterator I, const DebugLoc &DL, const MCCFIInstruction &CFIInst, MachineInstr::MIFlag Flag = MachineInstr::FrameSetup);

bool MC6809FrameLowering::spillCalleeSavedRegisters(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, ArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  MachineIRBuilder Builder(MBB, MI);
  MachineInstrSpan MIS(MI, &MBB);
  const MC6809Subtarget &STI = MBB.getParent()->getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();

  // There are intentionally very few CSRs, few enough to place on the hard
  // stack without much risk of overflow. This is the only across-calls way
  // the compiler uses the hard stack, since the free CSRs can then be used
  // with impunity. This is slightly more expensive than saving/resting values
  // directly on the hard stack, but it's significantly simpler.
  //
  // Non-INDEX16 non-AD/AW CSRs are routed through physreg $ad: COPY $ad, Reg
  // then PSHS D. We target $ad directly (not a virtual register in some
  // tightly-typed class) because (a) frame lowering runs post-regalloc so
  // physreg manipulation is the natural form and (b) avoiding a 1-register
  // vreg class here cooperates with the Layer-2 regalloc fix (bug #118):
  // no 1-register class exists for the coalescer to tighten i16 vregs to.
  //
  // Bug #175: bucket directly-pushable CSRs (INDEX16 + AD) into a SINGLE
  // fused PSHS — same encoding bytes either way (one opcode + one mask
  // byte regardless of how many regs are in the mask), but saves a whole
  // 2-byte PSHS per fused register. Hardware pushes high-mask-bit-first
  // (PC=0x80, S/U=0x40, Y=0x20, X=0x10, DP=0x08, B=0x04, A=0x02, CC=0x01;
  // AD = A+B = 0x06), so the fused encoding produces the SAME byte layout
  // as separate `pshs y; pshs x; pshs d` would have (Y at high addr, X
  // below, AD bytes at SP) — PEI-computed SP-relative offsets stay valid.
  // W has a push of its own (PSHSW).
  // The direct-page registers (only an interrupt handler saves those) have
  // no push of their own and go through an accumulator: a 16-bit one through
  // D, the 8-bit ones through A and B, two to a push. The accumulators are
  // free for this: the processor has stacked them, or, in a FIRQ handler, D
  // is in the fused push that comes first (see determineCalleeSaves).
  SmallVector<Register, 4> Fusible;
  SmallVector<Register, 4> Imag16;
  SmallVector<Register, 16> Imag8;
  bool HaveAW = false;
  for (const CalleeSavedInfo &CI : CSI) {
    Register Reg = CI.getReg();
    if (!CI.isTargetSpilled())
      continue;
    if (MC6809::INDEX16RegClass.contains(Reg) || Reg == MC6809::AD) {
      Fusible.push_back(Reg);
    } else if (Reg == MC6809::AW) {
      HaveAW = true;
    } else if (MC6809::Imag8RegClass.contains(Reg)) {
      Imag8.push_back(Reg);
    } else {
      assert(MC6809::Imag16RegClass.contains(Reg) && "callee-saved register with no way to push it");
      Imag16.push_back(Reg);
    }
  }

  // Sort Fusible by hardware-mask-descending so the source-list order
  // matches the order PSHS would push them. (Operand order in the MI
  // doesn't actually affect the encoded bitmask — the encoder just OR-s
  // bits — but keeping the source list sorted is good hygiene and
  // matches how the disassembler will print the fused form.)
  auto PshsMask = [](Register R) -> unsigned {
    switch (R) {
    case MC6809::SU:
    case MC6809::SS:
      return 0x40; // S/U
    case MC6809::IY:
      return 0x20;
    case MC6809::IX:
      return 0x10;
    case MC6809::DP:
      return 0x08;
    case MC6809::AB:
      return 0x04;
    case MC6809::AA:
      return 0x02;
    case MC6809::AD:
      return 0x06;
    case MC6809::CC:
      return 0x01;
    default:
      return 0;
    }
  };
  llvm::sort(Fusible, [&](Register A, Register B) { return PshsMask(A) > PshsMask(B); });

  // Say where each register went, so that a debugger finds the caller's
  // values rather than this function's: its slot as an offset from S just
  // after the push (.cfi_rel_offset), which the assembler turns into an
  // offset from the CFA.  What comes before the pushes is not known yet -- an
  // interrupt stacks more than a call (entryFrame), and a frame-pointer
  // prologue allocates its locals first -- and how far S has moved is
  // MC6809StackCFI's to say: it runs last, and notes every push.  A push stores the
  // highest mask bit first, so in a fused push the first register is the one
  // furthest from S.  Only the processor's own registers are described: the
  // direct-page ones an interrupt handler saves are memory, under DWARF
  // numbers no debugger knows (and beyond the register count CFIInstrInserter
  // sizes its tables by).
  // A register the interrupt stacked is described at the slot the processor
  // put it in (emitPrologue); a handler's own copy of it is not a second
  // location.
  const MCRegisterInfo *MRI = MBB.getParent()->getContext().getRegisterInfo();
  SmallSet<Register, 8> Stacked;
  for (const auto &Slot : entryFrame(*MBB.getParent(), *this))
    Stacked.insert(Slot.first);
  auto Pushed = [&](ArrayRef<std::pair<Register, unsigned>> Regs) {
    unsigned Above = 0;
    for (const auto &Slot : Regs)
      Above += Slot.second;
    for (const auto &[R, Bytes] : Regs) {
      Above -= Bytes;
      if (MC6809::Imag8RegClass.contains(R) || MC6809::Imag16RegClass.contains(R) || Stacked.count(R))
        continue;
      int DwarfReg = MRI->getDwarfRegNum(R, /*isEH=*/true);
      if (DwarfReg >= 0)
        buildCFI(MBB, Builder.getInsertPt(), {}, MCCFIInstruction::createRelOffset(nullptr, DwarfReg, Above));
    }
  };

  if (!Fusible.empty()) {
    auto MIB = Builder.buildInstr(MC6809::PSHSs);
    SmallVector<std::pair<Register, unsigned>, 4> Regs;
    for (Register R : Fusible) {
      MIB.addUse(R);
      Regs.push_back({R, 2});
    }
    Pushed(Regs);
  }
  for (Register R : Imag16) {
    Builder.buildCopy(Register(MC6809::AD), R);
    Builder.buildInstr(MC6809::PSHSs, {}, {Register(MC6809::AD)});
    Pushed({{R, 2}});
  }
  // Loaded with the direct-page instruction itself: a COPY from one of these
  // to A is expanded by way of B.  A push of D stores B, then A.
  for (unsigned I = 0, E = Imag8.size(); I < E; I += 2) {
    Builder.buildInstr(MC6809::LDAd).addReg(Imag8[I]);
    if (I + 1 == E) {
      Builder.buildInstr(MC6809::PSHSs, {}, {Register(MC6809::AA)});
      Pushed({{Imag8[I], 1}});
      break;
    }
    Builder.buildInstr(MC6809::LDBd).addReg(Imag8[I + 1]);
    Builder.buildInstr(MC6809::PSHSs, {}, {Register(MC6809::AD)});
    Pushed({{Imag8[I + 1], 1}, {Imag8[I], 1}});
  }
  // PSHSW and PULSW name no register operand; say here that this push reads
  // W and the pull below writes it, or the return that reads the restored W
  // reads a register nothing defined.
  if (HaveAW) {
    Builder.buildInstr(MC6809::PSHSWx, {}, {}).addReg(MC6809::AW, RegState::Implicit);
    Pushed({{MC6809::AW, 2}});
  }

  // Record that the frame pointer is killed by these instructions.
  for (auto &InsertedMI : make_range(MIS.begin(), MI))
    InsertedMI.setFlag(MachineInstr::FrameSetup);

  // The frame pointer will be generated after the last frame setup instruction.

  // Save registers to the soft stack afterwards, since this may require the
  // frame pointer.
  for (const CalleeSavedInfo &CI : CSI) {
    Register Reg = CI.getReg();
    if (CI.isTargetSpilled())
      continue;
    assert(!CI.isSpilledToReg());
    const TargetRegisterClass *RC = TRI->getMinimalPhysRegClass(Reg);
    TII.storeRegToStackSlot(MBB, Builder.getInsertPt(), Reg, true, CI.getFrameIdx(), RC, Register{});
  }

  return true;
}

template <typename F, typename VisitSet> static void visitReturnBlocks(MachineBasicBlock *MBB, const F &Func, VisitSet &VisitedBBs) {
  if (!VisitedBBs.insert(MBB).second)
    return;
  if (MBB->isReturnBlock())
    Func(*MBB);

  // Follow branches in BB and look for returns
  for (MachineBasicBlock *Succ : MBB->successors())
    visitReturnBlocks(Succ, Func, VisitedBBs);
}

template <typename F> static void visitReturnBlocks(MachineBasicBlock *MBB, const F &Func) {
  SmallSet<MachineBasicBlock *, 32> VisitedBBs;
  visitReturnBlocks(MBB, Func, VisitedBBs);
}

bool MC6809FrameLowering::restoreCalleeSavedRegisters(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, MutableArrayRef<CalleeSavedInfo> CSI, const TargetRegisterInfo *TRI) const {
  MachineIRBuilder Builder(MBB, MI);
  const MC6809Subtarget &STI = MBB.getParent()->getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  // Mirror of spillCalleeSavedRegisters: non-INDEX16 non-AW CSRs are
  // routed through physreg $ad (PULS D → COPY CSR, $ad). See the note
  // on the spill side for why we target $ad directly.

  for (const CalleeSavedInfo &CI : reverse(CSI)) {
    Register Reg = CI.getReg();
    if (CI.isTargetSpilled())
      continue;
    assert(!CI.isSpilledToReg());
    const TargetRegisterClass *RC = TRI->getMinimalPhysRegClass(Reg);
    TII.loadRegFromStackSlot(MBB, Builder.getInsertPt(), Reg, CI.getFrameIdx(), RC, Register{});
  }

  // Begin tracking the frame pointer exclusion region only after all soft stack
  // CSR restores are emitted.
  MachineInstrSpan MIS(MI, &MBB);

  // Mirror of the spill side: the registers that PULS takes directly come
  // off in one fused instruction, last, since they went on first. PULS pops
  // in a fixed hardware order whatever order its operands are written in.
  SmallVector<Register, 4> Fusible;
  SmallVector<Register, 4> Imag16;
  SmallVector<Register, 16> Imag8;
  bool HaveAW = false;
  for (const CalleeSavedInfo &CI : CSI) {
    Register Reg = CI.getReg();
    if (!CI.isTargetSpilled())
      continue;
    if (MC6809::INDEX16RegClass.contains(Reg) || Reg == MC6809::AD)
      Fusible.push_back(Reg);
    else if (Reg == MC6809::AW)
      HaveAW = true;
    else if (MC6809::Imag8RegClass.contains(Reg))
      Imag8.push_back(Reg);
    else
      Imag16.push_back(Reg);
  }

  // Restore order is the inverse of spill: W, then the direct-page registers
  // back through the accumulators, then the fused PULS.
  if (HaveAW)
    Builder.buildInstr(MC6809::PULSWx, {}, {}).addReg(MC6809::AW, RegState::ImplicitDefine);
  // The 8-bit direct-page registers were pushed two at a time, with an odd
  // one last and on its own; undo that from the end.
  auto StoreByte = [&](unsigned Opc, Register Acc, Register Imag) { Builder.buildInstr(Opc).addReg(Imag, RegState::Undef).addUse(Acc, RegState::Implicit).addReg(Imag, RegState::ImplicitDefine); };
  for (unsigned I = Imag8.size() & ~1u, E = Imag8.size();; I -= 2) {
    if (I < E) {
      if (I + 1 == E) {
        Builder.buildInstr(MC6809::PULSs, {Register(MC6809::AA)}, {});
        StoreByte(MC6809::STAd, MC6809::AA, Imag8[I]);
      } else {
        Builder.buildInstr(MC6809::PULSs, {Register(MC6809::AD)}, {});
        StoreByte(MC6809::STAd, MC6809::AA, Imag8[I]);
        StoreByte(MC6809::STBd, MC6809::AB, Imag8[I + 1]);
      }
    }
    if (I == 0)
      break;
  }
  for (Register R : reverse(Imag16)) {
    Builder.buildInstr(MC6809::PULSs, {Register(MC6809::AD)}, {});
    Builder.buildCopy(R, Register(MC6809::AD));
  }
  if (!Fusible.empty()) {
    // Build the PULS with all Fusible regs as DEFs (unlike PSHS, which
    // takes them as USEs). The encoder iterates explicit operands and
    // OR-s bitmask bits regardless of def/use status, so source-list
    // order doesn't affect the encoded mask — but we keep the same
    // mask-descending sort as the spill side for output consistency.
    auto PshsMask = [](Register R) -> unsigned {
      switch (R) {
      case MC6809::SU:
      case MC6809::SS:
        return 0x40;
      case MC6809::IY:
        return 0x20;
      case MC6809::IX:
        return 0x10;
      case MC6809::DP:
        return 0x08;
      case MC6809::AB:
        return 0x04;
      case MC6809::AA:
        return 0x02;
      case MC6809::AD:
        return 0x06;
      case MC6809::CC:
        return 0x01;
      default:
        return 0;
      }
    };
    llvm::sort(Fusible, [&](Register A, Register B) { return PshsMask(A) > PshsMask(B); });
    auto MIB = Builder.buildInstr(MC6809::PULSs);
    for (Register R : Fusible)
      MIB.addDef(R);
  }

  // Mark the CSRs as used by the return to ensure Machine Copy Propagation
  // doesn't remove the copies that set them.
  visitReturnBlocks(&MBB, [&CSI](MachineBasicBlock &MBB) {
    assert(MBB.rbegin()->isReturn());
    for (const CalleeSavedInfo &CI : CSI)
      MBB.rbegin()->addOperand(MachineOperand::CreateReg(CI.getReg(), /*isDef=*/false, /*isImp=*/true));
  });

  // Record that the frame pointer is killed by these instructions.
  for (auto &InsertedMI : make_range(MIS.begin(), MI))
    InsertedMI.setFlag(MachineInstr::FrameDestroy);

  return true;
}

bool MC6809FrameLowering::enableCalleeSaveSkip(const MachineFunction &MF) const {
  assert(MF.getFunction().hasFnAttribute(Attribute::NoReturn) && MF.getFunction().hasFnAttribute(Attribute::NoUnwind) && !MF.getFunction().hasFnAttribute(Attribute::UWTable));
  return true;
}

void MC6809FrameLowering::determineCalleeSaves(MachineFunction &MF, BitVector &SavedRegs, RegScavenger *RS) const {
  TargetFrameLowering::determineCalleeSaves(MF, SavedRegs, RS);

  // If we have a frame pointer, the frame register (U, or on OS-9 Y) needs
  // to be saved as well, since the code that uses it hasn't yet been emitted.
  if (hasFP(MF))
    SavedRegs.set(MF.getSubtarget().getRegisterInfo()->getFrameRegister(MF));

  // A direct-page register is saved by loading it into D and pushing that.
  // In a FIRQ handler D belongs to the interrupted code, so it is saved
  // first whenever one of them is, even if the body never touches D. (On the
  // other interrupts the processor has stacked D already.)
  if (isFIRQ(MF)) {
    auto Saved = [&](MCPhysReg Reg) { return SavedRegs.test(Reg); };
    if (any_of(MC6809::Imag16RegClass, Saved) || any_of(MC6809::Imag8RegClass, Saved))
      SavedRegs.set(MC6809::AD);
  }
}

// The byte slots that hold the two halves of one 16-bit value, as (low,
// high) pairs. Narrowed 16-bit arithmetic gives its result as two byte
// values; when both are spilled they get a slot each, and the merge that
// puts the word together again reads both (MERGE_LOHI_i16_Mem2). A slot is
// in at most one pair: the first merge that names it decides.
static SmallVector<std::pair<int, int>, 8> halfWordSlotPairs(const MachineFunction &MF) {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  SmallVector<std::pair<int, int>, 8> Pairs;
  SmallSet<int, 16> Paired;
  auto ByteSlot = [&](const MachineOperand &MO) { return MO.isFI() && MO.getIndex() >= 0 && !MFI.isDeadObjectIndex(MO.getIndex()) && MFI.getObjectSize(MO.getIndex()) == 1 && MFI.getStackID(MO.getIndex()) == TargetStackID::Default; };
  for (const MachineBasicBlock &MBB : MF)
    for (const MachineInstr &MI : MBB) {
      if (MI.getOpcode() != MC6809::MERGE_LOHI_i16_Mem2 || !ByteSlot(MI.getOperand(1)) || !ByteSlot(MI.getOperand(3)))
        continue;
      int Lo = MI.getOperand(1).getIndex(), Hi = MI.getOperand(3).getIndex();
      if (Lo == Hi || Paired.count(Lo) || Paired.count(Hi))
        continue;
      Paired.insert(Lo);
      Paired.insert(Hi);
      Pairs.push_back({Lo, Hi});
    }
  return Pairs;
}

// Lay the two byte slots of a 16-bit value next to each other, high byte at
// the lower address, as the processor stores a word. The byte stores that
// fill them and the byte loads that read them are then accesses to one
// 16-bit location, which the late pass makes into `std` and `ldd` (or a load
// straight into an index register), where slots laid out apart cost two
// instructions each way and a merge through D.
//
// The stack grows down and the objects are given addresses in the order of
// this list, each below the one before: so the low byte's slot goes directly
// ahead of the high byte's.
//
// Under a frame pointer the objects are addressed at negative offsets from
// it, the first of the list nearest: sixteen bytes cost no offset byte and
// 128 cost one. The small ones go there -- the scalars and the register
// allocator's slots, which are read and written most -- and the arrays
// beyond them.
void MC6809FrameLowering::orderFrameObjects(const MachineFunction &MF, SmallVectorImpl<int> &ObjectsToAllocate) const {
  if (hasFP(MF)) {
    const MachineFrameInfo &MFI = MF.getFrameInfo();
    stable_sort(ObjectsToAllocate, [&](int A, int B) { return MFI.getObjectSize(A) < MFI.getObjectSize(B); });
  }
  auto Pairs = halfWordSlotPairs(MF);
  if (Pairs.empty())
    return;
  DenseMap<int, std::pair<int, int>> PairOf;
  SmallSet<int, 16> ToAllocate;
  for (int Obj : ObjectsToAllocate)
    ToAllocate.insert(Obj);
  for (auto &P : Pairs)
    if (ToAllocate.count(P.first) && ToAllocate.count(P.second)) {
      PairOf[P.first] = P;
      PairOf[P.second] = P;
    }
  SmallVector<int, 16> Ordered;
  SmallSet<int, 16> Done;
  for (int Obj : ObjectsToAllocate) {
    if (Done.count(Obj))
      continue;
    auto It = PairOf.find(Obj);
    if (It == PairOf.end()) {
      Ordered.push_back(Obj);
      continue;
    }
    Ordered.push_back(It->second.first);  // low byte: the higher address
    Ordered.push_back(It->second.second); // high byte: just below it
    Done.insert(It->second.first);
    Done.insert(It->second.second);
  }
  ObjectsToAllocate.assign(Ordered.begin(), Ordered.end());
}

void MC6809FrameLowering::processFunctionBeforeFrameFinalized(MachineFunction &MF, RegScavenger *RS) const {
  // No emergency spill slot is reserved for the register scavenger: frame
  // index elimination on this target creates no virtual registers, so PEI's
  // scavenger never has anything to spill (and the post-RA pseudo scavenging
  // pass runs its own scavenger). Reserving one put two dead bytes in every
  // frame -- a longer prologue and larger local offsets in every function
  // that keeps a frame, and an unused LEAS pair in leaves.

  MachineFrameInfo &MFI = MF.getFrameInfo();
  auto &FuncInfo = *MF.getInfo<MC6809FunctionInfo>();

  // Bug #387 (S2): in a static-stack function, move the spill slots off the
  // dynamic stack into static memory. This runs before calculateFrameObjectsOffsets,
  // which skips non-Default stack IDs — so the marked slots drop out of
  // StackSize (the dynamic frame shrinks) and keep the static offset assigned
  // here. The whole local frame is eligible (spill slots AND ordinary /
  // address-taken locals): every Default local object is reached through a
  // pseudo that eliminateFrameIndex rewrites to a _Sym (extended/absolute)
  // form — Load/Store for value access, Add/Sub for in-place i32 arithmetic,
  // LEA for an address-of. Only fixed objects (incoming args, negative index,
  // excluded by the seq starting at 0) and variable-sized objects stay dynamic.
  // MC6809StaticStackAlloc later lays these per-function regions out
  // non-overlappingly across the call graph.
  if (usesStaticStack(MF)) {
    const MC6809InstrInfo &TII = *static_cast<const MC6809InstrInfo *>(MF.getSubtarget().getInstrInfo());
    // A local can move to the static frame only if every instruction that
    // reaches it through a frame-index operand has a _Sym (extended-addressing)
    // lowering — otherwise eliminateFrameIndex could not rewrite that access
    // and would assert. Collect the locals with any non-lowerable accessor;
    // those stay on the dynamic frame.
    SmallSet<int, 8> NotLowerable;
    for (const MachineBasicBlock &MBB : MF)
      for (const MachineInstr &MI : MBB) {
        if (TII.getStaticSymOpcode(MI.getOpcode()))
          continue;
        for (const MachineOperand &MO : MI.operands())
          if (MO.isFI())
            NotLowerable.insert(MO.getIndex());
      }
    // Persist for eliminateFrameIndex's LATE spill-slot marking: a slot with
    // mixed accessors (one _Sym-capable, one not) stays dynamic and must not
    // be moved to the static frame when the _Sym-capable access is rewritten
    // first — the non-lowerable accessor would then hit the static assert.
    FuncInfo.StaticNotLowerable = NotLowerable;
    // The two byte slots of a 16-bit value go next to each other here too
    // (see orderFrameObjects): the high byte first, since this region grows
    // up.
    DenseMap<int, int> LoOfHi, HiOfLo;
    for (auto &P : halfWordSlotPairs(MF))
      if (!NotLowerable.count(P.first) && !NotLowerable.count(P.second)) {
        HiOfLo[P.first] = P.second;
        LoOfHi[P.second] = P.first;
      }
    int64_t Offset = 0;
    auto Place = [&](int Idx) {
      MFI.setStackID(Idx, TargetStackID::Mc6809Static);
      MFI.setObjectOffset(Idx, Offset);
      Offset += MFI.getObjectSize(Idx); // Static stack grows up.
    };
    for (int Idx : seq(0, MFI.getObjectIndexEnd())) {
      if (MFI.isDeadObjectIndex(Idx) || MFI.isVariableSizedObjectIndex(Idx) || MFI.getStackID(Idx) != TargetStackID::Default || NotLowerable.count(Idx))
        continue;
      if (auto It = HiOfLo.find(Idx); It != HiOfLo.end()) {
        Place(It->second);
        Place(Idx);
      } else if (auto It = LoOfHi.find(Idx); It != LoOfHi.end()) {
        Place(Idx);
        Place(It->second);
      } else {
        Place(Idx);
      }
    }
    // Seed the running offset so slots created after frame finalisation
    // (markSpillSlotStatic from eliminateFrameIndex) land in the same
    // static region.
    FuncInfo.NextStaticStackOffset = Offset;
  }
}

// Bug #387: place a spill slot created after frame finalisation into the
// static-stack region, if this is a static-stack
// function. Mirrors the processFunctionBeforeFrameFinalized marking: static
// stack ID + a growing static offset. A no-op for ordinary dynamic frames, so
// the slot then keeps its normal U-relative placement.
void MC6809FrameLowering::markSpillSlotStatic(MachineFunction &MF, int FI) const {
  if (!usesStaticStack(MF))
    return;
  auto &FuncInfo = *MF.getInfo<MC6809FunctionInfo>();
  MachineFrameInfo &MFI = MF.getFrameInfo();
  MFI.setStackID(FI, TargetStackID::Mc6809Static);
  MFI.setObjectOffset(FI, FuncInfo.NextStaticStackOffset);
  FuncInfo.NextStaticStackOffset += MFI.getObjectSize(FI);
}

MachineBasicBlock::iterator MC6809FrameLowering::eliminateCallFramePseudoInstr(MachineFunction &MF, MachineBasicBlock &MBB, MachineBasicBlock::iterator MI) const {
  int64_t Offset = MI->getOperand(0).getImm();

  // If we've already reserved the outgoing call frame in the prolog/epilog, the
  // pseudo can be summarily removed.
  if (hasReservedCallFrame(MF) || !Offset)
    return MBB.erase(MI);

  // Increment/decrement the stack pointer to reserve space for the call frame.
  MachineIRBuilder Builder(MBB, MI);
  if (MI->getOpcode() == MF.getSubtarget().getInstrInfo()->getCallFrameSetupOpcode())
    Offset = -Offset;
  offsetSP(Builder, Offset);
  return MBB.erase(MI);
}

// Bug #164 Tier 2: emit a CFI_INSTRUCTION MI at position I in MBB.
// Mirrors the MSP430 / AArch64 pattern: add the MCCFIInstruction to the
// MachineFunction's frame-instruction table, then build a meta-MI that
// carries the index.  The base-class AsmPrinter::emitFunctionBody switch
// dispatches CFI_INSTRUCTION to AsmPrinter::emitCFIInstruction which
// calls OutStreamer->emitCFI*(…).
static void buildCFI(MachineBasicBlock &MBB, MachineBasicBlock::iterator I, const DebugLoc &DL, const MCCFIInstruction &CFIInst, MachineInstr::MIFlag Flag) {
  MachineFunction &MF = *MBB.getParent();
  unsigned CFIIndex = MF.addFrameInst(CFIInst);
  BuildMI(MBB, I, DL, MF.getSubtarget().getInstrInfo()->get(TargetOpcode::CFI_INSTRUCTION)).addCFIIndex(CFIIndex).setMIFlag(Flag);
}

// A frame of one or two bytes below the callee-saved registers can be made
// by the push that saves them: `pshs u ; leas -2,s` is `pshs u,d`, two bytes
// shorter and two cycles quicker, the pushed value being as good as any for
// space about to be written. B or D is added to the push; it must land below
// every register already in it, which holds while the push saves only index
// registers (a push stores U, Y, X before DP, B, A, CC). Each register's
// note of where it was saved (.cfi_rel_offset, from S after the push) moves
// up by the bytes added. Not in an interrupt handler, whose entry frame is
// described separately.
static bool allocateInPush(MachineFunction &MF, MachineBasicBlock &MBB, MachineBasicBlock::iterator AfterPushes, int64_t StackSize) {
  if ((StackSize != 1 && StackSize != 2) || static_cast<const MC6809FrameLowering *>(MF.getSubtarget().getFrameLowering())->isISR(MF))
    return false;
  MachineInstr *Push = nullptr;
  for (auto It = MBB.begin(); It != AfterPushes; ++It)
    if (It->getOpcode() == MC6809::PSHSs && It->getFlag(MachineInstr::FrameSetup))
      Push = &*It;
  if (!Push)
    return false;
  for (const MachineOperand &MO : Push->explicit_operands())
    if (MO.isReg() && MO.getReg() != MC6809::SS && MO.getReg() != MC6809::IX && MO.getReg() != MC6809::IY && MO.getReg() != MC6809::SU)
      return false;
  // The notes that follow the push, up to the next push.
  SmallVector<MachineInstr *, 4> Notes;
  for (auto It = std::next(Push->getIterator()); It != AfterPushes && It->isCFIInstruction(); ++It)
    Notes.push_back(&*It);
  const auto &Insts = MF.getFrameInstructions();
  for (MachineInstr *N : Notes)
    if (Insts[N->getOperand(0).getCFIIndex()].getOperation() != MCCFIInstruction::OpRelOffset)
      return false;
  Push->addOperand(MF, MachineOperand::CreateReg(StackSize == 1 ? MC6809::AB : MC6809::AD, /*isDef=*/false, /*isImp=*/false, /*isKill=*/false, /*isDead=*/false,
                                                 /*isUndef=*/true));
  for (MachineInstr *N : Notes) {
    const MCCFIInstruction &Old = Insts[N->getOperand(0).getCFIIndex()];
    buildCFI(MBB, N->getIterator(), N->getDebugLoc(), MCCFIInstruction::createRelOffset(nullptr, Old.getRegister(), Old.getOffset() + StackSize), MachineInstr::FrameSetup);
    N->eraseFromParent();
  }
  return true;
}

void MC6809FrameLowering::emitPrologue(MachineFunction &MF, MachineBasicBlock &MBB) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const TargetRegisterInfo &TRI = *MF.getRegInfo().getTargetRegisterInfo();
  const MCRegisterInfo *MRI = MF.getContext().getRegisterInfo();
  MachineIRBuilder Builder(MBB, MBB.begin());

  int64_t StackSize = MFI.getStackSize();

  // Bug #164 Tier 2: initial CFI.  At function entry (just after the caller's
  // JSR/BSR has pushed the 2-byte return address) the canonical frame address
  // (CFA) is S + 2.  The return PC lives at CFA - 2.
  // We emit these before any SP-adjusting instructions so the unwinder's PC
  // table row for address 0 (the function entry) is correct.
  // An interrupt handler is entered with the machine state stacked instead
  // (entryFrame): the CFA is S before the interrupt, and each register of
  // the code it interrupted lies in the slot the processor put it in.  D is
  // described too, at A's slot, as the A:B pair it is.
  unsigned SPDwarf = MRI->getDwarfRegNum(MC6809::SS, /*isEH=*/true);
  const int64_t Entry = entryCFAOffset(MF);
  auto EntryMBBI = MBB.begin();
  buildCFI(MBB, EntryMBBI, {}, MCCFIInstruction::cfiDefCfa(nullptr, SPDwarf, Entry));
  int64_t SlotOffset = -Entry;
  for (const auto &[Reg, Bytes] : entryFrame(MF, *this)) {
    buildCFI(MBB, EntryMBBI, {}, MCCFIInstruction::createOffset(nullptr, MRI->getDwarfRegNum(Reg, /*isEH=*/true), SlotOffset));
    if (Reg == MC6809::AA)
      buildCFI(MBB, EntryMBBI, {}, MCCFIInstruction::createOffset(nullptr, MRI->getDwarfRegNum(MC6809::AD, /*isEH=*/true), SlotOffset));
    SlotOffset += Bytes;
  }

  if (!hasFP(MF)) {
    // No frame pointer: S addresses everything, and the outgoing-call area is
    // reserved at the bottom of the frame (hasReservedCallFrame), where call
    // lowering stores arguments at `n,s`.  So the callee-saved pushes go
    // first and the frame is allocated below them: [call area][locals]
    // [saved registers][return address], with the locals at plain
    // StackSize-relative offsets from S (eliminateFrameIndex).
    auto AfterPushes = llvm::find_if_not(MBB, [](const MachineInstr &MI) { return MI.getFlag(MachineInstr::FrameSetup); });
    Builder.setInsertPt(MBB, AfterPushes);
    // How far each push and the allocation move S, and so the CFA, is
    // MC6809StackCFI's to say, once nothing will move them again.
    if (StackSize && !allocateInPush(MF, MBB, AfterPushes, StackSize))
      offsetSP(Builder, -StackSize, MachineInstr::FrameSetup);
    return;
  }

  // With a frame pointer the saved registers are pushed first and the frame
  // pointer is set to S there, so that it points at them, the caller's
  // frame pointer among them, with the return address next. The frame is
  // allocated after that, at lower addresses: [call area][locals] from S,
  // the locals at negative offsets from the frame pointer, and [saved
  // registers][return address][arguments] at and beyond it. The
  // outgoing-call area is reserved here too (hasReservedCallFrame) unless
  // the function moves S itself.

  // Skip the callee-saved push instructions.
  auto MBBI = std::find_if_not(Builder.getInsertPt(), MBB.end(), [](const MachineInstr &MI) { return MI.getFlag(MachineInstr::FrameSetup); });

  // Set the frame pointer to the stack pointer.
  // Use TFRp directly instead of COPY to prevent Machine Copy Propagation
  // from eliminating it (PSHSs modifies SS, so SU != SS after the push).
  Builder.setInsertPt(MBB, MBBI);
  Builder.setDebugLoc({});
  Register FPReg = TRI.getFrameRegister(MF);
  Builder.buildInstr(MC6809::TFRp).addDef(FPReg).addUse(MC6809::SS);

  // From the TFR on, the CFA is reckoned from the frame pointer:
  // MC6809StackCFI says so where it finds the TFR.

  if (StackSize)
    offsetSP(Builder, -StackSize, MachineInstr::FrameSetup);

  // Add frame pointer to liveins of all blocks so the machine verifier
  // doesn't flag it as used-without-definition (bug #16).
  for (MachineBasicBlock &Block : MF)
    if (!Block.isLiveIn(FPReg))
      Block.addLiveIn(FPReg);
}

// A return pulls the address it goes back to off S, as a pull does. When the
// epilogue ends by pulling the callee-saved registers, add PC to that pull and
// drop the return: `puls y,u ; rts` becomes `puls y,u,pc`, a byte and three
// cycles shorter. An interrupt handler returns with RTI and keeps both.
//
// The epilogue's closing note that the CFA is back at S+2 would then come
// before the pull, while the registers are still on the stack, so it goes.
static void foldReturnIntoPull(MachineBasicBlock &MBB) {
  auto Ret = MBB.getFirstTerminator();
  if (Ret == MBB.end() || (Ret->getOpcode() != MC6809::RTSr && Ret->getOpcode() != MC6809::ReturnImplicit))
    return;
  MachineBasicBlock::iterator Pull = Ret;
  SmallVector<MachineInstr *, 1> Notes;
  do {
    if (Pull == MBB.begin())
      return;
    --Pull;
    if (Pull->isCFIInstruction())
      Notes.push_back(&*Pull);
  } while (Pull->isCFIInstruction());
  if (Pull->getOpcode() != MC6809::PULSs || !Pull->getFlag(MachineInstr::FrameDestroy))
    return;
  for (const MachineOperand &MO : Pull->explicit_operands())
    if (!MO.isReg() || !MO.isDef() || MO.getReg() == MC6809::PC)
      return;

  MachineFunction &MF = *MBB.getParent();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  auto MIB = BuildMI(MBB, Ret, Ret->getDebugLoc(), MF.getSubtarget().getInstrInfo()->get(MC6809::PULSpc));
  SmallVector<Register, 4> Pulled;
  for (const MachineOperand &MO : Pull->explicit_operands()) {
    MIB.add(MO);
    Pulled.push_back(MO.getReg());
  }
  MIB.addDef(MC6809::PC);
  // What the return read (the returned value, the restored registers) it
  // still reads, except what this pull itself puts back.
  for (const MachineOperand &MO : Ret->implicit_operands())
    if (MO.isReg() && MO.isUse() && none_of(Pulled, [&](Register R) { return TRI.regsOverlap(R, MO.getReg()); }))
      MIB.add(MO);
  MIB->setFlag(MachineInstr::FrameDestroy);
  for (MachineInstr *Note : Notes)
    Note->eraseFromParent();
  Pull->eraseFromParent();
  Ret->eraseFromParent();
}

void MC6809FrameLowering::emitEpilogue(MachineFunction &MF, MachineBasicBlock &MBB) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const TargetRegisterInfo &TRI = *MF.getRegInfo().getTargetRegisterInfo();
  MachineIRBuilder Builder(MBB, MBB.getFirstTerminator());

  // Restore the stack pointer from the frame pointer.
  if (hasFP(MF)) {
    // Skip the callee-saved push instructions.
    auto MBBI = find_if_not(mbbReverse(MBB.begin(), Builder.getInsertPt()), [](const MachineInstr &MI) { return MI.getFlag(MachineInstr::FrameDestroy); });
    Builder.setInsertPt(MBB, MachineBasicBlock::iterator(MBBI));

    // Set the stack pointer to the frame pointer: the frame lies at lower
    // addresses and goes with that. A function with no frame, in which S
    // moves by nothing that it does not move back (the outgoing-call area
    // would be part of the frame), has S there already. MC6809StackCFI
    // reckons the CFA from S again at the pull in that case.
    if (MFI.getStackSize() || !hasReservedCallFrame(MF))
      Builder.buildInstr(MC6809::TFRp).addDef(MC6809::SS).addUse(TRI.getFrameRegister(MF));
    foldReturnIntoPull(MBB);
    return;
  }

  int64_t StackSize = MFI.getStackSize();

  // The frame sits below the callee-saved registers (see emitPrologue):
  // release it before they are pulled.
  auto MBBI = find_if_not(mbbReverse(MBB.begin(), Builder.getInsertPt()), [](const MachineInstr &MI) { return MI.getFlag(MachineInstr::FrameDestroy); });
  Builder.setInsertPt(MBB, MachineBasicBlock::iterator(MBBI));

  // If soft stack is used, increase the soft stack pointer SP.
  if (StackSize)
    offsetSP(Builder, StackSize, MachineInstr::FrameDestroy);
  // The CFA through the epilogue -- back to S at `tfr u,s`, and down with
  // each pull -- is MC6809StackCFI's to say.

  foldReturnIntoPull(MBB);
}

bool MC6809FrameLowering::isFrameBase(const MachineFunction &MF, Register Reg) const {
  if (Reg == MC6809::SS)
    return true;
  if (Reg == MC6809::SU && MF.getTarget().getTargetTriple().isOSOS9())
    return true;
  return hasFP(MF) && Reg == MF.getSubtarget().getRegisterInfo()->getFrameRegister(MF);
}

bool MC6809FrameLowering::hasFP(const MachineFunction &MF) const {
  // Every frame is addressed from S unless something needs a fixed base: a
  // variable-sized object moves S by an amount known only at run time, and a
  // taken frame address must stay valid while S moves. S is otherwise stable
  // between the prologue and the epilogue: the outgoing-argument area is
  // reserved in the frame (hasReservedCallFrame), a call's return address is
  // gone again when the callee returns, and the code that pushes a register
  // in the middle of a function adjusts its own stack offsets for the push.
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  bool Needed = MFI.isFrameAddressTaken() || MFI.hasVarSizedObjects();
  // Also when asked for one (-fno-omit-frame-pointer). It is U, except on
  // OS-9, where U is the process's data-area base and the frame pointer is
  // Y: a function that has one there is left with X as its only index
  // register.
  return Needed || MF.disableFramePointerElim();
}

// The register a frame object is addressed from, and how far from it the
// object lies. Frame-index elimination and the debug information both ask
// here.
//
// A fixed object is where the caller, the call or the interrupt put it, and
// its offset is reckoned from the first byte beyond a call's return address,
// two above S at entry: the incoming arguments from 0 up, and the return
// address itself at -2 (getReturnAddressIndex). Beyond them, by the time
// the body runs, are the callee-saved registers, which are pushed on the
// hardware stack and are no part of the frame PEI lays out. Every other
// object is a local, laid out below S at entry.
//
// The frame pointer is set to S after the callee-saved pushes and before the
// frame is allocated (emitPrologue): the locals lie next to it at negative
// offsets, the ones they were given from S at entry. Without one everything
// is addressed from S, the frame allocated after the pushes, and the locals
// are StackSize-relative.
StackOffset MC6809FrameLowering::getFrameIndexReference(const MachineFunction &MF, int FI, Register &FrameReg) const {
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  FrameReg = MF.getSubtarget().getRegisterInfo()->getFrameRegister(MF);
  int64_t Offset = MFI.getObjectOffset(FI);
  if (MFI.isFixedObjectIndex(FI))
    Offset += 2 + getHardStackCalleeSavedSize(MF);
  if (!hasFP(MF))
    Offset += MFI.getStackSize();
  return StackOffset::getFixed(Offset);
}

// The outgoing-argument area is part of the frame, at S, unless the function
// moves S by an amount known only at run time; a frame pointer is no reason
// to push and pop it around every call.
bool MC6809FrameLowering::hasReservedCallFrame(const MachineFunction &MF) const { return !MF.getFrameInfo().hasVarSizedObjects(); }

bool MC6809FrameLowering::hasOneIndexRegister(const MachineFunction &MF) const { return MF.getTarget().getTargetTriple().isOSOS9() && hasFP(MF); }

uint64_t MC6809FrameLowering::staticSize(const MachineFrameInfo &MFI) const {
  uint64_t Size = 0;
  for (int Idx : seq(0, MFI.getObjectIndexEnd()))
    if (MFI.getStackID(Idx) == TargetStackID::Mc6809Static)
      Size += MFI.getObjectSize(Idx);
  return Size;
}

bool MC6809FrameLowering::usesStaticStack(const MachineFunction &MF) const {
  // Only for functions the inter-procedural MC6809NonReentrant analysis proved
  // single-activation, when the feature is enabled and we are optimising. A
  // genuinely re-entered function (recursive, interrupt-reachable, or escaping
  // through an external-call cycle) is never marked "nonreentrant", so its
  // frame stays dynamic.
  //
  // Beyond that, take the static frame only where it buys the function its
  // frame pointer back: a function that makes no calls, takes no frame
  // address and has no variable-sized objects. Such a leaf drops
  // `pshs u; tfr s,u` and gets U as a third index register, which is where the
  // whole win lives (hot string/loop leaves). A function that keeps its frame
  // pointer anyway gains nothing from a static frame and pays for it: an
  // extended frame access is a byte longer and a cycle slower than a
  // short-offset `n,u` one, and every static frame widens the whole-program
  // static_stack, making the page-0 placement that would hide that cost less
  // likely. Measured across the picolibc bench, restricting to leaves is
  // better on every tier and every metric than static-stacking every
  // non-reentrant function.
  //
  // The inputs here (hasCalls, isFrameAddressTaken, hasVarSizedObjects) are
  // all set during instruction selection, so this is stable from
  // determineCalleeSaves onwards, which hasFP relies on.
  // On OS-9 every writable byte of a process lives in its data area and is
  // reached from U; a static frame would sit in the module body's .bss image,
  // which is neither writable nor at a link-time address. The dynamic
  // U-relative frame is what OS-9 wants, and costs the same as a data-area
  // frame would.
  if (MF.getTarget().getTargetTriple().isOSOS9())
    return false;
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  if (!MF.getSubtarget<MC6809Subtarget>().staticStack() || MF.getFunction().hasOptNone() || !MF.getFunction().hasFnAttribute("nonreentrant") || MFI.hasCalls() || MFI.isFrameAddressTaken() || MFI.hasVarSizedObjects())
    return false;
  // A call made as a jump does not count as a call above, but a function that
  // ends in one is no leaf: it stays with the dynamic frame it has always had.
  return none_of(MF, [](const MachineBasicBlock &MBB) { return !MBB.empty() && MBB.back().isCall() && MBB.back().isReturn(); });
}

bool MC6809FrameLowering::isSupportedStackID(TargetStackID::Value ID) const {
  switch (ID) {
  case TargetStackID::Default:
  case TargetStackID::NoAlloc:
  case TargetStackID::Mc6809Static:
    return true;
  default:
    return false;
  }
}

bool MC6809FrameLowering::hasFPImpl(const MachineFunction &MF) const { return hasFP(MF); }

void MC6809FrameLowering::offsetSP(MachineIRBuilder &Builder, int64_t Offset, MachineInstr::MIFlag Flag) const {
  assert(Offset);
  if (Offset < SHRT_MIN)
    report_fatal_error("Stack pointer decrement too large: " + Twine(-Offset));
  if (Offset > SHRT_MAX)
    report_fatal_error("Stack pointer increment too large: " + Twine(Offset));

  Builder.buildInstr(MC6809::LEAPtrAdd_Imm).addDef(MC6809::SS).addUse(MC6809::SS).addImm(Offset).setMIFlag(Flag);
}

bool MC6809FrameLowering::isFIRQ(const MachineFunction &MF) const { return isISR(MF) && MF.getFunction().getFnAttribute("interrupt").getValueAsString() == "firq"; }

bool MC6809FrameLowering::isISR(const MachineFunction &MF) const {
  const Function &F = MF.getFunction();
  if (F.hasFnAttribute("no-isr"))
    return false;
  return F.hasFnAttribute("interrupt") || F.hasFnAttribute("interrupt-norecurse");
}
