//===-- MC6809RegisterInfo.cpp - MC6809 Register Information --------------===//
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

#include "MC6809RegisterInfo.h"
#include "MC6809FrameLowering.h"
#include "MC6809InstrInfo.h"
#include "MC6809MachineFunctionInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809InstPrinter.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/ADT/SmallSet.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/BinaryFormat/Dwarf.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineOperand.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetFrameLowering.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/CodeGen/VirtRegMap.h"
#include "llvm/IR/CallingConv.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/ErrorHandling.h"
#include <algorithm>

#define DEBUG_TYPE "mc6809-reginfo"

#define GET_REGINFO_TARGET_DESC
#include "MC6809GenRegisterInfo.inc"

using namespace llvm;

/// Map from RS byte sub-reg to its parent RS register, or 0 if not a sub-reg.
static unsigned getImag16ParentForSymbol(unsigned Reg) {
  switch (Reg) {
  case MC6809::RS0HI:
  case MC6809::RS0LO:
    return MC6809::RS0;
  case MC6809::RS1HI:
  case MC6809::RS1LO:
    return MC6809::RS1;
  case MC6809::RS2HI:
  case MC6809::RS2LO:
    return MC6809::RS2;
  case MC6809::RS3HI:
  case MC6809::RS3LO:
    return MC6809::RS3;
  default:
    return 0;
  }
}

static void initImag8SymbolNames(const MC6809RegisterInfo &TRI, std::unique_ptr<std::string[]> &Names) {
  Names.reset(new std::string[TRI.getNumRegs()]);
  for (unsigned Reg : seq(0u, TRI.getNumRegs())) {
    // Generate `__<lowercase_name>` for every imaginary register
    // (RC0..RC7 in Imag8, RS0..RS3 in Imag16) and for the RS byte
    // sub-registers (RS0HI..RS3LO). The linker script assigns each
    // symbol a direct-page address. For the byte sub-regs, the
    // linker defines: __rs0hi = __rs0 (high byte at base address,
    // big-endian) and __rs0lo = __rs0 + 1.
    if (!MC6809::Imag16RegClass.contains(Reg) && !MC6809::Imag8RegClass.contains(Reg) && !getImag16ParentForSymbol(Reg))
      continue;
    std::string &Str = Names[Reg];
    Str = "__";
    Str += TRI.getName(Reg);
    llvm::transform(Str, Str.begin(), ::tolower);
  }
}

MC6809RegisterInfo::MC6809RegisterInfo()
    : MC6809GenRegisterInfo(/*RA=*/MC6809::PC, /*DwarfFlavor=*/0, /*EHFlavor=*/0,
                            /*PC=*/MC6809::PC, /*HwMode=*/0) {
  initImag8SymbolNames(*this, Imag8SymbolNames);
}

MC6809RegisterInfo::MC6809RegisterInfo(const Triple &TT)
    : MC6809GenRegisterInfo(/*RA=*/MC6809::PC, /*DwarfFlavor=*/0, /*EHFlavor=*/0,
                            /*PC=*/MC6809::PC, /*HwMode=*/0) {
  initImag8SymbolNames(*this, Imag8SymbolNames);
}

StringRef MC6809RegisterInfo::getDwarfMemoryRegister(MCRegister Reg, SmallVectorImpl<uint64_t> &Ops, unsigned &SizeInBytes) const {
  // A byte of a word register is found from the word's symbol: the high byte
  // is at its address, the low byte one after.
  unsigned ByteOffset = 0;
  if (unsigned Parent = getImag16ParentForSymbol(Reg)) {
    ByteOffset = getSubRegIndex(Parent, Reg) == MC6809::sub_lo_byte ? 1 : 0;
    SizeInBytes = 1;
    Reg = Parent;
  } else if (MC6809::Imag16RegClass.contains(Reg)) {
    SizeInBytes = 2;
  } else if (MC6809::Imag8RegClass.contains(Reg)) {
    SizeInBytes = 1;
  } else {
    return {};
  }

  // The code reaches the register with direct addressing, whose operand is
  // the symbol's low byte; DP supplies the high byte. Computing the address
  // the same way holds wherever the direct page is, including under OS-9,
  // where the symbol is only the offset and DP is set per process.
  Ops.assign({dwarf::DW_OP_constu, 0xff, dwarf::DW_OP_and, uint64_t(dwarf::DW_OP_breg0 + getDwarfRegNum(MC6809::DP, false)), 0, dwarf::DW_OP_constu, 8, dwarf::DW_OP_shl, dwarf::DW_OP_plus});
  if (ByteOffset) {
    Ops.push_back(dwarf::DW_OP_plus_uconst);
    Ops.push_back(ByteOffset);
  }
  return Imag8SymbolNames[Reg];
}

BitVector MC6809RegisterInfo::getReservedRegs(const MachineFunction &MF) const {
  BitVector Reserved(getNumRegs());

  // Mark special registers as reserved.
  Reserved.set(MC6809::PC);
  Reserved.set(MC6809::SS);
  Reserved.set(MC6809::DP);
  Reserved.set(MC6809::A0);
  Reserved.set(MC6809::AV);
  Reserved.set(MC6809::MD);

  // U is reserved where it has a fixed job: as the frame pointer, or on OS-9
  // as the base of the process's data area, where the frame pointer is Y
  // instead. Anywhere else each is an index register like X. hasFP depends
  // only on what is known before register allocation (variable-sized
  // objects, a taken frame address, the frame-pointer attribute), so the
  // answer cannot change under the allocator.
  const MC6809FrameLowering *TFI = getFrameLowering(MF);
  if (MF.getTarget().getTargetTriple().isOSOS9())
    Reserved.set(MC6809::SU);
  if (TFI->hasFP(MF))
    Reserved.set(getFrameRegister(MF));

  // The RS 16-bit imaginaries are genuine allocation targets (the MOS
  // model): with the SPILL_D escape registers retired, they are what makes
  // ADc/ACC16 more than a single register on plain 6809 -- a reg-reg i16
  // compare needs BOTH operands placed somewhere at one instruction. Every
  // expansion already handles an RS operand (direct-page opcode forms,
  // materializeReg staging, the Imag16 spill-slot path).
  // They are deliberately NOT in the call-preserved mask: the direct-page
  // addresses are per-CPU, not per-frame, so values in them do not survive
  // calls (recursion included) and the allocator must keep their live
  // ranges call-free.

  // HD6309-only registers: reserve on standard 6809.
  const MC6809Subtarget &STI = MF.getSubtarget<MC6809Subtarget>();
  if (!STI.has6309()) {
    Reserved.set(MC6809::AE);
    Reserved.set(MC6809::AF);
    Reserved.set(MC6809::AW);
    Reserved.set(MC6809::AQ);
    Reserved.set(MC6809::MD);
  }

  // The RC byte imaginaries (direct-page memory bytes, same MOS model as
  // RS). On HD6309 they are genuine allocation targets: every real 8-bit
  // accumulator (AA/AB/AE/AF) aliases $aq, so an instruction defining a
  // byte alongside a live i32 — an i32 carry-out materialised to a byte is
  // the canonical case (lround) — has NO aliasing-free home without them;
  // with the SPILL_Q escape registers retired that is otherwise a
  // guaranteed allocation failure. CostPerUse biases regalloc back to the
  // real accumulators whenever one is free. On plain 6809 nothing aliases
  // the byte pool that way, so the S1-validated {AA, AB} + fold behaviour
  // is kept: RCs stay reserved as materialisation scratch there.
  if (!STI.has6309())
    for (MCPhysReg Reg : MC6809::Imag8RegClass)
      Reserved.set(Reg);

  return Reserved;
}

// The assembler's spelling, from the same table the printer uses.  See the
// header for why the inherited version is wrong for this target.
StringRef MC6809RegisterInfo::getRegAsmName(MCRegister Reg) const {
  if (const char *Name = MC6809InstPrinter::getRegisterName(Reg))
    return StringRef(Name);
  return StringRef(getName(Reg));
}

const MCPhysReg *MC6809RegisterInfo::getCalleeSavedRegs(const MachineFunction *MF) const {
  const auto &TFI = *static_cast<const MC6809FrameLowering *>(MF->getSubtarget().getFrameLowering());
  if (TFI.isFIRQ(*MF))
    return MF->getSubtarget<MC6809Subtarget>().has6309() ? MC6809_FIRQ_HD6309_CSR_SaveList : MC6809_FIRQ_CSR_SaveList;
  return TFI.isISR(*MF) ? MC6809_Interrupt_CSR_SaveList : MC6809_CSR_SaveList;
}

const uint32_t *MC6809RegisterInfo::getCallPreservedMask(const MachineFunction &MF, CallingConv::ID CallingConv) const {
  // The TableGen-generated mask from CalleeSavedRegs, unmodified. The
  // stack-backed spill pseudo-registers (SPILL_A/B/D/X/Q) that used to be
  // marked call-preserved here are gone — every class spills through stock
  // frame-index slots, which calls cannot clobber.
  //
  // The RS/RC imaginaries are deliberately NOT in this mask: unlike the
  // retired SPILL_* slots (U-relative, one per frame) they live at FIXED
  // direct-page addresses shared by every function, so a callee that
  // allocates the same imaginary clobbers the caller's value. Their live
  // ranges must stay call-free.
  return MC6809_CSR_RegMask;
}

const TargetRegisterClass *MC6809RegisterInfo::getSubClassWithSubReg(const TargetRegisterClass *RC, unsigned Idx) const {
  // Override tablegen's sub-class-with-subreg for ACC16 and ADc.
  // When RS imaginary byte sub-regs are in 8-bit allocatable classes
  // (AAc/ABc), tablegen's lattice algorithm tightens the sub_lo_byte
  // extraction from acc8 (26+ regs) to acc8_ab (2 regs), causing
  // cascading regalloc degradation. Fix: for ACC16/ADc, return the
  // class itself for byte-related sub-reg indices, preserving the
  // wide allocation pool.
  // Bug #311: sub_lsb retired.
  if (RC == &MC6809::ACC16RegClass || RC == &MC6809::ADcRegClass) {
    if (Idx == MC6809::sub_lo_byte || Idx == MC6809::sub_hi_byte)
      return RC;
  }
  return MC6809GenRegisterInfo::getSubClassWithSubReg(RC, Idx);
}

const TargetRegisterClass *MC6809RegisterInfo::getCrossCopyRegClass(const TargetRegisterClass *RC) const {
  if (RC == &MC6809::INDEX16RegClass)
    return &MC6809::ACC16RegClass;
  if (RC == &MC6809::CCFlagRegClass)
    return &MC6809::ACC8RegClass;
  return RC;
}

bool MC6809RegisterInfo::eliminateFrameIndex(MachineBasicBlock::iterator II, int SPAdj, unsigned FIOperandNum, RegScavenger *RS) const {
  assert(SPAdj == 0 && "Unexpected non-zero SPAdj");

  MachineInstr &MI = *II;
  MachineBasicBlock &MBB = *MI.getParent();
  MachineFunction &MF = *MBB.getParent();
  const MC6809FrameLowering *TFI = getFrameLowering(MF);
  DebugLoc DL = MI.getDebugLoc();
  int FrameIndex = MI.getOperand(FIOperandNum).getIndex();
  Register BasePtr = getFrameRegister(MF);
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const MC6809InstrInfo &TII = *static_cast<const MC6809InstrInfo *>(MF.getSubtarget().getInstrInfo());

  // Bug #387 (S2): a spill slot that escaped processFunctionBeforeFrameFinalized's
  // static marking — created later in PEI (a register-scavenging emergency slot,
  // or any spill/save slot the frame-finalisation scan didn't see) — still
  // belongs in the static frame. Once the dynamic frame has shrunk (the marked
  // spills moved to the static region), a remaining-dynamic slot's U/S-relative
  // offset is bogus. Mark it here, at its first access, so it flows into the
  // Mc6809Static path below; NextStaticStackOffset was seeded by
  // processFunctionBeforeFrameFinalized, which ran earlier in this same PEI pass.
  // Only when the accessing pseudo actually has a _Sym (extended) sibling,
  // AND the frame-finalisation scan didn't find a non-lowerable accessor of
  // the same slot (mixed-accessor slots must stay dynamic as a whole — see
  // MC6809FunctionInfo::StaticNotLowerable).
  if (TFI->usesStaticStack(MF) && MFI.isSpillSlotObjectIndex(FrameIndex) && MFI.getStackID(FrameIndex) == TargetStackID::Default && TII.getStaticSymOpcode(MI.getOpcode()) && !MF.getInfo<MC6809FunctionInfo>()->StaticNotLowerable.count(FrameIndex))
    TFI->markSpillSlotStatic(MF, FrameIndex);

  // Bug #387 (S3/S4): a spill slot moved to the static stack is addressed
  // absolutely, not via U/S. Rewrite the Load/Store_*_Mem pseudo to its _Sym
  // sibling carrying a TI_STATIC_STACK target index (the per-function byte
  // offset assigned in processFunctionBeforeFrameFinalized). The post-RA
  // expander (expandLoadSym/expandStoreSym) emits the extended-mode access,
  // and MC6809StaticStackAlloc turns the target index into the real global.
  if (MFI.getStackID(FrameIndex) == TargetStackID::Mc6809Static) {
    int64_t StaticOff = MFI.getObjectOffset(FrameIndex) + MI.getOperand(FIOperandNum).getOffset() + MI.getOperand(FIOperandNum + 1).getImm();
    unsigned SymOpc = TII.getStaticSymOpcode(MI.getOpcode());
    assert(SymOpc && "static-stack frame index in a non-spill pseudo");
    // Copy every operand before the frame index — the value/dst register for
    // load/store/LEA, plus the tied source for the add/sub forms (whose
    // $dst=$src constraint MachineInstr::addOperand re-establishes from the
    // _Sym opcode's descriptor). The frame index and its companion immediate
    // (at FIOperandNum, FIOperandNum+1) collapse into the target index.
    // Explicit operands after the pair (a fused compare-branch's label)
    // follow it.
    auto MIB = BuildMI(MBB, MI, DL, TII.get(SymOpc));
    for (unsigned I = 0; I < FIOperandNum; ++I)
      MIB.add(MI.getOperand(I));
    MIB.addTargetIndex(MC6809::TI_STATIC_STACK, StaticOff);
    for (unsigned I = FIOperandNum + 2, E = MI.getNumExplicitOperands(); I < E; ++I)
      MIB.add(MI.getOperand(I));
    // The _Sym descriptor re-adds the CC implicit defs/uses (NZ/V/C), but not
    // the dynamic PHANTOM_CARRY scheduling operands the selector attaches to
    // link a byte carry chain — they belong to no instruction descriptor.
    // Carry them over so the rewritten producer keeps defining (and each
    // consumer keeps using) its phantom_carry register; dropping them orphans
    // the chain and the machine verifier flags an undefined phantom_carry use.
    // Likewise the tag that asks the producer's expansion to copy its flag
    // into a byte (MC6809InstrInfo::isFlagCaptureTag): dropping it left a
    // static-stack leaf's overflow add without the copy of V it was
    // selected to make.
    for (unsigned I = MI.getNumExplicitOperands(), E = MI.getNumOperands(); I < E; ++I) {
      const MachineOperand &MO = MI.getOperand(I);
      if (MO.isReg() && MO.getReg().isPhysical() && (MC6809::PHANTOM_CARRYRegClass.contains(MO.getReg()) || MC6809InstrInfo::isFlagCaptureTag(MI, MO)))
        MIB.add(MO);
    }
    MIB.cloneMemRefs(MI);
    MI.eraseFromParent();
    return true;
  }
  // Where the object lies from the register the frame is addressed by is
  // the frame lowering's to say (getFrameIndexReference), so that the debug
  // information says the same. To that go the frame-index operand's own
  // byte offset -- foldMemoryOperandImpl uses `.addFrameIndex(FI, ByteOffset)`
  // for an access to part of a slot, +1 for the low half of a 16-bit spill
  // -- and the instruction's.
  assert((MFI.isFixedObjectIndex(FrameIndex) ? MFI.getObjectOffset(FrameIndex) >= 0 || FrameIndex == MF.getInfo<MC6809FunctionInfo>()->ReturnAddressIndex : MFI.getObjectOffset(FrameIndex) < 0) &&
         "an argument below the return address, or a local above S at entry");
  Register FrameReg;
  int64_t Offset = TFI->getFrameIndexReference(MF, FrameIndex, FrameReg).getFixed();
  assert(FrameReg == BasePtr && "the frame is addressed by one register");
  Offset += MI.getOperand(FIOperandNum).getOffset() + MI.getOperand(FIOperandNum + 1).getImm();

  MI.getOperand(FIOperandNum).ChangeToRegister(BasePtr, false);
  MI.getOperand(FIOperandNum + 1).ChangeToImmediate(Offset);

  // Ensure the base register is in the block's liveins so the machine
  // verifier doesn't flag it as undefined (bug #16).
  if (!MBB.isLiveIn(BasePtr))
    MBB.addLiveIn(BasePtr);

  return false;
}

// Refuse coalesces that would narrow a multi-register byte class down to the
// single-register AAc/ABc endpoint classes. The selector deliberately COPYs
// into those classes only at MERGE_LOHI/byte-pair endpoints; folding the copy
// away re-narrows the whole tied carry chain feeding it to one physical
// register, and two overlapping chains then present unspillable
// singleton-class ranges that greedy cannot allocate (strtoll's i64
// accumulation). Keeping the endpoint copy costs one TFR at worst.
bool MC6809RegisterInfo::shouldCoalesce(MachineInstr *MI, const TargetRegisterClass *SrcRC, unsigned SubReg, const TargetRegisterClass *DstRC, unsigned DstSubReg, const TargetRegisterClass *NewRC, LiveIntervals &LIS) const {
  auto IsByteSingleton = [](const TargetRegisterClass *RC) { return RC == &MC6809::AAcRegClass || RC == &MC6809::ABcRegClass; };
  if (IsByteSingleton(NewRC) && !IsByteSingleton(SrcRC) && !IsByteSingleton(DstRC))
    return false;
  return true;
}

Register MC6809RegisterInfo::getFrameRegister(const MachineFunction &MF) const {
  // U where there is a frame pointer, except on OS-9, where U is the
  // process's data-area base and the frame pointer is Y.
  const TargetFrameLowering *TFI = getFrameLowering(MF);
  if (!TFI->hasFP(MF))
    return MC6809::SS;
  return MF.getTarget().getTargetTriple().isOSOS9() ? MC6809::IY : MC6809::SU;
}

// A 16-bit value that is only ever the second operand of a compare (a
// loop's bound) is read from the direct page in place (`cmpd <__rs1`), at
// little more than a register costs. It is hinted to the direct-page
// registers, so that it does not take a real one -- W, evicting a byte
// compared in F, which was then reloaded on every pass -- while one of
// those is free. Only a value set before the loop that compares it
// (MC6809AccumulatorHints marks it): one loaded afresh each pass beside its
// compare would be staged into the direct page through D, saved round it.
static cl::opt<bool> CompareBoundsToDP("mc6809-compare-bounds-to-dp", cl::init(true), cl::Hidden, cl::desc("Hint the direct-page registers for a 16-bit loop bound only ever compared in place"));

bool MC6809RI::onlyComparedInPlace(Register Reg, const MachineRegisterInfo &MRI) {
  bool Any = false;
  for (const MachineOperand &MO : MRI.use_nodbg_operands(Reg)) {
    const MachineInstr &MI = *MO.getParent();
    unsigned Idx = MI.getOperandNo(&MO);
    if (MI.isRegTiedToDefOperand(Idx))
      continue; // the value's own two-address computation
    switch (MI.getOpcode()) {
    case MC6809::CompareBranch_i16_Reg:
      if (Idx != 2)
        return false;
      break;
    case MC6809::Compare_i16_Reg:
      if (Idx != 3)
        return false;
      break;
    default:
      return false;
    }
    Any = true;
  }
  return Any;
}

// A counter stepped by LEA and tested for zero by \p MI. LEAX and LEAY set Z
// from their result, so the late pass can drop the test after them; LEAU sets
// no flags, and U keeps `cmpu #0` (4 bytes, 5 cycles) every time round.
static bool testsCountdownForZero(const MachineInstr &MI, Register Reg, const MachineRegisterInfo &MRI) {
  if (MI.getOpcode() != MC6809::CompareBranch_ptr_Imm || MI.getOperand(1).getReg() != Reg || !MI.getOperand(2).isImm() || MI.getOperand(2).getImm() != 0)
    return false;
  int64_t CC = MI.getOperand(0).getImm();
  if (CC != MC6809CC::EQ && CC != MC6809CC::NE)
    return false;
  return any_of(MRI.def_instructions(Reg), [](const MachineInstr &D) { return D.getOpcode() == MC6809::LEAPtrAdd_Imm; });
}

// Such a counter is hinted to X and Y. In U it pays the compare on every
// pass, so U being free is no reason to leave Y to a value that is used less:
// a pointer held across the loop and not used in it, say.
bool MC6809RegisterInfo::isCostlyOutsideHints(Register VirtReg, MCRegister PhysReg, const MachineFunction &MF) const {
  if (PhysReg == MC6809::IX || PhysReg == MC6809::IY)
    return false;
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  return any_of(MRI.use_nodbg_instructions(VirtReg), [&](const MachineInstr &MI) { return testsCountdownForZero(MI, VirtReg, MRI); });
}

bool MC6809RegisterInfo::getRegAllocationHints(Register VirtReg, ArrayRef<MCPhysReg> Order, SmallSetVector<MCPhysReg, 16> &Hints, const MachineFunction &MF, const VirtRegMap *VRM, const LiveRegMatrix *Matrix) const {
  const MC6809Subtarget &STI = MF.getSubtarget<MC6809Subtarget>();
  const auto &TRI = *STI.getRegisterInfo();
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  DenseMap<Register, MC6809InstrCost> RegScores;
  auto CostMode = MC6809InstrCost::getModeFor(MF);

  DenseMap<Register, int> OriginalIndex;
  for (const auto &R : enumerate(Order))
    OriginalIndex[R.value()] = R.index();

  // A 16-bit value worked on in place on the 6809 (see
  // MC6809AccumulatorHints): D, worth the `ldd`/`std` each use would cost in
  // a direct-page register.
  if (MRI.getRegAllocationHint(VirtReg).first == MC6809RI::PreferD && OriginalIndex.count(MC6809::AD))
    RegScores[MC6809::AD] += MC6809InstrCost(4, 10);

  // A piece split off a bound is still one: read the mark on the original.
  Register Original = VRM ? VRM->getOriginal(VirtReg) : Register(VirtReg);
  if (CompareBoundsToDP && MF.getTarget().getOptLevel() != CodeGenOptLevel::None && MC6809::ACC16RegClass.hasSubClassEq(MRI.getRegClass(VirtReg)) &&
      (MRI.getRegAllocationHint(VirtReg).first == MC6809RI::CompareBound || MRI.getRegAllocationHint(Original).first == MC6809RI::CompareBound) && MC6809RI::onlyComparedInPlace(VirtReg, MRI))
    for (MCPhysReg R : Order)
      if (MC6809::Imag16RegClass.contains(R))
        RegScores[R] += MC6809InstrCost(1, 1);

  SmallSet<const MachineInstr *, 32> Visited;
  for (MachineInstr &MI : MRI.reg_nodbg_instructions(VirtReg)) {
    if (!Visited.insert(&MI).second)
      continue;
    switch (MI.getOpcode()) {
    default:
      continue;
    case MC6809::CompareBranch_ptr_Imm: {
      // A counter stepped by LEA and tested for zero wants a register whose
      // LEA sets Z. U is ahead of Y in the order, its loads and stores being
      // a byte shorter, which suits a pointer and not a counter.
      if (!testsCountdownForZero(MI, VirtReg, MRI))
        break;
      for (MCPhysReg R : {MC6809::IX, MC6809::IY})
        if (OriginalIndex.count(R))
          RegScores[R] += MC6809InstrCost(4, 5);
      break;
    }
    case MC6809::MERGE_LOHI_i16: {
      // MERGE_LOHI_i16 assembles D = HI:LO, i.e. the high byte in AA and the
      // low byte in AB. Bias each byte operand toward the half it will occupy
      // so the merge collapses to zero instructions rather than an EXG/TFR
      // lane swap (the byte-wise 16-bit subtract `0 - x` otherwise lands its
      // low result in AA and high in AB and pays an `exg a,b`). Operand 1 is
      // the low byte, operand 2 the high byte.
      Register Preferred;
      if (MI.getOperand(1).isReg() && MI.getOperand(1).getReg() == VirtReg)
        Preferred = MC6809::AB;
      else if (MI.getOperand(2).isReg() && MI.getOperand(2).getReg() == VirtReg)
        Preferred = MC6809::AA;
      else
        break;
      // Worth roughly the EXG the correct lane avoids -- when the byte can
      // live there at all (an imaginary-only byte cannot).
      if (OriginalIndex.count(Preferred))
        RegScores[Preferred] += MC6809InstrCost(2, 8);
      break;
    }
    case MC6809::COPY: {
      const MachineOperand &Self = MI.getOperand(0).getReg() == VirtReg ? MI.getOperand(0) : MI.getOperand(1);
      const MachineOperand &Other = MI.getOperand(0).getReg() == VirtReg ? MI.getOperand(1) : MI.getOperand(0);
      Register OtherReg = Other.getReg();
      if (OtherReg.isVirtual()) {
        if (!VRM->hasPhys(OtherReg))
          break;
        OtherReg = VRM->getPhys(OtherReg);
      }
      if (Other.getSubReg())
        OtherReg = TRI.getSubReg(OtherReg, Other.getSubReg());
      MC6809InstrCost WorstCost;
      for (Register R : Order) {
        Register SelfReg = R;
        if (Self.getSubReg())
          SelfReg = TRI.getSubReg(SelfReg, Self.getSubReg());
        MC6809InstrCost Cost = copyCost(SelfReg, OtherReg, STI);
        if (Cost.value(CostMode) > WorstCost.value(CostMode))
          WorstCost = Cost;
      }
      for (Register R : Order) {
        Register SelfReg = R;
        if (Self.getSubReg())
          SelfReg = TRI.getSubReg(SelfReg, Self.getSubReg());
        MC6809InstrCost Cost = copyCost(SelfReg, OtherReg, STI);
        if (Cost.value(CostMode) < WorstCost.value(CostMode))
          RegScores[R] += (WorstCost - Cost);
      }
      break;
    }
    }
  }

  SmallVector<std::pair<Register, MC6809InstrCost>> RegsAndScores(RegScores.begin(), RegScores.end());
  sort(RegsAndScores, [&](const std::pair<Register, MC6809InstrCost> &A, const std::pair<Register, MC6809InstrCost> &B) {
    auto AVal = A.second.value(CostMode);
    auto BVal = B.second.value(CostMode);
    if (AVal > BVal)
      return true;
    if (AVal < BVal)
      return false;
    return OriginalIndex[A.first] < OriginalIndex[B.first];
  });
  Hints.insert_range(make_first_range(RegsAndScores));
  return false;
}

// A 16-bit value worked on in place on the 6809 (see MC6809AccumulatorHints)
// is allocated ahead of others of its globalness. Greedy queues a value with a
// physical preference first, and a byte loop counter has one too (B, where it
// arrived); placed first, the counter keeps B, and greedy will not break its
// satisfied hint to save the word's cost per use.
unsigned MC6809RegisterInfo::getRegAllocationPriority(Register Reg, const MachineRegisterInfo &MRI) const {
  if (MRI.getRegAllocationHint(Reg).first == MC6809RI::PreferD)
    return 1;
  return TargetRegisterInfo::getRegAllocationPriority(Reg, MRI);
}

// Such a value costs a load and a store of a direct-page register at each use
// when it is out of D, and a push and pull of D around them when A or B is
// busy; a byte out of A and B is mostly worked on where it is. Spill weights
// count uses only, so a byte loop counter outweighs the value the loop works
// on, and would evict it from D for its own hint. Weigh such values double.

float MC6809RegisterInfo::getSpillWeightScaleFactor(Register Reg, const MachineRegisterInfo &MRI) const {
  if (MRI.getRegAllocationHint(Reg).first == MC6809RI::PreferD)
    return 2.0f;
  return TargetRegisterInfo::getSpillWeightScaleFactor(Reg, MRI);
}

// A value handed to a real register (an argument on its way to a call, a
// result on its way out) is little slower on the 6809 for being kept in the
// frame: it is loaded straight into that register, `ldx 4,s` for
// `leax ,u`, two cycles more where any other use pays for the whole load
// first. Such a copy is no reason to keep the value in a register across
// what lies before it. Counted like any other use, it lets a pointer that is
// only ever passed on outweigh, say, the address a loop calls through, which
// is then reached through the frame at every call.
//
// Not where nothing but size is asked for (-Oz): the value in the frame is
// often a byte more at each such use, and the store that puts it there
// besides. At -Os it is taken with the speed it buys. And not on the 6309,
// whose transfers in native mode are as quick as the 6809's LEA and its
// loads no quicker: measured there, when the 6809 still copied with a
// transfer, it was a loss.
float MC6809RegisterInfo::getSpillWeightScaleFactor(const MachineInstr &MI, Register Reg) const {
  if (!MI.isCopy())
    return 1.0f;
  const MachineFunction &MF = *MI.getMF();
  if (MF.getFunction().hasMinSize() || MF.getFunction().hasOptNone() || MF.getSubtarget<MC6809Subtarget>().has6309())
    return 1.0f;
  const MachineOperand &Dst = MI.getOperand(0), &Src = MI.getOperand(1);
  if (Src.getReg() != Reg || Src.getSubReg() || !Dst.getReg().isPhysical())
    return 1.0f;
  // A direct-page register is itself memory: the value goes to it by way of
  // a real one.
  if (MC6809::Imag8RegClass.contains(Dst.getReg()) || MC6809::Imag16RegClass.contains(Dst.getReg()))
    return 1.0f;
  return 0.0f;
}

// Coalescing merges Reg into NewReg: keep a D preference (see
// MC6809AccumulatorHints) on the merged value, unless it has a target hint of
// its own.
void MC6809RegisterInfo::updateRegAllocHint(Register Reg, Register NewReg, MachineFunction &MF) const {
  MachineRegisterInfo &MRI = MF.getRegInfo();
  if (!NewReg.isVirtual() || MRI.getRegAllocationHint(NewReg).first != 0)
    return;
  const auto [Type, Hinted] = MRI.getRegAllocationHint(Reg);
  if (Type == MC6809RI::PreferD || Type == MC6809RI::CompareBound)
    MRI.setRegAllocationHint(NewReg, Type, Hinted);
}

MC6809InstrCost MC6809RegisterInfo::copyCost(Register DestReg, Register SrcReg, const MC6809Subtarget &STI) const {
  if (DestReg == SrcReg)
    return MC6809InstrCost();

  const auto &AreClasses = [&](const TargetRegisterClass &Dest, const TargetRegisterClass &Src) { return Dest.contains(DestReg) && Src.contains(SrcReg); };

  auto TransferCost = MC6809InstrCost(1, 2);
  auto Push8Cost = MC6809InstrCost(1, 3);
  auto Push16Cost = MC6809InstrCost(1, 4);
  auto Pop8Cost = MC6809InstrCost(1, 3);
  auto Pop16Cost = MC6809InstrCost(1, 4);
  auto ClVCost = MC6809InstrCost(1, 2);
  auto JumpCost = MC6809InstrCost(3, 4);
  auto BranchCost = MC6809InstrCost(2, 4);
  auto LoadImm8Cost = MC6809InstrCost(2, 2);
  auto LoadImm16Cost = MC6809InstrCost(2, 3);
  auto AluImm8Cost = MC6809InstrCost(2, 2);
  auto AluImm16Cost = MC6809InstrCost(2, 3);
  auto ImpossibleCost = MC6809InstrCost(32768, 32768);

  // Spill register costs: load/store to stack via S-indexed addressing.
  auto SpillLoad8Cost = MC6809InstrCost(2, 4);   // LDA/LDB offset,S
  auto SpillStore8Cost = MC6809InstrCost(2, 4);  // STA/STB offset,S
  auto SpillLoad16Cost = MC6809InstrCost(2, 5);  // LDD offset,S
  auto SpillStore16Cost = MC6809InstrCost(2, 5); // STD offset,S

  // Real ↔ 8-bit spill register
  if ((MC6809::ACC8RegClass.contains(DestReg) && MC6809::AAcRegClass.contains(SrcReg) && !MC6809::ACC8RegClass.contains(SrcReg)) || (MC6809::ACC8RegClass.contains(DestReg) && MC6809::ABcRegClass.contains(SrcReg) && !MC6809::ACC8RegClass.contains(SrcReg)))
    return SpillLoad8Cost;
  if ((MC6809::AAcRegClass.contains(DestReg) && !MC6809::ACC8RegClass.contains(DestReg) && MC6809::ACC8RegClass.contains(SrcReg)) ||
      (MC6809::ABcRegClass.contains(DestReg) && !MC6809::ACC8RegClass.contains(DestReg) && MC6809::ACC8RegClass.contains(SrcReg)))
    return SpillStore8Cost;
  // Real ↔ 16-bit spill register
  if (MC6809::ACC16RegClass.contains(DestReg) && MC6809::ADcRegClass.contains(SrcReg) && !MC6809::ACC16RegClass.contains(SrcReg))
    return SpillLoad16Cost;
  if (MC6809::ADcRegClass.contains(DestReg) && !MC6809::ACC16RegClass.contains(DestReg) && MC6809::ACC16RegClass.contains(SrcReg))
    return SpillStore16Cost;
  // Spill ↔ spill (same size): load + store
  if (MC6809::AAcRegClass.contains(DestReg) && !MC6809::ACC8RegClass.contains(DestReg) && MC6809::AAcRegClass.contains(SrcReg) && !MC6809::ACC8RegClass.contains(SrcReg))
    return SpillLoad8Cost + SpillStore8Cost;
  if (MC6809::ABcRegClass.contains(DestReg) && !MC6809::ACC8RegClass.contains(DestReg) && MC6809::ABcRegClass.contains(SrcReg) && !MC6809::ACC8RegClass.contains(SrcReg))
    return SpillLoad8Cost + SpillStore8Cost;
  if (MC6809::ADcRegClass.contains(DestReg) && !MC6809::ACC16RegClass.contains(DestReg) && MC6809::ADcRegClass.contains(SrcReg) && !MC6809::ACC16RegClass.contains(SrcReg))
    return SpillLoad16Cost + SpillStore16Cost;

  if (AreClasses(MC6809::ACC8RegClass, MC6809::ACC8RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::ACC16RegClass, MC6809::ACC8RegClass)) {
    return TransferCost + TransferCost;
  }
  if (AreClasses(MC6809::ACC32RegClass, MC6809::ACC8RegClass)) {
    return TransferCost + TransferCost + TransferCost + TransferCost;
  }
  if (AreClasses(MC6809::Imag8RegClass, MC6809::ACC8RegClass)) {
    return MC6809InstrCost(2, 3);
  }
  if (AreClasses(MC6809::Imag16RegClass, MC6809::ACC16RegClass)) {
    return MC6809InstrCost(2, 4);
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::Imag8RegClass)) {
    return MC6809InstrCost(2, 3);
  }
  if (AreClasses(MC6809::ACC16RegClass, MC6809::Imag16RegClass)) {
    return MC6809InstrCost(2, 4);
  }
  if (AreClasses(MC6809::Imag16RegClass, MC6809::INDEX16RegClass) || AreClasses(MC6809::INDEX16RegClass, MC6809::Imag16RegClass)) {
    // INDEX16 → Imag16: TFR IX/IY,D + STD dp  (or reverse: LDD dp + TFR D,IX/IY)
    return TransferCost + MC6809InstrCost(2, 4);
  }
  if (AreClasses(MC6809::Imag8RegClass, MC6809::Imag8RegClass)) {
    return Push8Cost + Pop8Cost + copyCost(DestReg, MC6809::AA, STI) + copyCost(MC6809::AA, SrcReg, STI);
  }
  if (AreClasses(MC6809::Imag16RegClass, MC6809::Imag16RegClass)) {
    return Push16Cost + Pop16Cost + copyCost(DestReg, MC6809::AD, STI) + copyCost(MC6809::AD, SrcReg, STI);
  }
  if (AreClasses(MC6809::ACC16RegClass, MC6809::ACC16RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::ACC16RegClass, MC6809::INDEX16RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::INDEX16RegClass, MC6809::ACC16RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::INDEX16RegClass, MC6809::INDEX16RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::INDEX16RegClass)) {
    return ImpossibleCost;
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::ACC16RegClass)) {
    return ImpossibleCost;
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::ACC32RegClass)) {
    return ImpossibleCost;
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::CCFlagRegClass) || AreClasses(MC6809::CCFlagRegClass, MC6809::ACC8RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::ACC8RegClass, MC6809::CCondRegClass) || AreClasses(MC6809::CCondRegClass, MC6809::ACC8RegClass)) {
    return TransferCost;
  }
  if (AreClasses(MC6809::CCondRegClass, MC6809::CCondRegClass)) {
    return MC6809InstrCost(0, 0);
  }
  // Guard: any remaining pair is impossible (size mismatch, nonsensical).
  return ImpossibleCost;
}

// The allocator splits a value to keep a piece of it in a register where it
// is used. That pays in a real register. The imaginary registers are
// direct-page memory: a piece in one is moved between its stack slot and the
// direct page at each of its edges, a load and a store through a real
// register each time, and a use there saves a cycle or two over a use of the
// slot. Two loops showed what that costs. A count carried round a loop that
// does not use it was loaded into __rs0 before the back edge and stored to
// its slot after it, because __rs0 was wanted for something else in between.
// A value live across the call in a loop was stored to its slot before the
// call and loaded back into __rs0 after it, on every pass.
//
// An edge counts as two uses. By the cycles it should count for more, but
// the block frequencies the count rests on are estimates: a branch that
// nothing is known about is an even one. Two is what measured best over the
// C library's tests. At four, pieces are spilled for paths that seldom run:
// more of the short tests are faster, the long ones are slower and the
// library is larger.
unsigned MC6809RegisterInfo::getCostlyRegEdgeWeight(const MachineFunction &MF) const { return 2; }
