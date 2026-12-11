//===-- MC6809FoldAddSub16.cpp - Refold i16 add/sub byte chains -----------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Bug #360: recover native 16-bit ADDD/SUBD from byte-decomposed i16 adds.
//
// The legalizer narrows G_ADD/G_SUB s16 to an s8 carry chain
// (MC6809LegalizerInfo.cpp: "G_ADD/G_SUB use s8-only rules"), because an
// earlier attempt to keep i16 add native through the selector miscompiled
// atoi-like code at -O0 (a reg-bank / phi issue with INDEX-bank operands;
// see the NOTE in the legalizer). The selector therefore emits, for an
// i16 add of an immediate:
//
//     %lo  = EXTRACT_LO_i16 %src
//     %hi  = EXTRACT_HI_i16 %src
//     %rlo = AddSetCarry_i8_Imm    %lo, <loImm>   (defs carry %c)
//     %rhi = AddSetCarryUse_i8_Imm %hi, <hiImm>   (uses carry %c)
//     %dst = MERGE_LOHI_i16 %rlo, %rhi
//
// which lowers to `addb #lo; adca #hi` plus byte-spill staging, instead of
// the single `addd #imm` MC6809 has natively. The byte path also only sets
// per-byte flags, forcing a redundant 16-bit compare on the result.
//
// This pass runs on selected SSA MIR at -O1+ (addMachineSSAOptimization)
// and refolds that exact idiom back into the existing Add_i16_Imm pseudo
// (which expands to ADDDi16). It is safe with respect to the reverted i16
// selector work because:
//   * it never runs at -O0 (where #85b manifested), and
//   * it only ever matches a byte chain, which the selector emits solely
//     for ACCUM-bank i16 adds — pointer (INDEX-bank) arithmetic selects to
//     LEA and never produces this shape. So the refold is bank-safe by
//     construction; no INDEX-bank value is ever moved into ADDD here.
//
// Immediate form only for now; the reg/reg (SubSetCarry / AddSetCarry_Reg)
// forms are a follow-up.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/MapVector.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/CommandLine.h"

#define DEBUG_TYPE "mc6809-fold-addsub16"

using namespace llvm;

static cl::opt<bool> EnableFoldAddSub16("mc6809-enable-fold-addsub16", cl::init(true), cl::Hidden,
                                        cl::desc("Bug #360: refold byte-decomposed i16 add/sub of an immediate "
                                                 "back into native ADDD/SUBD"));

static cl::opt<bool> ReadBytesFromMerge("mc6809-fold-addsub16-read-merged-bytes", cl::init(true), cl::Hidden,
                                        cl::desc("Give other readers of a merged add/sub chain's bytes the bytes of the merged word, so that the chain folds"));

static cl::opt<bool> FoldSharedExtracts("mc6809-fold-addsub16-shared-extracts", cl::init(true), cl::Hidden,
                                        cl::desc("Fold an add/sub chain whose operand bytes are extracts another instruction also reads"));

namespace {

class MC6809FoldAddSub16 : public MachineFunctionPass {
public:
  static char ID;
  MC6809FoldAddSub16() : MachineFunctionPass(ID) { llvm::initializeMC6809FoldAddSub16Pass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 fold i16 add/sub byte chains"; }
};

} // namespace

/// The single virtual-register operand of MI matching the def/use predicate
/// (used to thread the imaginary carry register between the chain's halves).
static Register implicitVReg(const MachineInstr &MI, bool WantDef) {
  for (const MachineOperand &MO : MI.operands()) {
    if (!MO.isReg() || !MO.isImplicit() || !MO.getReg().isVirtual())
      continue;
    if (MO.isDef() == WantDef)
      return MO.getReg();
  }
  return Register();
}

/// The high-byte opcode that completes a chain whose low byte is Opc, or 0.
static unsigned chainTailOpcode(unsigned Opc) {
  switch (Opc) {
  case MC6809::AddSetCarry_i8_Imm:
    return MC6809::AddSetCarryUse_i8_Imm;
  case MC6809::AddSetCarry_i8_Mem:
    return MC6809::AddSetCarryUse_i8_Mem;
  case MC6809::AddSetCarry_i8_Reg:
    return MC6809::AddSetCarryUse_i8_Reg;
  case MC6809::SubSetCarry_i8_Mem:
    return MC6809::SubSetCarryUse_i8_Mem;
  case MC6809::SubSetCarry_i8_Reg:
    return MC6809::SubSetCarryUse_i8_Reg;
  default:
    return 0;
  }
}

/// An add whose result feeds another add straight from its two bytes --
/// `x + y + 1000` -- never forms the MERGE_LOHI_i16 the fold below starts
/// from, so neither add would fold. Give each such pair of bytes the shape a
/// whole i16 value has (a MERGE, then EXTRACT_LO/HI of it for the next add),
/// so that both adds fold. Returns whether anything changed.
static bool splitChainedChains(MachineFunction &MF) {
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const auto &TII = *MF.getSubtarget().getInstrInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    SmallVector<std::pair<MachineInstr *, MachineInstr *>, 4> Pairs;
    for (MachineInstr &LoDef : MBB) {
      unsigned TailOpc = chainTailOpcode(LoDef.getOpcode());
      if (!TailOpc)
        continue;
      Register CarryOut = implicitVReg(LoDef, /*WantDef=*/true);
      Register LoR = LoDef.getOperand(0).getReg();
      if (!CarryOut || !MRI.hasOneNonDBGUse(CarryOut) || !MRI.hasOneNonDBGUse(LoR))
        continue;
      MachineInstr &HiDef = *MRI.use_instr_nodbg_begin(CarryOut);
      if (HiDef.getOpcode() != TailOpc || HiDef.getParent() != &MBB)
        continue;
      Register HiCarryOut = implicitVReg(HiDef, /*WantDef=*/true);
      Register HiR = HiDef.getOperand(0).getReg();
      if ((HiCarryOut && !MRI.use_nodbg_empty(HiCarryOut)) || !MRI.hasOneNonDBGUse(HiR))
        continue;
      // Both bytes must feed the same operand of the next add's two bytes.
      MachineInstr &LoUse = *MRI.use_instr_nodbg_begin(LoR);
      MachineInstr &HiUse = *MRI.use_instr_nodbg_begin(HiR);
      unsigned NextTail = chainTailOpcode(LoUse.getOpcode());
      if (!NextTail || HiUse.getOpcode() != NextTail || LoUse.getParent() != &MBB || HiUse.getParent() != &MBB || implicitVReg(LoUse, true) != implicitVReg(HiUse, false))
        continue;
      unsigned LoIdx = LoUse.findRegisterUseOperandIdx(LoR, nullptr);
      unsigned HiIdx = HiUse.findRegisterUseOperandIdx(HiR, nullptr);
      if (LoIdx != HiIdx)
        continue;
      // This add must be complete before the next one starts, where the new
      // instructions go (they set N, Z and V; the next add sets every flag).
      bool TailFirst = false;
      for (auto It = HiDef.getIterator(); It != MBB.end(); ++It)
        if (&*It == &LoUse) {
          TailFirst = true;
          break;
        }
      if (!TailFirst)
        continue;
      Pairs.push_back({&LoDef, &HiDef});
    }
    for (auto [LoDef, HiDef] : Pairs) {
      Register LoR = LoDef->getOperand(0).getReg();
      Register HiR = HiDef->getOperand(0).getReg();
      MachineInstr &LoUse = *MRI.use_instr_nodbg_begin(LoR);
      MachineInstr &HiUse = *MRI.use_instr_nodbg_begin(HiR);
      const DebugLoc &DL = LoUse.getDebugLoc();
      Register Whole = MRI.createVirtualRegister(&MC6809::ACC16RegClass);
      BuildMI(MBB, LoUse, DL, TII.get(MC6809::MERGE_LOHI_i16), Whole).addReg(LoR).addReg(HiR);
      // The class the extracts define (A or B), not the one the add's
      // result happened to have: the add may have been given the wider
      // byte class, which includes registers an extract cannot produce.
      Register NewLo = MRI.createVirtualRegister(&MC6809::ACC8_ABRegClass);
      Register NewHi = MRI.createVirtualRegister(&MC6809::ACC8_ABRegClass);
      BuildMI(MBB, LoUse, DL, TII.get(MC6809::EXTRACT_LO_i16), NewLo).addReg(Whole);
      BuildMI(MBB, LoUse, DL, TII.get(MC6809::EXTRACT_HI_i16), NewHi).addReg(Whole);
      LoUse.substituteRegister(LoR, NewLo, 0, *MRI.getTargetRegisterInfo());
      HiUse.substituteRegister(HiR, NewHi, 0, *MRI.getTargetRegisterInfo());
      Changed = true;
    }
  }
  return Changed;
}

/// Whether Opc is the high byte of a carry chain (a "Use" tail).
static bool isChainTailOpcode(unsigned Opc) {
  switch (Opc) {
  case MC6809::AddSetCarryUse_i8_Imm:
  case MC6809::AddSetCarryUse_i8_Mem:
  case MC6809::AddSetCarryUse_i8_Reg:
  case MC6809::SubSetCarryUse_i8_Mem:
  case MC6809::SubSetCarryUse_i8_Reg:
    return true;
  default:
    return false;
  }
}

/// Whether Opc is a byte of a carry chain, its head or a later link.
static bool isChainByteOpcode(unsigned Opc) { return chainTailOpcode(Opc) || isChainTailOpcode(Opc); }

/// A chain whose bytes are merged into a word and also read on their own --
/// a remainder `x - q * y` stored and then used in `rem - y` -- folds neither
/// itself nor its reader: the fold below wants the merge to be the bytes'
/// only reader. Give every other reader the byte from the merged word
/// (EXTRACT_LO/HI, a subregister of it), so the merge is. Returns whether
/// anything changed.
static bool readBytesFromMerge(MachineFunction &MF) {
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const auto &TII = *MF.getSubtarget().getInstrInfo();
  const TargetRegisterInfo &TRI = *MRI.getTargetRegisterInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    SmallVector<MachineInstr *, 8> Merges;
    for (MachineInstr &MI : MBB)
      if (MI.getOpcode() == MC6809::MERGE_LOHI_i16)
        Merges.push_back(&MI);
    for (MachineInstr *Merge : Merges) {
      Register Whole = Merge->getOperand(0).getReg();
      Register LoR = Merge->getOperand(1).getReg();
      Register HiR = Merge->getOperand(2).getReg();
      if (!Whole.isVirtual() || !LoR.isVirtual() || !HiR.isVirtual() || LoR == HiR)
        continue;
      MachineInstr *LoDef = MRI.getVRegDef(LoR);
      MachineInstr *HiDef = MRI.getVRegDef(HiR);
      // Both bytes made by one chain in this block, so that the merge, which
      // follows them here, comes before every other reader in this block
      // that it is placed ahead of, and dominates every reader elsewhere.
      if (!LoDef || !HiDef || LoDef->getParent() != &MBB || HiDef->getParent() != &MBB || !isChainByteOpcode(LoDef->getOpcode()) || !isChainByteOpcode(HiDef->getOpcode()))
        continue;
      auto AfterMerge = [&](const MachineInstr &U) {
        if (U.getParent() != &MBB)
          return true;
        for (auto It = std::next(Merge->getIterator()); It != MBB.end(); ++It)
          if (&*It == &U)
            return true;
        return false;
      };
      // The extracts go before the first reader in each block, so that what
      // lives from the merge to there is the one word, not two bytes pinned
      // to A and B; and before a chain's head, not between two of its links,
      // where the carry is in C. An extract sets N, Z and V (and leaves C),
      // so a reader of those, or a PHI, keeps its byte.
      SmallVector<std::pair<MachineOperand *, bool>, 4> Others; // (use, is the high byte)
      bool Movable = true;
      for (auto [R, IsHi] : {std::pair{LoR, false}, std::pair{HiR, true}})
        for (MachineOperand &MO : MRI.use_nodbg_operands(R)) {
          MachineInstr &U = *MO.getParent();
          if (&U == Merge)
            continue;
          if (U.isPHI() || !AfterMerge(U) || U.readsRegister(MC6809::NZ, &TRI) || U.readsRegister(MC6809::V, &TRI)) {
            Movable = false;
            break;
          }
          Others.push_back({&MO, IsHi});
        }
      if (!Movable || Others.empty())
        continue;
      // The first reader in each block, and the classes the readers there
      // allow for each byte.
      struct Site {
        MachineInstr *First = nullptr;
        const TargetRegisterClass *RC[2] = {&MC6809::ACC8_ABRegClass, &MC6809::ACC8_ABRegClass};
      };
      // Kept in the order the blocks are met: each is given two new
      // registers below, and a map walked in the order of the blocks'
      // addresses would number them differently from one run of the
      // compiler to the next.
      MapVector<MachineBasicBlock *, Site> Sites;
      for (auto [MO, IsHi] : Others) {
        MachineInstr &U = *MO->getParent();
        Site &S = Sites[U.getParent()];
        if (!S.First)
          S.First = &U;
        else
          for (MachineInstr &I : *U.getParent()) {
            if (&I == S.First)
              break;
            if (&I == &U) {
              S.First = &U;
              break;
            }
          }
        S.RC[IsHi] = S.RC[IsHi] ? TRI.getCommonSubClass(S.RC[IsHi], MRI.getRegClass(MO->getReg())) : nullptr;
      }
      for (auto &[BB, S] : Sites)
        if (!S.RC[0] || !S.RC[1])
          Movable = false;
      if (!Movable)
        continue;
      DenseMap<MachineBasicBlock *, std::pair<Register, Register>> New;
      for (auto &[BB, S] : Sites) {
        Register Lo = MRI.createVirtualRegister(S.RC[0]), Hi = MRI.createVirtualRegister(S.RC[1]);
        BuildMI(*BB, S.First, S.First->getDebugLoc(), TII.get(MC6809::EXTRACT_LO_i16), Lo).addReg(Whole);
        BuildMI(*BB, S.First, S.First->getDebugLoc(), TII.get(MC6809::EXTRACT_HI_i16), Hi).addReg(Whole);
        New[BB] = {Lo, Hi};
      }
      for (auto [MO, IsHi] : Others) {
        auto [Lo, Hi] = New[MO->getParent()->getParent()];
        MO->setReg(IsHi ? Hi : Lo);
      }
      Changed = true;
    }
  }
  return Changed;
}

/// Whether all that Load reads is an incoming argument's slot. Those are
/// fixed and immutable: no store in this function writes one, whatever
/// address it is made through.
static bool readsOnlyArguments(const MachineInstr &Load) {
  const MachineFrameInfo &MFI = Load.getMF()->getFrameInfo();
  bool AnySlot = false;
  for (const MachineOperand &MO : Load.operands()) {
    if (!MO.isFI())
      continue;
    AnySlot = true;
    if (!MFI.isFixedObjectIndex(MO.getIndex()) || !MFI.isImmutableObjectIndex(MO.getIndex()))
      return false;
  }
  return AnySlot;
}

/// Whether A and B, each a load or a store of a word, are known to touch
/// different words: the same base and offsets two or more apart.
static bool differentWordsOfOneBase(const MachineInstr &A, const MachineInstr &B) {
  auto IsWordAccess = [](const MachineInstr &MI) { return MI.getOpcode() == MC6809::Load_i16_Mem || MI.getOpcode() == MC6809::Store_i16_Mem; };
  if (!IsWordAccess(A) || !IsWordAccess(B))
    return false;
  const MachineOperand &BaseA = A.getOperand(1), &BaseB = B.getOperand(1);
  if (!BaseA.isIdenticalTo(BaseB) || !(BaseA.isFI() || (BaseA.isReg() && BaseA.getReg().isVirtual())))
    return false;
  auto Offset = [](const MachineOperand &MO) -> std::optional<int64_t> {
    if (MO.isImm())
      return MO.getImm();
    if (MO.isCImm())
      return MO.getCImm()->getSExtValue();
    return std::nullopt;
  };
  auto OffA = Offset(A.getOperand(2)), OffB = Offset(B.getOperand(2));
  return OffA && OffB && (*OffA - *OffB >= 2 || *OffB - *OffA >= 2);
}

/// Whether MI, an instruction that is neither a store nor a call, may read
/// memory that Store writes.
static bool mayReadWhatIsStored(const MachineInstr &MI, const MachineInstr &Store) {
  if (!MI.mayLoad())
    return false;
  switch (MI.getOpcode()) {
  // Register forms: what they read is their own operand, pushed and pulled
  // within their expansion.
  case MC6809::AddSetCarry_i8_Reg:
  case MC6809::AddSetCarryUse_i8_Reg:
  case MC6809::SubSetCarry_i8_Reg:
  case MC6809::SubSetCarryUse_i8_Reg:
    return false;
  default:
    break;
  }
  // A read of an incoming argument's slot is known by its frame index,
  // whether or not it has a memory operand to go by; a read with neither is
  // not known at all.
  if (readsOnlyArguments(MI) || differentWordsOfOneBase(MI, Store))
    return false;
  if (!MI.memoperands_empty())
    return Store.mayAlias(static_cast<BatchAAResults *>(nullptr), MI, /*UseTBAA=*/false);
  return true;
}

/// Piece has just produced one 16-bit piece of a chain's result, and First is
/// the first instruction of that piece's arithmetic. When all that reads the
/// piece is a store, bring the store up to follow it, when nothing between
/// reads or writes memory and the store's address is already computed; then
/// bring the later pieces' operand loads down to where they are used.
static void storePieceWhereItIsMade(MachineInstr &Piece, MachineInstr &First) {
  MachineBasicBlock &MBB = *Piece.getParent();
  MachineRegisterInfo &MRI = MBB.getParent()->getRegInfo();
  const TargetRegisterInfo &TRI = *MRI.getTargetRegisterInfo();
  Register Whole = Piece.getOperand(0).getReg();
  if (!MRI.hasOneNonDBGUse(Whole))
    return;
  MachineInstr &Store = *MRI.use_instr_nodbg_begin(Whole);
  if (Store.getOpcode() != MC6809::Store_i16_Mem || Store.getParent() != &MBB || !Store.getOperand(0).isReg() || Store.getOperand(0).getReg() != Whole || Store.hasOrderedMemoryRef())
    return;
  bool Movable = true;
  for (auto It = std::next(Piece.getIterator()); Movable && &*It != &Store; ++It) {
    if (It == MBB.end()) {
      Movable = false;
      break;
    }
    if (It->isDebugInstr())
      continue;
    // A load the store cannot reach may stay ahead of it (an operand
    // read from an argument slot, say), and so may the store of another
    // word of the same value (a chain worked from the top down meets its
    // stores in the other order); any other store, or a call, ends the
    // search.
    if (It->isCall() || It->isInlineAsm() || (It->mayStore() && !differentWordsOfOneBase(*It, Store)) || mayReadWhatIsStored(*It, Store))
      Movable = false;
    for (unsigned I = 1, E = Store.getNumExplicitOperands(); Movable && I != E; ++I) {
      const MachineOperand &MO = Store.getOperand(I);
      if (MO.isReg() && MO.getReg() && It->modifiesRegister(MO.getReg(), &TRI))
        Movable = false;
    }
  }
  if (!Movable)
    return;
  MBB.splice(std::next(Piece.getIterator()), &MBB, Store.getIterator());

  // The later pieces' operands were loaded before the chain began and
  // would now sit in direct-page registers across this piece's
  // arithmetic. Bring each such load down to its first use, when
  // everything that reads it comes after the store just placed and
  // nothing on the way may write what it reads.
  DenseMap<const MachineInstr *, unsigned> Order;
  unsigned N = 0;
  for (const MachineInstr &I : MBB)
    Order[&I] = N++;
  SmallVector<MachineInstr *, 4> Loads;
  for (auto It = MBB.begin(); &*It != &First; ++It)
    if (It->getOpcode() == MC6809::Load_i16_Mem && !It->hasOrderedMemoryRef() && It->getOperand(0).getReg().isVirtual())
      Loads.push_back(&*It);
  for (MachineInstr *Load : Loads) {
    MachineInstr *FirstUse = nullptr;
    bool AllLater = true;
    for (MachineInstr &U : MRI.use_nodbg_instructions(Load->getOperand(0).getReg())) {
      if (U.getParent() != &MBB || U.isPHI() || Order[&U] < Order[&Store])
        AllLater = false;
      else if (!FirstUse || Order[&U] < Order[FirstUse])
        FirstUse = &U;
    }
    if (!AllLater || !FirstUse)
      continue;
    bool Clear = true;
    const bool FromArguments = readsOnlyArguments(*Load);
    for (auto It = std::next(Load->getIterator()); Clear && &*It != FirstUse; ++It) {
      if (It->isDebugInstr())
        continue;
      if (It->isCall() || It->isInlineAsm() || (!FromArguments && It->mayStore() && !differentWordsOfOneBase(*Load, *It) && Load->mayAlias(static_cast<BatchAAResults *>(nullptr), *It, /*UseTBAA=*/false)))
        Clear = false;
      for (unsigned I = 1, E = Load->getNumExplicitOperands(); Clear && I != E; ++I) {
        const MachineOperand &MO = Load->getOperand(I);
        if (MO.isReg() && MO.getReg() && It->modifiesRegister(MO.getReg(), &TRI))
          Clear = false;
      }
    }
    if (Clear)
      MBB.splice(FirstUse->getIterator(), &MBB, Load->getIterator());
  }
}

/// A 32- or 64-bit add or subtract is a chain of byte operations, and the
/// bytes of each 16-bit piece of the result are put together (MERGE_LOHI_i16)
/// only after the whole chain, where the result is first used:
///
///     %l0 = AddSetCarry    ...          low word, low byte
///     %l1 = AddSetCarryUse ...          low word, high byte
///     %h0 = AddSetCarryUse ...          high word
///     %h1 = AddSetCarryUse ...
///     %lo = MERGE_LOHI_i16 %l0, %l1
///     %hi = MERGE_LOHI_i16 %h0, %h1
///     Store_i16_Mem %lo, ...
///     Store_i16_Mem %hi, ...
///
/// So the low word's two bytes are live across the high word's arithmetic,
/// which needs both accumulators: they are spilled, a byte to a slot, and
/// merged again from the slots through a saved D. Merge each piece as soon
/// as its second byte exists, and when all that reads the piece is a store,
/// store it there too; then bring the later pieces' operand loads down to
/// where they are used. The low word is then loaded, computed, merged and
/// stored before the high word is touched, as one would write it by hand.
///
/// Only a piece whose last byte hands its carry to a later link is moved.
/// What must survive from there to the next link is the carry alone, and a
/// merge and a store leave C as it is (they set N, Z and V). The last piece
/// of a chain is left where it is: its flags may be read by what follows.
static bool hoistChainMerges(MachineFunction &MF) {
  MachineRegisterInfo &MRI = MF.getRegInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    SmallVector<MachineInstr *, 8> Merges;
    for (MachineInstr &MI : MBB)
      if (MI.getOpcode() == MC6809::MERGE_LOHI_i16)
        Merges.push_back(&MI);
    for (MachineInstr *Merge : Merges) {
      Register LoR = Merge->getOperand(1).getReg();
      Register HiR = Merge->getOperand(2).getReg();
      if (!LoR.isVirtual() || !HiR.isVirtual() || !MRI.hasOneNonDBGUse(LoR) || !MRI.hasOneNonDBGUse(HiR))
        continue;
      MachineInstr *LoDef = MRI.getVRegDef(LoR);
      MachineInstr *HiDef = MRI.getVRegDef(HiR);
      // The piece's two bytes, low then high, joined by the carry and with
      // the high byte's carry going on to another link in this block.
      if (!LoDef || !HiDef || LoDef->getParent() != &MBB || HiDef->getParent() != &MBB || !isChainTailOpcode(HiDef->getOpcode()))
        continue;
      if (!chainTailOpcode(LoDef->getOpcode()) && !isChainTailOpcode(LoDef->getOpcode()))
        continue;
      Register LoCarry = implicitVReg(*LoDef, /*WantDef=*/true);
      if (!LoCarry || implicitVReg(*HiDef, /*WantDef=*/false) != LoCarry)
        continue;
      Register CarryOut = implicitVReg(*HiDef, /*WantDef=*/true);
      if (!CarryOut || !MRI.hasOneNonDBGUse(CarryOut))
        continue;
      MachineInstr &NextLink = *MRI.use_instr_nodbg_begin(CarryOut);
      if (NextLink.getParent() != &MBB || !isChainTailOpcode(NextLink.getOpcode()))
        continue;
      // The merge comes after the next link (it is not already in place).
      bool AfterNext = false;
      for (auto It = std::next(NextLink.getIterator()); It != MBB.end(); ++It)
        if (&*It == Merge) {
          AfterNext = true;
          break;
        }
      if (!AfterNext)
        continue;
      auto After = std::next(HiDef->getIterator());
      MBB.splice(After, &MBB, Merge->getIterator());
      Changed = true;

      storePieceWhereItIsMade(*Merge, *LoDef);
    }
  }
  return Changed;
}

/// A long or a long long shifted by one bit is a chain of word shifts joined
/// by the carry (LSL, LSR or ASR, then ROL or ROR for each word after it),
/// and it comes with every word loaded before the first shift and stored
/// after the last, as the add chains above do. With one 16-bit accumulator
/// that is a word put aside in a direct-page register for each link. Store
/// each word as it is shifted and load the next one then:
///
///     ldd 4,s ; aslb ; rola ; std 2,x
///     ldd 2,s ; rolb ; rola ; std ,x
///
/// A store and a load leave C as it is, as above, and again the last word is
/// left where it is.
static bool storeShiftedWords(MachineFunction &MF) {
  MachineRegisterInfo &MRI = MF.getRegInfo();
  bool Changed = false;
  auto IsRotate = [](unsigned Opc) { return Opc == MC6809::ROL_i16_Reg || Opc == MC6809::ROR_i16_Reg; };
  for (MachineBasicBlock &MBB : MF) {
    SmallVector<MachineInstr *, 8> Links;
    for (MachineInstr &MI : MBB)
      switch (MI.getOpcode()) {
      case MC6809::LSL_i16_Reg:
      case MC6809::LSR_i16_Reg:
      case MC6809::ASR_i16_Reg:
      case MC6809::ROL_i16_Reg:
      case MC6809::ROR_i16_Reg:
        Links.push_back(&MI);
        break;
      default:
        break;
      }
    for (MachineInstr *Link : Links) {
      Register CarryOut = implicitVReg(*Link, /*WantDef=*/true);
      if (!CarryOut || !MRI.hasOneNonDBGUse(CarryOut))
        continue;
      MachineInstr &NextLink = *MRI.use_instr_nodbg_begin(CarryOut);
      if (NextLink.getParent() != &MBB || !IsRotate(NextLink.getOpcode()))
        continue;
      MachineInstr *Before = Link->getNextNode();
      storePieceWhereItIsMade(*Link, *Link);
      Changed |= Link->getNextNode() != Before;
    }
  }
  return Changed;
}

bool MC6809FoldAddSub16::runOnMachineFunction(MachineFunction &MF) {
  if (!EnableFoldAddSub16)
    return false;

  MachineRegisterInfo &MRI = MF.getRegInfo();
  const auto &TII = *MF.getSubtarget().getInstrInfo();
  const auto &TRI = *MF.getSubtarget().getRegisterInfo();
  bool Changed = ReadBytesFromMerge && readBytesFromMerge(MF);
  Changed |= splitChainedChains(MF);

  auto DefOf = [&](Register R) -> MachineInstr * { return R.isVirtual() ? MRI.getVRegDef(R) : nullptr; };
  // An extract this chain shares (machine CSE merges equal ones) can be read
  // past when its other readers are bytes of add/sub chains too: they fold in
  // their turn and leave it dead. Read past for any other reader, it keeps a
  // byte alive beside the word it comes from. On the 6809 the word's add or
  // subtract needs D, A and B are its halves, and D is saved and restored
  // around it (strcmp-1's fill loop, `*p++ = c` then `c + 1`: 4% slower).
  // The 6309 does it in W and keeps the byte in B (25% faster).
  //
  // The 6809's exception is a constant added to a word whose byte is read
  // only in the chain's own block (OtherReadersIn): a 16-bit count whose low
  // byte is used each time round, `c ^= (char)i` or `p[i] = (char)i`. As byte
  // additions the count is tied to D for the whole loop, and whatever else
  // wants an accumulator there lives in memory; as one addition it can be
  // stepped in an index register (test-memset 3.8% faster, test-strncpy 5%).
  // Not for a register or memory operand: on two registers the 16-bit
  // operation goes through the stack (a test of open_memstream 4.8% slower).
  // Not for a byte read in another block: that is the fill loop above, where
  // the byte outlives the addition.
  bool Has6309 = MF.getSubtarget<MC6809Subtarget>().has6309();
  auto SharedOnlyWithChains = [&](Register Byte, const MachineBasicBlock *OtherReadersIn = nullptr) {
    if (MRI.hasOneNonDBGUse(Byte))
      return true;
    if (!FoldSharedExtracts)
      return false;
    if (Has6309)
      return true;
    for (const MachineInstr &U : MRI.use_nodbg_instructions(Byte))
      if (!isChainByteOpcode(U.getOpcode()) && U.getParent() != OtherReadersIn)
        return false;
    return true;
  };

  SmallVector<MachineInstr *, 8> ToErase;
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &MI : MBB) {
      if (MI.getOpcode() != MC6809::MERGE_LOHI_i16)
        continue;
      // %dst = MERGE_LOHI_i16 %lo, %hi
      Register Dst = MI.getOperand(0).getReg();
      Register LoR = MI.getOperand(1).getReg();
      Register HiR = MI.getOperand(2).getReg();

      MachineInstr *LoDef = DefOf(LoR);
      MachineInstr *HiDef = DefOf(HiR);
      if (!LoDef || !HiDef)
        continue;

      // Classify the carry-chain family from the low-byte op. LoDef must be
      // the non-Use head of the chain (so it can't be a middle byte of a
      // wider add); HiDef must be the matching Use tail. `- C` reaches the
      // backend canonicalised to `+ (-C)`, so the Imm form is Add-only.
      enum Kind { Imm, Mem, Reg } Kind;
      unsigned HiOpc, ResultOpc;
      switch (LoDef->getOpcode()) {
      case MC6809::AddSetCarry_i8_Imm:
        HiOpc = MC6809::AddSetCarryUse_i8_Imm;
        ResultOpc = MC6809::Add_i16_Imm;
        Kind = Imm;
        break;
      case MC6809::AddSetCarry_i8_Mem:
        HiOpc = MC6809::AddSetCarryUse_i8_Mem;
        ResultOpc = MC6809::Add_i16_Mem;
        Kind = Mem;
        break;
      case MC6809::AddSetCarry_i8_Reg:
        HiOpc = MC6809::AddSetCarryUse_i8_Reg;
        ResultOpc = MC6809::Add_i16_Reg;
        Kind = Reg;
        break;
      case MC6809::SubSetCarry_i8_Mem:
        HiOpc = MC6809::SubSetCarryUse_i8_Mem;
        ResultOpc = MC6809::Sub_i16_Mem;
        Kind = Mem;
        break;
      case MC6809::SubSetCarry_i8_Reg:
        HiOpc = MC6809::SubSetCarryUse_i8_Reg;
        ResultOpc = MC6809::Sub_i16_Reg;
        Kind = Reg;
        break;
      default:
        continue;
      }
      if (HiDef->getOpcode() != HiOpc)
        continue;

      // Confirm a genuine low->high carry chain: LoDef's imaginary carry
      // def must be exactly the carry HiDef consumes.
      Register CarryOut = implicitVReg(*LoDef, /*WantDef=*/true);
      Register CarryIn = implicitVReg(*HiDef, /*WantDef=*/false);
      if (!CarryOut || CarryOut != CarryIn)
        continue;

      // The chain must END here: this is a complete, standalone i16 add/sub
      // only if HiDef's own carry-out is dead. If it is live, these two bytes
      // are the low half of a WIDER add (i32/i64) and the carry must keep
      // propagating — folding to ADDD/SUBD would drop the imaginary carry
      // vreg the next byte consumes.
      Register HiCarryOut = implicitVReg(*HiDef, /*WantDef=*/true);
      if (HiCarryOut && !MRI.use_nodbg_empty(HiCarryOut))
        continue;

      // The byte chain leaves CC ($nz/$v/$c) set at its tail; collapsing it to
      // one ADDD/SUBD moves that flag-set to the MERGE position. If anything
      // downstream reads those flags — e.g. usub-sat branches on the
      // subtract's borrow via `$c` between the chain and the MERGE — the fold
      // would reorder the flag-set past the reader and miscompile. Only fold
      // when the chain's CC defs are unused (the common case: the value is
      // consumed via MERGE and any test recomputes its own flags).
      MachineBasicBlock *ChainBB = HiDef->getParent();
      bool FlagsConsumed = false;
      for (auto It = std::next(HiDef->getIterator()); It != ChainBB->end(); ++It) {
        if (It->readsRegister(MC6809::C, &TRI) || It->readsRegister(MC6809::NZ, &TRI) || It->readsRegister(MC6809::V, &TRI)) {
          FlagsConsumed = true;
          break;
        }
        if (It->definesRegister(MC6809::C, &TRI) && It->definesRegister(MC6809::NZ, &TRI) && It->definesRegister(MC6809::V, &TRI))
          break; // all CC flags overwritten before any read — safe
      }
      if (!FlagsConsumed)
        for (MachineBasicBlock *Succ : ChainBB->successors())
          if (Succ->isLiveIn(MC6809::C) || Succ->isLiveIn(MC6809::NZ) || Succ->isLiveIn(MC6809::V)) {
            FlagsConsumed = true;
            break;
          }
      if (FlagsConsumed)
        continue;

      // op0=dst, op1=src(tied minuend), then the subtrahend operand(s). The
      // minuend is normally the lo/hi halves of one i16 value (EXTRACT_LO/HI).
      // It may instead be a constant: `0 - x` (the negate) materialises the
      // minuend into the byte accumulators with Load_i8_Imm rather than an
      // EXTRACT, so it slipped through and stayed a byte chain. For the memory
      // subtrahend form we rematerialise the constant as one Load_i16_Imm and
      // let the native op subtract memory from it: `ldd #imm; subd mem`.
      Register LoSrc = LoDef->getOperand(1).getReg();
      Register HiSrc = HiDef->getOperand(1).getReg();
      MachineInstr *LoSrcDef = DefOf(LoSrc);
      MachineInstr *HiSrcDef = DefOf(HiSrc);
      if (!LoSrcDef || !HiSrcDef)
        continue;
      if (!MRI.hasOneNonDBGUse(LoR) || !MRI.hasOneNonDBGUse(HiR) || !MRI.hasOneNonDBGUse(CarryOut))
        continue;

      Register Src;
      SmallVector<MachineInstr *, 2> SrcDefsToErase;
      bool MaterialiseConst = false;
      int16_t ConstImm = 0;
      const MachineBasicBlock *ConstantsBlock = Kind == Imm ? LoDef->getParent() : nullptr;
      if (LoSrcDef->getOpcode() == MC6809::EXTRACT_LO_i16 && HiSrcDef->getOpcode() == MC6809::EXTRACT_HI_i16 && LoSrcDef->getOperand(1).getReg() == HiSrcDef->getOperand(1).getReg() && SharedOnlyWithChains(LoSrc, ConstantsBlock) &&
          SharedOnlyWithChains(HiSrc, ConstantsBlock)) {
        // Extracted-halves minuend: the common `x +/- y`, `x - 1`, ... shape.
        // The 16-bit operation reads the word itself; a shared extract stays
        // for its other reader until that folds too.
        Src = LoSrcDef->getOperand(1).getReg();
        if (MRI.hasOneNonDBGUse(LoSrc))
          SrcDefsToErase.push_back(LoSrcDef);
        if (MRI.hasOneNonDBGUse(HiSrc))
          SrcDefsToErase.push_back(HiSrcDef);
      } else if ((Kind == Mem || Kind == Reg) && LoSrcDef->getOpcode() == MC6809::Load_i8_Imm && HiSrcDef->getOpcode() == MC6809::Load_i8_Imm && LoSrcDef->getOperand(1).isImm() && HiSrcDef->getOperand(1).isImm()) {
        // Constant minuend (`0 - x` negate, `C - x`) against a memory or
        // register subtrahend. The memory form becomes `ldd #imm; subd mem`;
        // the register form becomes the native reg-reg subtract (SUBR on
        // HD6309, a push+SUBD idiom on plain 6809 via Sub_i16_Reg). One shared
        // Load_i8_Imm covers both halves when the bytes are equal (e.g. 0);
        // otherwise two distinct byte defs. Each must feed only this chain so
        // rematerialising the whole i16 minuend is safe.
        ConstImm = (int16_t)(((HiSrcDef->getOperand(1).getImm() & 0xFF) << 8) | (LoSrcDef->getOperand(1).getImm() & 0xFF));
        // The register subtrahend form pays a constant materialisation plus,
        // on plain 6809, a subtrahend spill; that only wins for the true
        // negate (minuend 0 → `subr`/`ldd #0` with no extra load). A non-zero
        // constant minus a register is better left as the byte chain. The
        // memory form is always a win (`ldd #imm; subd mem`), so keep any C
        // there.
        if (Kind == Reg && ConstImm != 0)
          continue;
        if (LoSrc == HiSrc) {
          bool OnlyChainUses = true;
          for (MachineInstr &U : MRI.use_nodbg_instructions(LoSrc))
            if (&U != LoDef && &U != HiDef) {
              OnlyChainUses = false;
              break;
            }
          if (!OnlyChainUses)
            continue;
          SrcDefsToErase.push_back(LoSrcDef);
        } else {
          if (!MRI.hasOneNonDBGUse(LoSrc) || !MRI.hasOneNonDBGUse(HiSrc))
            continue;
          SrcDefsToErase.push_back(LoSrcDef);
          SrcDefsToErase.push_back(HiSrcDef);
        }
        MaterialiseConst = true;
      } else {
        continue;
      }

      if (MaterialiseConst) {
        Src = MRI.createVirtualRegister(MRI.getRegClass(Dst));
        BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(MC6809::Load_i16_Imm), Src).addImm(ConstImm);
      }

      auto MIB = BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(ResultOpc), Dst).addReg(Src);

      if (Kind == Imm) {
        if (!LoDef->getOperand(2).isImm() || !HiDef->getOperand(2).isImm()) {
          MIB->eraseFromParent();
          continue;
        }
        // imm16 = hi:lo byte immediates of the original i16 addend.
        int16_t Imm16 = (int16_t)(((HiDef->getOperand(2).getImm() & 0xFF) << 8) | (LoDef->getOperand(2).getImm() & 0xFF));
        MIB.addImm(Imm16);
      } else if (Kind == Mem) {
        // op2=base (frame index or index reg), op3=byte offset. Big-endian:
        // hi byte at base+offHi, lo byte at base+offHi+1, so the addends must
        // be adjacent with LoOff == HiOff+1 and share a base. The 16-bit
        // ADDD/SUBD then reads base+offHi.
        const MachineOperand &LoBase = LoDef->getOperand(2);
        const MachineOperand &HiBase = HiDef->getOperand(2);
        bool SameBase = (LoBase.isFI() && HiBase.isFI() && LoBase.getIndex() == HiBase.getIndex()) || (LoBase.isReg() && HiBase.isReg() && LoBase.getReg() == HiBase.getReg());
        if (!SameBase || !LoDef->getOperand(3).isImm() || !HiDef->getOperand(3).isImm() || LoDef->getOperand(3).getImm() != HiDef->getOperand(3).getImm() + 1) {
          MIB->eraseFromParent();
          continue;
        }
        MIB.add(HiDef->getOperand(2)).addImm(HiDef->getOperand(3).getImm());
      } else { // Reg
        // op2 of each byte op is a byte EXTRACTed from one i16 src2.
        Register LoS2 = LoDef->getOperand(2).getReg();
        Register HiS2 = HiDef->getOperand(2).getReg();
        MachineInstr *LoS2Def = DefOf(LoS2);
        MachineInstr *HiS2Def = DefOf(HiS2);
        if (!LoS2Def || LoS2Def->getOpcode() != MC6809::EXTRACT_LO_i16 || !HiS2Def || HiS2Def->getOpcode() != MC6809::EXTRACT_HI_i16 || LoS2Def->getOperand(1).getReg() != HiS2Def->getOperand(1).getReg() ||
            !SharedOnlyWithChains(LoS2) || !SharedOnlyWithChains(HiS2)) {
          MIB->eraseFromParent();
          continue;
        }
        MIB.addReg(LoS2Def->getOperand(1).getReg());
        // As for the minuend: a shared extract stays for its other reader.
        if (MRI.hasOneNonDBGUse(LoS2))
          ToErase.push_back(LoS2Def);
        if (MRI.hasOneNonDBGUse(HiS2))
          ToErase.push_back(HiS2Def);
      }

      ToErase.push_back(&MI);
      ToErase.push_back(HiDef);
      ToErase.push_back(LoDef);
      for (MachineInstr *D : SrcDefsToErase)
        ToErase.push_back(D);
      Changed = true;
    }
  }

  for (MachineInstr *MI : ToErase)
    MI->eraseFromParent();
  // An extract two folded chains shared was kept by each for the other.
  if (Changed)
    for (MachineBasicBlock &MBB : MF)
      for (MachineInstr &MI : make_early_inc_range(MBB))
        if ((MI.getOpcode() == MC6809::EXTRACT_LO_i16 || MI.getOpcode() == MC6809::EXTRACT_HI_i16) && MI.getOperand(0).getReg().isVirtual() && MRI.use_empty(MI.getOperand(0).getReg()))
          MI.eraseFromParent();

  Changed |= hoistChainMerges(MF);
  Changed |= storeShiftedWords(MF);
  return Changed;
}

char MC6809FoldAddSub16::ID = 0;

INITIALIZE_PASS(MC6809FoldAddSub16, DEBUG_TYPE, "MC6809 fold i16 add/sub byte chains", false, false)

MachineFunctionPass *llvm::createMC6809FoldAddSub16Pass() { return new MC6809FoldAddSub16(); }
