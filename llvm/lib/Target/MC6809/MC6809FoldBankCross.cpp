//===-- MC6809FoldBankCross.cpp - Fold INDEX->ACCUM copies into uses ------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Eliminate the bank-crossing copy a value picks up when it is produced in an
// index register (a pointer, an index computation, a call result returned in X)
// but consumed by an operation modelled in the accumulator bank.
//
//     %d:acc16 = COPY %x:index16      (tfr x,d)
//     Store_i16_Mem %d, %base, off    (std off,base)   -> Store_iPtr_Mem %x, ...   (stx off,base)
//     Compare_i16_Imm cc, %d, #imm    (cmpd #imm)      -> Compare_ptr_Imm cc, %x   (cmpx #imm)
//     Compare_i16_Mem cc, %d, %b, off (cmpd off,b)     -> Compare_ptr_Mem cc, %x   (cmpx off,b)
//     Add_i16_Reg %a, %d              (tfr x,d ...)    -> Add_i16_RegIdx %a, %x    (pshs x; addd ,s++)
//     (and Sub/AND/OR/XOR/carry-chain and Compare _Reg forms: the second
//     source is read from memory after a push either way)
//
// MC6809 has index-register store and compare forms (STX/STY/STU, CMPX/CMPY/
// CMPU), so the copy into D is pure overhead. Folding it pre-register-allocation
// means the value never occupies an accumulator at all — the allocator keeps it
// in one index register across the use, instead of pinning D for a copy that a
// later peephole would only undo locally.
//
// The Compare_i16/Compare_ptr and Store_i16/Store_iPtr pseudo families share an
// identical operand layout (only the value operand's register class differs),
// so the fold just retargets the opcode and the value operand. The
// register-register compare form (Compare_i16_Reg) is deliberately excluded:
// base 6809 has no register-register index compare, so that case stays in the
// accumulator bank. The _Imm and _Mem forms compare against an immediate or a
// memory operand and are a clean, copy-free win.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809FrameLowering.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/DenseSet.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/CodeGen/MachineBlockFrequencyInfo.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/Debug.h"

#define DEBUG_TYPE "mc6809-fold-bank-cross"

using namespace llvm;

static cl::opt<bool> EnableFoldBankCross("mc6809-enable-fold-bank-cross", cl::init(true), cl::Hidden,
                                         cl::desc("Fold an INDEX->ACCUM copy into the store/compare that uses it so "
                                                  "the value stays in an index register (stx/cmpx, no tfr x,d)"));

namespace {

class MC6809FoldBankCross : public MachineFunctionPass {
public:
  static char ID;
  MC6809FoldBankCross() : MachineFunctionPass(ID) { llvm::initializeMC6809FoldBankCrossPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 fold index->accumulator copy into store/compare"; }
  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<MachineLoopInfoWrapperPass>();
    AU.addRequired<MachineBlockFrequencyInfoWrapperPass>();
    MachineFunctionPass::getAnalysisUsage(AU);
  }
};

// For a foldable consumer of an accumulator value, return the index-bank
// opcode it becomes and the operand index that holds the value. Returns
// {0, -1} for anything that must stay in the accumulator.
struct FoldTarget {
  unsigned Opc;
  int ValueOp;
};
} // namespace
static FoldTarget indexConsumer(unsigned Opc) {
  switch (Opc) {
  case MC6809::Store_i16_Mem:
    return {MC6809::Store_iPtr_Mem, 0};
  case MC6809::Store_i16_Sym:
    return {MC6809::Store_iPtr_Sym, 0};
  case MC6809::Compare_i16_Imm:
    return {MC6809::Compare_ptr_Imm, 2};
  case MC6809::Compare_i16_Mem:
    return {MC6809::Compare_ptr_Mem, 2};
  case MC6809::Compare_i16_Sym:
    return {MC6809::Compare_ptr_Sym, 2};
  case MC6809::CompareBranch_i16_Imm:
    return {MC6809::CompareBranch_ptr_Imm, 1};
  case MC6809::CompareBranch_i16_Mem:
    return {MC6809::CompareBranch_ptr_Mem, 1};
  case MC6809::CompareBranch_i16_Sym:
    return {MC6809::CompareBranch_ptr_Sym, 1};
  // The SECOND source of a 16-bit register-register arithmetic, bitwise or
  // compare pseudo may be an index register (the _RegIdx sibling): the
  // 6809 reads that operand from memory after a push either way, so a
  // value that arrived in X or Y stays there instead of being copied into
  // D and evicting the tied operand into an imaginary register.
  case MC6809::Add_i16_Reg:
    return {MC6809::Add_i16_RegIdx, 2};
  case MC6809::Sub_i16_Reg:
    return {MC6809::Sub_i16_RegIdx, 2};
  case MC6809::AddSetCarry_i16_Reg:
    return {MC6809::AddSetCarry_i16_RegIdx, 2};
  case MC6809::SubSetCarry_i16_Reg:
    return {MC6809::SubSetCarry_i16_RegIdx, 2};
  case MC6809::AddSetCarryUse_i16_Reg:
    return {MC6809::AddSetCarryUse_i16_RegIdx, 2};
  case MC6809::SubSetCarryUse_i16_Reg:
    return {MC6809::SubSetCarryUse_i16_RegIdx, 2};
  case MC6809::AddSetOverflow_i16_Reg:
    return {MC6809::AddSetOverflow_i16_RegIdx, 2};
  case MC6809::SubSetOverflow_i16_Reg:
    return {MC6809::SubSetOverflow_i16_RegIdx, 2};
  case MC6809::AddSetOverflowUse_i16_Reg:
    return {MC6809::AddSetOverflowUse_i16_RegIdx, 2};
  case MC6809::SubSetOverflowUse_i16_Reg:
    return {MC6809::SubSetOverflowUse_i16_RegIdx, 2};
  case MC6809::AND_i16_Reg:
    return {MC6809::AND_i16_RegIdx, 2};
  case MC6809::OR_i16_Reg:
    return {MC6809::OR_i16_RegIdx, 2};
  case MC6809::XOR_i16_Reg:
    return {MC6809::XOR_i16_RegIdx, 2};
  case MC6809::Compare_i16_Reg:
    return {MC6809::Compare_i16_RegIdx, 3};
  case MC6809::CompareBranch_i16_Reg:
    return {MC6809::CompareBranch_i16_RegIdx, 2};
  default:
    return {0, -1};
  }
}
namespace {

// ---- Whole-value promotion into the index bank --------------------------
//
// The bank of a 16-bit integer is decided by its type: the accumulator
// bank. That bank has one real register (D); a second live 16-bit value
// lands in an imaginary (direct-page) register and every access stages
// through D. Many such values -- loop counters, lengths, values that are
// only loaded, stored, compared, stepped by a constant and moved -- would
// be just as happy in X or Y: LDX/STX/CMPX/LEAX exist for all of that.
//
// After selection every use of a value is a concrete pseudo, so it is easy
// to see which values touch nothing an index register cannot do: such a
// value (and everything it is copied to and from, or merged with in a phi)
// is re-classed INDEX16 and every instruction on it retargeted to its
// index-register sibling.

static cl::opt<bool> EnableIndexPromotion("mc6809-enable-index-promotion", cl::init(true), cl::Hidden,
                                          cl::desc("Re-class 16-bit accumulator values whose every use has an "
                                                   "index-register form into the index bank"));

static cl::opt<bool> EnableLoopThirdIndex("mc6809-loop-third-index", cl::init(true), cl::Hidden,
                                          cl::desc("Let a loop promote a value into a third index register (U) "
                                                   "where the function can allocate it (6809)"));

static cl::opt<bool> EnablePromoteAcrossLoopEdge("mc6809-promote-across-loop-edge", cl::init(true), cl::Hidden,
                                                 cl::desc("Let a phi on an edge into or out of a loop join a promoted "
                                                          "value to one left in the accumulator bank"));

// The index-bank sibling of an accumulator-bank pseudo for a promoted value
// in operand OpIdx. Returns 0 when the operand may not be promoted; appends
// to Linked the other values that must be promoted along (a phi's inputs
// and result, the other side of a copy, the tied source or result of an
// add-immediate). Rebuild says the instruction's operands change shape.
static constexpr unsigned KeepOpcode = ~0u;
} // namespace

// A phi joins its result to an input along an edge inside one loop. On an
// edge into or out of a loop the two may sit in different banks: phi
// elimination puts the copy between them (a `tfr`) on that edge, where it
// runs once a visit to the loop, and splits an exit edge to keep it out of
// the loop. So a count worked out in the accumulator bank (`n = end - p`)
// may still be stepped in an index register in the loop that follows.
//
// Only where the loop is short of accumulator registers: one for its byte
// work, one for each 16-bit value it carries in the accumulator bank, more
// than D (and W on the 6309) hold. A byte the loop only reads is byte work
// as much as one it makes: it is set up before the loop and held in A or B
// all the way round (the byte a search compares against). Otherwise the value is as well kept
// where it is, and the copy and an index register saved round the function
// are paid for nothing (`memrchr` on the 6309: its count in W, beside the
// byte in B).
static unsigned indexSibling(const MachineInstr &MI, unsigned OpIdx, const MachineRegisterInfo &MRI, SmallVectorImpl<Register> &Linked, bool &Rebuild, const MachineLoopInfo *MLI, const SmallPtrSetImpl<const MachineLoop *> *ShortLoops) {
  Rebuild = false;
  unsigned Opc = MI.getOpcode();
  switch (Opc) {
  // Phis and copies keep their opcode (PHI's opcode number is 0, so a
  // sentinel stands for "unchanged").
  case TargetOpcode::PHI: {
    // Only the side within the loop may leave the other behind: the result
    // of a phi on the way in, an input on the way out. A value outside the
    // loop promoted alone would cost the loop a copy each pass.
    auto Within = [](const MachineLoop *A, const MachineLoop *B) { return A && A != B && (!B || B->contains(A)); };
    auto LoopOf = [&](const MachineBasicBlock *MBB) { return MLI ? MLI->getLoopFor(MBB) : nullptr; };
    const MachineLoop *PhiLoop = LoopOf(MI.getParent());
    auto Crosses = [&](const MachineLoop *Inner, const MachineLoop *Outer) { return EnablePromoteAcrossLoopEdge && Within(Inner, Outer) && ShortLoops && ShortLoops->count(Inner); };
    if (OpIdx == 0) {
      for (unsigned I = 1; I < MI.getNumOperands(); I += 2)
        if (!Crosses(PhiLoop, LoopOf(MI.getOperand(I + 1).getMBB())))
          Linked.push_back(MI.getOperand(I).getReg());
    } else {
      // An edge out of a loop may have a block of its own already (one that
      // works out what is wanted of a stepped pointer after the loop, say):
      // the copy goes there, outside the loop the value was made in, as it
      // would on an edge split for it.
      const MachineBasicBlock *From = MI.getOperand(OpIdx + 1).getMBB();
      const MachineInstr *Def = MRI.getVRegDef(MI.getOperand(OpIdx).getReg());
      const MachineLoop *DefLoop = Def ? LoopOf(Def->getParent()) : nullptr;
      const bool LeftLoop = DefLoop && !DefLoop->contains(From) && Crosses(DefLoop, PhiLoop);
      if (!LeftLoop && !Crosses(LoopOf(From), PhiLoop))
        Linked.push_back(MI.getOperand(0).getReg());
    }
    return KeepOpcode;
  }
  case TargetOpcode::COPY: {
    Register Other = MI.getOperand(OpIdx == 0 ? 1 : 0).getReg();
    if (Other.isPhysical())
      return (Other == MC6809::IX || Other == MC6809::IY) ? KeepOpcode : 0;
    const TargetRegisterClass *RC = MRI.getRegClassOrNull(Other);
    if (RC && MC6809::INDEX16RegClass.hasSubClassEq(RC))
      return KeepOpcode;
    Linked.push_back(Other);
    return KeepOpcode;
  }
  case MC6809::Load_i16_Imm:
    return OpIdx == 0 ? MC6809::Load_iPtr_Imm : 0;
  case MC6809::Load_i16_Mem:
    return OpIdx == 0 ? MC6809::Load_iPtr_Mem : 0;
  case MC6809::Load_i16_MemIndirect:
    return OpIdx == 0 ? MC6809::Load_iPtr_MemIndirect : 0;
  case MC6809::Load_i16_Sym:
    return OpIdx == 0 ? MC6809::Load_iPtr_Sym : 0;
  case MC6809::Store_i16_Mem:
    return OpIdx == 0 ? MC6809::Store_iPtr_Mem : 0;
  case MC6809::Store_i16_Sym:
    return OpIdx == 0 ? MC6809::Store_iPtr_Sym : 0;
  case MC6809::Compare_i16_Imm:
    return OpIdx == 2 ? MC6809::Compare_ptr_Imm : 0;
  case MC6809::Compare_i16_Mem:
    return OpIdx == 2 ? MC6809::Compare_ptr_Mem : 0;
  case MC6809::Compare_i16_Sym:
    return OpIdx == 2 ? MC6809::Compare_ptr_Sym : 0;
  case MC6809::CompareBranch_i16_Imm:
    return OpIdx == 1 ? MC6809::CompareBranch_ptr_Imm : 0;
  case MC6809::CompareBranch_i16_Mem:
    return OpIdx == 1 ? MC6809::CompareBranch_ptr_Mem : 0;
  case MC6809::CompareBranch_i16_Sym:
    return OpIdx == 1 ? MC6809::CompareBranch_ptr_Sym : 0;
  case MC6809::Test_i16_Reg:
    Rebuild = true;
    return OpIdx == 2 ? MC6809::Compare_ptr_Imm : 0;
  case MC6809::TestBranch_i16_Reg:
    Rebuild = true;
    return OpIdx == 1 ? MC6809::CompareBranch_ptr_Imm : 0;
  case MC6809::Add_i16_Imm:
  case MC6809::Sub_i16_Imm:
    // Result and tied source go together; the pair becomes a LEA.
    if (OpIdx > 1)
      return 0;
    Linked.push_back(MI.getOperand(OpIdx == 0 ? 1 : 0).getReg());
    Rebuild = true;
    return MC6809::LEAPtrAdd_Imm;
  default: {
    // The second source of a two-source arithmetic/bitwise/compare pseudo
    // (its _RegIdx sibling).
    FoldTarget FT = indexConsumer(Opc);
    if (FT.Opc && FT.ValueOp == int(OpIdx) && Opc != MC6809::Store_i16_Mem && Opc != MC6809::Store_i16_Sym)
      return FT.Opc;
    return 0;
  }
  }
}

static bool promoteToIndexBank(MachineFunction &MF, const MachineLoopInfo &MLI, const MachineBlockFrequencyInfo &MBFI) {
  if (!EnableIndexPromotion)
    return false;
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();

  // The 16-bit accumulator registers: D, and W on the 6309.
  unsigned AccRegs;
  {
    const BitVector Reserved = MF.getSubtarget().getRegisterInfo()->getReservedRegs(MF);
    AccRegs = !Reserved.test(MC6809::AD);
    if (MF.getSubtarget<MC6809Subtarget>().has6309() && !Reserved.test(MC6809::AW))
      ++AccRegs;
  }
  // Loops short of accumulator registers (see indexSibling).
  SmallPtrSet<const MachineLoop *, 8> ShortLoops;
  {
    for (const MachineLoop *L : MLI.getLoopsInPreorder()) {
      unsigned Carried = 0;
      for (const MachineInstr &Phi : L->getHeader()->phis())
        if (const TargetRegisterClass *RC = MRI.getRegClassOrNull(Phi.getOperand(0).getReg()))
          if (MC6809::ACC16RegClass.hasSubClassEq(RC))
            ++Carried;
      bool Bytes = false;
      for (const MachineBasicBlock *MBB : L->getBlocks())
        for (const MachineInstr &MI : instructionsWithoutDebug(MBB->begin(), MBB->end()))
          for (const MachineOperand &MO : MI.operands())
            if (MO.isReg() && MO.getReg().isVirtual())
              if (const TargetRegisterClass *RC = MRI.getRegClassOrNull(MO.getReg()))
                Bytes |= MC6809::ACC8RegClass.hasSubClassEq(RC);
      if (Carried + Bytes > AccRegs)
        ShortLoops.insert(L);
    }
  }
  // Candidates: 16-bit accumulator-class virtual registers used whole.
  DenseSet<Register> Cand;
  for (unsigned I = 0, E = MRI.getNumVirtRegs(); I != E; ++I) {
    Register R = Register::index2VirtReg(I);
    if (MRI.reg_nodbg_empty(R))
      continue;
    const TargetRegisterClass *RC = MRI.getRegClassOrNull(R);
    if (!RC || !MC6809::ACC16RegClass.hasSubClassEq(RC))
      continue;
    bool Ok = true;
    for (const MachineOperand &MO : MRI.reg_nodbg_operands(R))
      if (MO.getSubReg()) {
        Ok = false;
        break;
      }
    if (Ok)
      Cand.insert(R);
  }
  // Whether the instruction of MO can take the candidate it names in an
  // index register: it has an index sibling for that operand, and every
  // value the sibling ties to it is an index value or a candidate.
  auto Follows = [&](const MachineOperand &MO) {
    const MachineInstr &MI = *MO.getParent();
    SmallVector<Register, 4> Linked;
    bool Rebuild;
    if (!indexSibling(MI, MO.getOperandNo(), MRI, Linked, Rebuild, &MLI, &ShortLoops)) {
      LLVM_DEBUG(dbgs() << "promote: " << printReg(MO.getReg()) << " has no index form in " << MI);
      return false;
    }
    for (Register L : Linked) {
      if (L == MO.getReg() || !L.isVirtual())
        continue;
      const TargetRegisterClass *LRC = MRI.getRegClassOrNull(L);
      if (LRC && MC6809::INDEX16RegClass.hasSubClassEq(LRC))
        continue;
      if (!Cand.count(L)) {
        LLVM_DEBUG(dbgs() << "promote: " << printReg(MO.getReg()) << " linked to non-candidate " << printReg(L) << " in " << MI);
        return false;
      }
    }
    return true;
  };
  // Fixed point: drop any candidate one of whose instructions cannot follow
  // it into the index bank.
  auto DropToFixedPoint = [&]() {
    bool Shrunk = true;
    while (Shrunk) {
      Shrunk = false;
      for (Register R : SmallVector<Register, 32>(Cand.begin(), Cand.end()))
        if (any_of(MRI.reg_nodbg_operands(R), [&](const MachineOperand &MO) { return !Follows(MO); })) {
          Cand.erase(R);
          Shrunk = true;
        }
    }
  };
  DropToFixedPoint();
  if (Cand.empty())
    return false;

  // Two index registers: a loop that already keeps two index values busy
  // has no room for a promoted one, and a spilled index counter is worse
  // than an imaginary accumulator one. Count, per loop, the index-class
  // values and candidates referenced inside it; where that exceeds two,
  // the candidates of that loop stay in the accumulator bank (and drag
  // their linked values along through the fixed point below).
  //
  // A loop may count U as a third where the function can allocate it (U is
  // reserved as the frame pointer, and on OS-9): the save of a third
  // callee-saved register is paid once a call, where an accumulator value
  // staged through the direct page pays on every pass, with D saved round
  // it when D holds the loop's bytes (`timingsafe_memcmp`'s count beside
  // its two pointers), and so may each of its blocks. A block outside any
  // loop stays at two: there a third value is not paid for again and again.
  // Not on the 6309, whose W is a second accumulator register: a count kept
  // there costs nothing, and taking it into the index bank only crowds X,
  // Y and U.
  const BitVector Reserved = MF.getSubtarget().getRegisterInfo()->getReservedRegs(MF);
  unsigned LoopIndexRegs = 0;
  if (EnableLoopThirdIndex && !MF.getSubtarget<MC6809Subtarget>().has6309())
    for (MCPhysReg R : MC6809::INDEX16RegClass)
      if (!Reserved.test(R))
        ++LoopIndexRegs;
  const unsigned IndexRegs = 2;
  // Union-find over the function's values: a phi and its inputs, a copy's
  // two sides and a tied source that dies at its instruction (a stepped
  // pointer) are one value for register purposes.
  DenseMap<Register, Register> Parent;
  auto Find = [&](Register R) {
    Register Root = R;
    while (Parent.count(Root) && Parent[Root] != Root)
      Root = Parent[Root];
    while (Parent.count(R) && Parent[R] != Root) {
      Register N = Parent[R];
      Parent[R] = Root;
      R = N;
    }
    return Root;
  };
  auto Union = [&](Register A, Register B) {
    if (!Parent.count(A))
      Parent[A] = A;
    if (!Parent.count(B))
      Parent[B] = B;
    Register RA = Find(A), RB = Find(B);
    if (RA != RB)
      Parent[RA] = RB;
  };
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB) {
      if (MI.isPHI()) {
        // Inputs defined in one and the same block are live at once (a
        // lowered select): they cannot share a register, so they are not
        // one value here even though the phi joins them.
        // One input arriving from several predecessors is one value.
        SmallDenseSet<MachineBasicBlock *, 4> DefBlocks;
        SmallDenseSet<Register, 4> Seen;
        bool Clash = false;
        for (unsigned I = 1; I < MI.getNumOperands(); I += 2) {
          Register In = MI.getOperand(I).getReg();
          if (!In.isVirtual() || !Seen.insert(In).second)
            continue;
          if (MachineInstr *Def = MRI.getVRegDef(In))
            if (!DefBlocks.insert(Def->getParent()).second)
              Clash = true;
        }
        if (!Clash)
          for (unsigned I = 1; I < MI.getNumOperands(); I += 2)
            if (MI.getOperand(I).getReg().isVirtual())
              Union(MI.getOperand(0).getReg(), MI.getOperand(I).getReg());
        continue;
      }
      if (MI.isCopy() && MI.getOperand(0).getReg().isVirtual() && MI.getOperand(1).getReg().isVirtual()) {
        Union(MI.getOperand(0).getReg(), MI.getOperand(1).getReg());
        continue;
      }
      for (unsigned I = 0; I < MI.getNumOperands(); ++I) {
        const MachineOperand &MO = MI.getOperand(I);
        unsigned Tied;
        if (MO.isReg() && MO.isDef() && MO.getReg().isVirtual() && MI.isRegTiedToUseOperand(I, &Tied) && MI.getOperand(Tied).getReg().isVirtual() && MRI.hasOneNonDBGUse(MI.getOperand(Tied).getReg()))
          Union(MO.getReg(), MI.getOperand(Tied).getReg());
      }
    }
  // What each group of candidates is worth to the function.
  DenseMap<Register, double> GroupWeight;
  for (MachineBasicBlock &MBB : MF) {
    const double Freq = MBFI.getBlockFreqRelativeToEntryBlock(&MBB);
    for (MachineInstr &MI : MBB)
      if (!MI.isPHI() && !MI.isDebugInstr())
        for (const MachineOperand &MO : MI.operands())
          if (MO.isReg() && MO.getReg().isVirtual() && Cand.count(MO.getReg()))
            GroupWeight[Find(MO.getReg())] += Freq;
  }
  // Regions to budget: every loop (its counter competes with the loop's
  // pointers for the whole trip) and every block (a straight-line stretch
  // holding three 16-bit values at once cannot keep them all in X and Y).
  //
  // A candidate group used inside a loop is budgeted by that loop: a block
  // outside it (the entry, setting up a count beside two pointers) does
  // not count it again.
  const unsigned LoopBudget = std::max(IndexRegs, LoopIndexRegs);
  DenseSet<Register> LoopCandRoots;
  for (MachineBasicBlock &MBB : MF)
    if (MLI.getLoopFor(&MBB))
      for (MachineInstr &MI : instructionsWithoutDebug(MBB.begin(), MBB.end()))
        for (const MachineOperand &MO : MI.operands())
          if (MO.isReg() && MO.getReg().isVirtual() && Cand.count(MO.getReg()))
            LoopCandRoots.insert(Find(MO.getReg()));
  // Whether R is live into Header: from each use, up through the
  // predecessors to its definition (the function is still in SSA form).
  auto LiveInto = [&](Register R, const MachineBasicBlock *Header) {
    const MachineInstr *Def = MRI.getUniqueVRegDef(R);
    if (!Def)
      return false;
    const MachineBasicBlock *DefMBB = Def->getParent();
    SmallPtrSet<const MachineBasicBlock *, 16> LiveIn;
    SmallVector<const MachineBasicBlock *, 16> Work;
    auto MarkLiveOut = [&](const MachineBasicBlock *B) {
      if (B != DefMBB && LiveIn.insert(B).second)
        Work.push_back(B);
    };
    for (const MachineOperand &MO : MRI.use_nodbg_operands(R)) {
      const MachineInstr &UseMI = *MO.getParent();
      if (UseMI.isPHI())
        MarkLiveOut(UseMI.getOperand(MO.getOperandNo() + 1).getMBB());
      else
        MarkLiveOut(UseMI.getParent());
    }
    while (!Work.empty()) {
      const MachineBasicBlock *B = Work.pop_back_val();
      if (B == Header)
        return true;
      for (const MachineBasicBlock *P : B->predecessors())
        MarkLiveOut(P);
    }
    return false;
  };
  struct Region {
    SmallVector<MachineBasicBlock *, 8> Blocks;
    unsigned Budget;
    bool InLoop;
    const MachineLoop *Loop;
  };
  SmallVector<Region, 16> Regions;
  // A loop's own blocks: a loop within it is a region of its own, and
  // what is live across that inner loop is budgeted there.
  for (MachineLoop *L : MLI.getLoopsInPreorder()) {
    SmallVector<MachineBasicBlock *, 8> Own;
    for (MachineBasicBlock *MBB : L->getBlocks())
      if (MLI.getLoopFor(MBB) == L)
        Own.push_back(MBB);
    Regions.push_back({Own, LoopBudget, true, L});
  }
  for (MachineBasicBlock &MBB : MF) {
    bool InLoop = MLI.getLoopFor(&MBB);
    Regions.push_back({{&MBB}, InLoop ? LoopBudget : IndexRegs, InLoop, nullptr});
  }
  // An index value carried through a loop without being used in it, to be
  // used in another loop, holds its register all the same: it weighs as
  // much as the loop's own values, and the allocator spills one of those
  // instead (`ref_move`: a count kept for its second loop cost the first
  // loop a reloaded pointer each pass). Where a loop would take a third
  // index register, such values count against it. One only kept for after
  // the loop is spilled round it, once; so is one used only by loops
  // around it, once a pass of theirs (`__findenv`: the walk over the
  // environment's pointers, beside strncmp's count within it), and one
  // used by a loop beside a loop around it, once round that. The other
  // loop is one beside this one, under the same parent loop, or a loop
  // within such a one.
  auto InSiblingLoop = [&](const MachineInstr &U, const MachineLoop *L) {
    const MachineLoop *M = MLI.getLoopFor(U.getParent());
    while (M && M->getParentLoop() != L->getParentLoop())
      M = M->getParentLoop();
    return M && M != L;
  };
  SmallVector<Register, 32> IndexVals;
  if (LoopBudget > IndexRegs)
    for (unsigned I = 0, E = MRI.getNumVirtRegs(); I != E; ++I) {
      Register R = Register::index2VirtReg(I);
      if (MRI.reg_nodbg_empty(R))
        continue;
      const TargetRegisterClass *RC = MRI.getRegClassOrNull(R);
      if (!Cand.count(R) && !(RC && MC6809::INDEX16RegClass.hasSubClassEq(RC)))
        continue;
      if (any_of(MRI.use_nodbg_instructions(R), [&](const MachineInstr &U) { return MLI.getLoopFor(U.getParent()); }))
        IndexVals.push_back(R);
    }
  for (auto &[Blocks, Budget, InLoop, Loop] : Regions) {
    DenseSet<Register> IndexRoots, CandRoots, InRegion;
    // C++17 lets no lambda capture a structured binding: a copy for them.
    const MachineLoop *L = Loop;
    if (Loop && Budget > IndexRegs)
      for (Register R : IndexVals)
        if (none_of(MRI.use_nodbg_instructions(R), [&](const MachineInstr &U) { return L->contains(U.getParent()); }) && any_of(MRI.use_nodbg_instructions(R), [&](const MachineInstr &U) { return InSiblingLoop(U, L); }) &&
            LiveInto(R, Loop->getHeader())) {
          if (Cand.count(R)) {
            InRegion.insert(R);
            CandRoots.insert(Find(R));
          } else {
            IndexRoots.insert(Find(R));
          }
        }
    for (MachineBasicBlock *MBB : Blocks)
      for (MachineInstr &MI : instructionsWithoutDebug(MBB->begin(), MBB->end()))
        for (const MachineOperand &MO : MI.operands()) {
          if (!MO.isReg() || !MO.getReg().isVirtual())
            continue;
          Register R = MO.getReg();
          if (Cand.count(R)) {
            if (!InLoop && LoopCandRoots.count(Find(R)))
              continue;
            InRegion.insert(R);
            CandRoots.insert(Find(R));
            continue;
          }
          const TargetRegisterClass *RC = MRI.getRegClassOrNull(R);
          if (RC && MC6809::INDEX16RegClass.hasSubClassEq(RC))
            IndexRoots.insert(Find(R));
        }
    if (InRegion.empty())
      continue;
    // A candidate group already merged with an index value (copied from a
    // pointer) costs nothing extra.
    auto Extra = [&]() { return count_if(CandRoots, [&](Register R) { return !IndexRoots.count(R); }); };
    // Over the budget, the group the function uses least gives way, and
    // what is tied to it follows; then the next, until the rest fit. The
    // measure is the one the allocator will choose by among those left:
    // uses and definitions, by how often their blocks run.
    //
    // Outside a loop, where the accumulator bank has a register for every
    // group (D and W on the 6309), none is promoted to make room: the index
    // register it took would be one the function must save and restore.
    const bool AccHoldsAll = !InLoop && IndexRoots.size() + Extra() > Budget && Extra() <= AccRegs;
    while (Extra() && (AccHoldsAll || IndexRoots.size() + Extra() > Budget)) {
      Register Least;
      for (Register R : CandRoots)
        if (!IndexRoots.count(R) && (!Least || std::pair(GroupWeight.lookup(R), R.id()) < std::pair(GroupWeight.lookup(Least), Least.id())))
          Least = R;
      LLVM_DEBUG({
        dbgs() << "promote: region ";
        if (Loop)
          dbgs() << "loop " << printMBBReference(*Loop->getHeader()) << " depth " << Loop->getLoopDepth();
        else
          dbgs() << printMBBReference(*Blocks.front());
        dbgs() << " in " << MF.getName() << " with " << IndexRoots.size() << " index values and " << Extra() << " candidate groups -- keeping the group of " << printReg(Least) << " (weight " << GroupWeight.lookup(Least) << ") in the accumulator\n";
      });
      for (Register R : InRegion)
        if (Find(R) == Least)
          Cand.erase(R);
      DropToFixedPoint();
      CandRoots.clear();
      for (Register R : SmallVector<Register, 16>(InRegion.begin(), InRegion.end())) {
        if (Cand.count(R))
          CandRoots.insert(Find(R));
        else
          InRegion.erase(R);
      }
    }
  }
  if (Cand.empty())
    return false;

  // Apply: re-class, then retarget every instruction on a promoted value
  // (each instruction once; phis and copies need no new opcode).
  for (Register R : Cand)
    MRI.setRegClass(R, &MC6809::INDEX16RegClass);

  // A phi on the way out of a loop whose inputs are all in the index bank
  // now, its result left in the accumulator bank: phi elimination would put
  // the crossing copy in each predecessor, inside the loop, wherever it
  // cannot split the edge -- a copy each pass, and a register held for it
  // through the loop. Join the inputs in the index bank instead, and cross
  // once, at the top of the exit block.
  //
  // Found by walking the function, so that they are taken in its own order:
  // each one handled is given a new register, and a set of them keyed by
  // address would hand the numbers out in whatever order the heap gave,
  // which differs from one run of the compiler to the next and decides
  // the allocator's ties.
  SmallVector<MachineInstr *, 8> ExitPhis;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &Phi : MBB.phis()) {
      if (Cand.count(Phi.getOperand(0).getReg()))
        continue;
      for (unsigned I = 1; I < Phi.getNumOperands(); I += 2)
        if (Cand.count(Phi.getOperand(I).getReg())) {
          ExitPhis.push_back(&Phi);
          break;
        }
    }
  for (MachineInstr *Phi : ExitPhis) {
    bool AllIndex = true;
    for (unsigned I = 1; I < Phi->getNumOperands(); I += 2)
      AllIndex &= MRI.getRegClass(Phi->getOperand(I).getReg()) == &MC6809::INDEX16RegClass;
    if (!AllIndex)
      continue;
    MachineBasicBlock &MBB = *Phi->getParent();
    Register Old = Phi->getOperand(0).getReg();
    Register New = MRI.createVirtualRegister(&MC6809::INDEX16RegClass);
    Phi->getOperand(0).setReg(New);
    BuildMI(MBB, MBB.getFirstNonPHI(), Phi->getDebugLoc(), TII.get(TargetOpcode::COPY), Old).addReg(New);
  }
  SmallPtrSet<MachineInstr *, 32> Done;
  SmallVector<MachineInstr *, 32> Work;
  for (Register R : Cand)
    for (MachineInstr &MI : MRI.reg_nodbg_instructions(R))
      if (Done.insert(&MI).second)
        Work.push_back(&MI);
  for (MachineInstr *MIP : Work) {
    MachineInstr &MI = *MIP;
    unsigned Opc = MI.getOpcode();
    if (Opc == TargetOpcode::PHI || Opc == TargetOpcode::COPY)
      continue;
    unsigned OpIdx = ~0u;
    for (unsigned I = 0; I < MI.getNumOperands(); ++I)
      if (MI.getOperand(I).isReg() && Cand.count(MI.getOperand(I).getReg())) {
        OpIdx = I;
        break;
      }
    SmallVector<Register, 4> Linked;
    bool Rebuild;
    unsigned NewOpc = indexSibling(MI, OpIdx, MRI, Linked, Rebuild, &MLI, &ShortLoops);
    assert(NewOpc && "promoted value in an instruction without a sibling");
    if (!Rebuild) {
      MI.setDesc(TII.get(NewOpc));
      continue;
    }
    MachineBasicBlock &MBB = *MI.getParent();
    const DebugLoc &DL = MI.getDebugLoc();
    if (Opc == MC6809::Add_i16_Imm || Opc == MC6809::Sub_i16_Imm) {
      int64_t Imm = MI.getOperand(2).getImm();
      if (Opc == MC6809::Sub_i16_Imm)
        Imm = -Imm;
      Imm = (int16_t)Imm;
      BuildMI(MBB, MI, DL, TII.get(MC6809::LEAPtrAdd_Imm), MI.getOperand(0).getReg()).addReg(MI.getOperand(1).getReg()).addImm(Imm);
    } else if (Opc == MC6809::Test_i16_Reg) {
      BuildMI(MBB, MI, DL, TII.get(MC6809::Compare_ptr_Imm), MI.getOperand(0).getReg()).add(MI.getOperand(1)).add(MI.getOperand(2)).addImm(0);
    } else if (Opc == MC6809::TestBranch_i16_Reg) {
      BuildMI(MBB, MI, DL, TII.get(MC6809::CompareBranch_ptr_Imm)).add(MI.getOperand(0)).add(MI.getOperand(1)).addImm(0).add(MI.getOperand(2));
    } else {
      llvm_unreachable("unexpected rebuild");
    }
    MI.eraseFromParent();
  }
  return true;
}

bool MC6809FoldBankCross::runOnMachineFunction(MachineFunction &MF) {
  if (!EnableFoldBankCross)
    return false;
  // Keeping a value in an index register is no gain where there is one of
  // them: MC6809OneIndexRegister hands such values the other way.
  if (static_cast<const MC6809FrameLowering &>(*MF.getSubtarget().getFrameLowering()).hasOneIndexRegister(MF))
    return false;

  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  bool Changed = promoteToIndexBank(MF, getAnalysis<MachineLoopInfoWrapperPass>().getLI(), getAnalysis<MachineBlockFrequencyInfoWrapperPass>().getMBFI());

  // Collect the INDEX->ACCUM copies first; rewriting erases them.
  SmallVector<MachineInstr *, 8> Copies;
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB) {
      if (!MI.isCopy())
        continue;
      Register Dst = MI.getOperand(0).getReg();
      Register Src = MI.getOperand(1).getReg();
      if (!Dst.isVirtual())
        continue;
      const TargetRegisterClass *DstRC = MRI.getRegClassOrNull(Dst);
      if (!DstRC || !MC6809::ACC16RegClass.hasSubClassEq(DstRC))
        continue;
      // The source is an index-bank virtual register, or one of the index
      // registers themselves (an incoming argument in X, a call result).
      if (Src.isVirtual()) {
        const TargetRegisterClass *SrcRC = MRI.getRegClassOrNull(Src);
        if (SrcRC && MC6809::INDEX16RegClass.hasSubClassEq(SrcRC))
          Copies.push_back(&MI);
      } else if (Src == MC6809::IX || Src == MC6809::IY) {
        Copies.push_back(&MI);
      }
    }
  for (MachineInstr *Copy : Copies) {
    Register AccReg = Copy->getOperand(0).getReg();
    Register IdxReg = Copy->getOperand(1).getReg();
    // A physical index source gets its own index-bank virtual register,
    // copied right where the accumulator copy was (the physical register is
    // known to hold the value there and nowhere else).
    if (IdxReg.isPhysical()) {
      bool AnyConsumer = false;
      for (MachineInstr &Use : MRI.use_nodbg_instructions(AccReg)) {
        FoldTarget FT = indexConsumer(Use.getOpcode());
        if (FT.Opc && Use.getOperand(FT.ValueOp).isReg() && Use.getOperand(FT.ValueOp).getReg() == AccReg)
          AnyConsumer = true;
      }
      if (!AnyConsumer)
        continue;
      Register NewIdx = MRI.createVirtualRegister(&MC6809::INDEX16RegClass);
      BuildMI(*Copy->getParent(), std::next(Copy->getIterator()), Copy->getDebugLoc(), TII.get(TargetOpcode::COPY), NewIdx).addReg(IdxReg);
      IdxReg = NewIdx;
    }

    // Retarget each store/compare that uses the accumulator value to read the
    // index register directly. Other uses keep the copy alive.
    for (MachineInstr &Use : llvm::make_early_inc_range(MRI.use_nodbg_instructions(AccReg))) {
      FoldTarget FT = indexConsumer(Use.getOpcode());
      if (!FT.Opc)
        continue;
      MachineOperand &ValMO = Use.getOperand(FT.ValueOp);
      if (!ValMO.isReg() || ValMO.getReg() != AccReg)
        continue;
      Use.setDesc(TII.get(FT.Opc));
      ValMO.setReg(IdxReg);
      Changed = true;
    }

    if (MRI.use_nodbg_empty(AccReg))
      Copy->eraseFromParent();
  }
  return Changed;
}

char MC6809FoldBankCross::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809FoldBankCross, DEBUG_TYPE, "MC6809 fold index->accumulator copy into store/compare", false, false)
INITIALIZE_PASS_DEPENDENCY(MachineLoopInfoWrapperPass)
INITIALIZE_PASS_DEPENDENCY(MachineBlockFrequencyInfoWrapperPass)
INITIALIZE_PASS_END(MC6809FoldBankCross, DEBUG_TYPE, "MC6809 fold index->accumulator copy into store/compare", false, false)

MachineFunctionPass *llvm::createMC6809FoldBankCrossPass() { return new MC6809FoldBankCross(); }
