//===-- MC6809CopyOpt.cpp - MC6809 Copy Optimization ----------------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Post-RA copy optimization for MC6809.
//
// This pass runs after register allocation but before PostRAScavenging.
// It eliminates redundant COPY instructions that survive the standard
// MachineCopyPropagation pass — specifically:
//
//   1. Identity copies: $D = COPY $D → deleted
//   2. Dead copies: COPY whose destination is immediately overwritten
//      before any read → deleted
//   3. Copy-of-copy chains where the intermediate register is dead:
//      $X = COPY $D; $Y = COPY $X (X dead) → $Y = COPY $D
//
// The standard MachineCopyPropagation handles these generically, but may
// miss MC6809-specific cases involving the imaginary registers
// (RS0..RS3), which are pseudo physregs the generic pass doesn't always
// track.
//
//===----------------------------------------------------------------------===//

#include "MC6809CopyOpt.h"

#include "MC6809.h"
#include "MC6809InstrCost.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/DenseSet.h"
#include "llvm/ADT/PostOrderIterator.h"
#include "llvm/ADT/STLExtras.h"
#include "llvm/CodeGen/LivePhysRegs.h"
#include "llvm/CodeGen/MachineMemOperand.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "llvm/Support/CommandLine.h"

#define DEBUG_TYPE "mc6809-copy-opt"

using namespace llvm;

namespace {

class MC6809CopyOpt : public MachineFunctionPass {
public:
  static char ID;

  MC6809CopyOpt() : MachineFunctionPass(ID) { llvm::initializeMC6809CopyOptPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;
};

} // namespace

template <typename AcceptDefT> static bool findReachingDefs(MachineInstr &MI, SmallVectorImpl<MachineInstr *> &DefMIs, const AcceptDefT &AcceptDef) {
  assert(MI.isCopy());
  const TargetRegisterInfo &TRI = *MI.getMF()->getSubtarget().getRegisterInfo();

  Register Src = MI.getOperand(1).getReg();

  struct Entry {
    MachineBasicBlock &MBB;
    MachineBasicBlock::reverse_iterator I;
  };

  SmallVector<Entry> WorkList = {{*MI.getParent(), MachineBasicBlock::reverse_iterator(MI.getIterator())}};
  DenseSet<const MachineBasicBlock *> Seen;
  while (!WorkList.empty()) {
    Entry E = WorkList.back();
    WorkList.pop_back();
    if (Seen.contains(&E.MBB))
      continue;

    // Don't count the start MBB as seen until it's been seen as a predecessor.
    if (E.I == E.MBB.rbegin())
      Seen.insert(&E.MBB);

    bool Found = false;
    for (MachineInstr &DefMI : make_range(E.I, E.MBB.rend())) {
      if (!DefMI.modifiesRegister(Src, &TRI))
        continue;

      if (!AcceptDef(DefMI))
        return false;

      Found = true;
      DefMIs.push_back(&DefMI);
      break;
    }
    if (!Found) {
      // The register must have been live-in.
      if (E.MBB.isEntryBlock())
        return false;
      for (MachineBasicBlock *MBB : E.MBB.predecessors())
        WorkList.push_back({*MBB, MBB->rbegin()});
    }
  }
  return true;
}

static cl::opt<bool> EnableCommuteLoadedByteOps("mc6809-commute-loaded-byte-ops", cl::init(true), cl::Hidden, cl::desc("Do a byte operation on a just-loaded byte in the other accumulator (6809)"));

// The memory form of a commutative byte operation on A and B.
static unsigned commutedMemForm(unsigned Opc) {
  switch (Opc) {
  case MC6809::Add_i8_Reg:
  case MC6809::Add_i8_RegA:
    return MC6809::Add_i8_Mem;
  case MC6809::AddSetCarry_i8_Reg:
  case MC6809::AddSetCarry_i8_RegA:
    return MC6809::AddSetCarry_i8_Mem;
  case MC6809::AddSetOverflow_i8_Reg:
  case MC6809::AddSetOverflow_i8_RegA:
    return MC6809::AddSetOverflow_i8_Mem;
  case MC6809::AddSetCarryUse_i8_Reg:
  case MC6809::AddSetCarryUse_i8_RegA:
    return MC6809::AddSetCarryUse_i8_Mem;
  case MC6809::AddSetOverflowUse_i8_Reg:
  case MC6809::AddSetOverflowUse_i8_RegA:
    return MC6809::AddSetOverflowUse_i8_Mem;
  case MC6809::AND_i8_Reg:
    return MC6809::AND_i8_Mem;
  case MC6809::OR_i8_Reg:
    return MC6809::OR_i8_Mem;
  case MC6809::XOR_i8_Reg:
    return MC6809::XOR_i8_Mem;
  default:
    return 0;
  }
}

// A byte loaded into one accumulator and at once combined with the other,
// which dies there:
//
//     R1 = Load_i8_Mem m ; R1 = OP R1, R2
//
// has no register-to-register form on the 6809: it is `ldb m ; pshs a ;
// orb ,s+`. The operation commutes, so the other register can take the
// byte from memory itself, and the result move across:
//
//     R2 = OP_Mem R2, m ; R1 = COPY R2        (`ora m ; tfr a,b`)
//
// or, where the result is only stored, be stored from R2 (`ora m ; sta`),
// or, where it is next copied back to R2, be left there (`ora m`).
// Where R2 lives on, it is copied across first instead:
//
//     R1 = COPY R2 ; R1 = OP_Mem R1, m        (`tfr b,a ; ora m`)
static bool commuteLoadedByteOps(MachineBasicBlock &MBB, const TargetInstrInfo &TII, const TargetRegisterInfo &TRI) {
  struct Cand {
    MachineInstr *Ld, *Op, *Store, *CopyBack;
    Register R1, R2;
    unsigned MemOpc;
  };
  SmallVector<Cand, 8> Cands;
  auto NextReal = [](MachineInstr *MI) {
    MI = MI->getNextNode();
    while (MI && MI->isDebugInstr())
      MI = MI->getNextNode();
    return MI;
  };
  for (MachineInstr &Ld : MBB) {
    if (Ld.getOpcode() != MC6809::Load_i8_Mem || !Ld.hasOneMemOperand())
      continue;
    Register R1 = Ld.getOperand(0).getReg();
    if (R1 != MC6809::AA && R1 != MC6809::AB)
      continue;
    MachineInstr *Op = NextReal(&Ld);
    if (!Op)
      continue;
    unsigned MemOpc = commutedMemForm(Op->getOpcode());
    if (!MemOpc || Op->getOperand(0).getReg() != R1 || Op->getOperand(1).getReg() != R1 || !Op->getOperand(2).isReg())
      continue;
    Register R2 = Op->getOperand(2).getReg();
    if ((R2 != MC6809::AA && R2 != MC6809::AB) || R2 == R1)
      continue;
    MachineInstr *Store = NextReal(Op);
    if (Store && (Store->getOpcode() != MC6809::Store_i8_Mem || Store->getOperand(0).getReg() != R1))
      Store = nullptr;
    MachineInstr *CopyBack = Store ? nullptr : NextReal(Op);
    if (CopyBack && (!CopyBack->isCopy() || CopyBack->getOperand(0).getReg() != R2 || CopyBack->getOperand(1).getReg() != R1))
      CopyBack = nullptr;
    Cands.push_back({&Ld, Op, Store, CopyBack, R1, R2, MemOpc});
  }
  if (Cands.empty())
    return false;
  // Liveness after each operation (and store), from the block's live-outs:
  // kill flags are not to be trusted this late.
  const MachineRegisterInfo &MRI = MBB.getParent()->getRegInfo();
  DenseSet<const MachineInstr *> OtherDeadAfter, ResultDeadAfterStore, ResultDeadAfterCopy;
  LivePhysRegs Live(TRI);
  Live.addLiveOuts(MBB);
  for (MachineInstr &MI : reverse(MBB)) {
    for (const Cand &C : Cands) {
      if (&MI == C.Op && Live.available(MRI, C.R2))
        OtherDeadAfter.insert(C.Op);
      if (&MI == C.Store && Live.available(MRI, C.R1))
        ResultDeadAfterStore.insert(C.Op);
      if (&MI == C.CopyBack && Live.available(MRI, C.R1))
        ResultDeadAfterCopy.insert(C.Op);
    }
    Live.stepBackward(MI);
  }
  bool Changed = false;
  for (const Cand &C : Cands) {
    MachineInstr &Ld = *C.Ld, *Op = C.Op;
    if (!OtherDeadAfter.count(C.Op)) {
      // The other accumulator lives on: copy it across first and take the
      // byte from memory into the copy (`tfr b,a ; ora m`), still shorter
      // than pushing it.
      DebugLoc DL = Op->getDebugLoc();
      BuildMI(MBB, Op->getIterator(), DL, TII.get(TargetOpcode::COPY), C.R1).addReg(C.R2);
      MachineInstrBuilder New = BuildMI(MBB, Op->getIterator(), DL, TII.get(C.MemOpc), C.R1).addReg(C.R1, RegState::Kill).add(Ld.getOperand(1)).add(Ld.getOperand(2)).cloneMemRefs(Ld);
      for (MachineOperand &MO : New->implicit_operands())
        if (MO.isDef())
          MO.setIsDead(Op->registerDefIsDead(MO.getReg(), nullptr));
      for (const MachineOperand &MO : Op->implicit_operands()) {
        if (MO.isUse() && !New->readsRegister(MO.getReg(), nullptr))
          New.addReg(MO.getReg(), RegState::Implicit | getKillRegState(MO.isKill()));
        else if (MO.isDef() && !New->definesRegister(MO.getReg(), nullptr))
          New.addReg(MO.getReg(), RegState::ImplicitDefine | getDeadRegState(MO.isDead()));
      }
      LLVM_DEBUG(dbgs() << "MC6809CopyOpt: commuted loaded byte op, other kept: " << *New);
      Op->eraseFromParent();
      Ld.eraseFromParent();
      Changed = true;
      continue;
    }
    // The load's flags are overwritten by the operation's, which the memory
    // form sets alike; nothing between reads them.
    DebugLoc DL = Op->getDebugLoc();
    MachineInstrBuilder New = BuildMI(MBB, Op->getIterator(), DL, TII.get(C.MemOpc), C.R2).addReg(C.R2, RegState::Kill).add(Ld.getOperand(1)).add(Ld.getOperand(2)).cloneMemRefs(Ld);
    for (MachineOperand &MO : New->implicit_operands())
      if (MO.isDef())
        MO.setIsDead(Op->registerDefIsDead(MO.getReg(), nullptr));
    // Carry the operation's own implicit operands across (a carry read, the
    // phantom carry register an add-with-carry chain is tied by).
    for (const MachineOperand &MO : Op->implicit_operands()) {
      if (MO.isUse() && !New->readsRegister(MO.getReg(), nullptr))
        New.addReg(MO.getReg(), RegState::Implicit | getKillRegState(MO.isKill()));
      else if (MO.isDef() && !New->definesRegister(MO.getReg(), nullptr))
        New.addReg(MO.getReg(), RegState::ImplicitDefine | getDeadRegState(MO.isDead()));
    }
    if (C.Store && ResultDeadAfterStore.count(Op)) {
      C.Store->getOperand(0).setReg(C.R2);
      C.Store->getOperand(0).setIsKill();
    } else if (C.CopyBack) {
      // The result is wanted in R2, where it now is. If it is wanted in R1
      // as well, the copy runs the other way.
      if (ResultDeadAfterCopy.count(Op)) {
        C.CopyBack->eraseFromParent();
      } else {
        C.CopyBack->getOperand(0).setReg(C.R1);
        C.CopyBack->getOperand(1).setReg(C.R2);
        C.CopyBack->getOperand(1).setIsKill(false);
      }
    } else {
      BuildMI(MBB, Op->getIterator(), DL, TII.get(TargetOpcode::COPY), C.R1).addReg(C.R2, RegState::Kill);
    }
    LLVM_DEBUG(dbgs() << "MC6809CopyOpt: commuted loaded byte op: " << *New);
    Op->eraseFromParent();
    Ld.eraseFromParent();
    Changed = true;
  }
  return Changed;
}

bool MC6809CopyOpt::runOnMachineFunction(MachineFunction &MF) {
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  bool Changed = false;

  if (EnableCommuteLoadedByteOps && !MF.getSubtarget<MC6809Subtarget>().has6309())
    for (MachineBasicBlock &MBB : MF)
      Changed |= commuteLoadedByteOps(MBB, *MF.getSubtarget().getInstrInfo(), TRI);

  SmallVector<MachineInstr *, 16> ToDelete;

  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &MI : MBB) {
      if (!MI.isCopy())
        continue;

      Register Dst = MI.getOperand(0).getReg();
      Register Src = MI.getOperand(1).getReg();

      // 1. Identity copy elimination: $D = COPY $D
      if (Dst == Src) {
        LLVM_DEBUG(dbgs() << "MC6809CopyOpt: deleting identity copy: " << MI);
        ToDelete.push_back(&MI);
        continue;
      }

      // 2. Copy-of-copy chain shortening:
      //    If the source of this COPY was itself defined by a COPY,
      //    and the intermediate register has no other uses between
      //    the two COPYs, short-circuit: $Y = COPY $X; $Z = COPY $Y
      //    (Y dead) → $Z = COPY $X
      SmallVector<MachineInstr *, 4> Defs;
      bool Found = findReachingDefs(MI, Defs, [](const MachineInstr &DefMI) { return DefMI.isCopy(); });

      if (Found && Defs.size() == 1) {
        MachineInstr *DefMI = Defs[0];
        Register OrigSrc = DefMI->getOperand(1).getReg();
        Register Intermediate = DefMI->getOperand(0).getReg();

        // Only attempt the chain shortening when both COPYs are in the
        // same basic block — cross-block walk is not safe with this
        // simple iterator approach.
        if (DefMI->getParent() != MI.getParent())
          continue;

        // Check that the intermediate register is dead after our COPY.
        if (MI.getOperand(1).isKill() && Intermediate == Src) {
          // Verify the original source is still live at our COPY's
          // position (it hasn't been clobbered between the two COPYs).
          // And whether anything between the two reads the intermediate
          // register: if nothing does, the first copy is left with no
          // reader once this one reads the original source.
          bool Clobbered = false, IntermediateRead = false;
          MachineBasicBlock::iterator It(DefMI->getIterator());
          ++It; // skip the defining COPY
          MachineBasicBlock::iterator End(MI.getIterator());
          for (; It != End; ++It) {
            if (It->modifiesRegister(OrigSrc, &TRI)) {
              Clobbered = true;
              break;
            }
            IntermediateRead |= It->readsRegister(Intermediate, &TRI);
          }

          // Bug #307 round 2 (2026-05-18): the chain shortening
          // transfers the `kill` flag from $Intermediate onto
          // $OrigSrc.  This is only safe if $OrigSrc has no other
          // uses after MI — otherwise we'd prematurely kill a
          // value that's still live (e.g. the InstructionSelector's
          // `MaterializeCC_C_to_byte` bridge MI in imaxabs/llabs at
          // -Og-hd6309-mame has an implicit use of $phantom_carry_1
          // a few MIs after this COPY chain).
          //
          // Scan forward from MI to the end of the MBB looking for
          // any use of OrigSrc.  Abort the chain shortening if we
          // find one.  (Cross-MBB liveness conservatively assumed
          // alive — the cross-block walk is gated above anyway.)
          bool OrigSrcUsedLater = false;
          MachineBasicBlock::iterator ScanIt = std::next(MI.getIterator());
          MachineBasicBlock::iterator ScanEnd = MI.getParent()->end();
          bool Redefined = false;
          for (; ScanIt != ScanEnd; ++ScanIt) {
            if (ScanIt->readsRegister(OrigSrc, &TRI)) {
              OrigSrcUsedLater = true;
              break;
            }
            // If $OrigSrc gets re-defined between MI and ScanIt,
            // any further uses read the new value, not the one we'd
            // be killing — so the kill flag transfer is safe.
            if (ScanIt->modifiesRegister(OrigSrc, &TRI)) {
              Redefined = true;
              break;
            }
          }
          // Not redefined in the block: a successor may read it.
          if (!OrigSrcUsedLater && !Redefined)
            for (const MachineBasicBlock *Succ : MI.getParent()->successors())
              if (Succ->isLiveIn(OrigSrc) || llvm::any_of(Succ->liveins(), [&](const auto &LI) { return TRI.regsOverlap(LI.PhysReg, OrigSrc); })) {
                OrigSrcUsedLater = true;
                break;
              }

          if (!Clobbered && !OrigSrcUsedLater) {
            LLVM_DEBUG(dbgs() << "MC6809CopyOpt: shortening chain: " << MI << "  original src: " << printReg(OrigSrc, &TRI) << "\n");
            // The source now lives up to MI: an earlier read that was its
            // last -- the defining copy's own, or one between the two
            // copies -- no longer is.
            for (auto K = DefMI->getIterator(); K != MI.getIterator(); ++K)
              for (MachineOperand &MO : K->operands())
                if (MO.isReg() && MO.isUse() && MO.isKill() && MO.getReg() && TRI.regsOverlap(MO.getReg(), OrigSrc))
                  MO.setIsKill(false);
            MI.getOperand(1).setReg(OrigSrc);
            if (!IntermediateRead && !is_contained(ToDelete, DefMI))
              ToDelete.push_back(DefMI);
            Changed = true;
          }
        }
      }
    }
  }

  for (MachineInstr *MI : ToDelete) {
    MI->eraseFromParent();
    Changed = true;
  }

  return Changed;
}

char MC6809CopyOpt::ID = 0;

INITIALIZE_PASS(MC6809CopyOpt, DEBUG_TYPE, "Optimize copies for MC6809", false, false)

MachineFunctionPass *llvm::createMC6809CopyOptPass() { return new MC6809CopyOpt(); }
