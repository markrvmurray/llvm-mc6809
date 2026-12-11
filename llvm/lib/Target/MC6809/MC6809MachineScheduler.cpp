//===-- MC6809MachineScheduler.cpp - MC6809 Instruction Scheduler
//---------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 machine instruction scheduler.
//
// The 6502 has no cache in any of its common configurations. This means that
// every instruction is loaded from memory before being executed. Essentially,
// this means that its pipeline stalls after every instruction. Accordingly, it
// doesn't matter one bit for throughput what order instructions execute in, so
// most instruction scheduling concerns are totally irrelevant.
//
// There is one important exception: register pressure. The order of
// instructions can make enormous differences in the number of registers
// required to execute a basic block. For example, it's often possible to order
// arthmetic in such a way that temporaries are threaded through the
// instructions entirely in the A register. Order the instructions differently,
// and the live ranges may begin to overlap, requiring a huge number of
// additional temporary locations.
//
// Thus, the MC6809 scheduling strategy more or less copies just the register
// pressure parts of the standard Machine Scheduler.
//
//===----------------------------------------------------------------------===//

#include "MC6809MachineScheduler.h"
#include "MC6809RegisterInfo.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/LiveRegUnits.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineOperand.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/MachineScheduler.h"
#include "llvm/Support/CommandLine.h"

using namespace llvm;

static cl::opt<bool> KeepOutOfHeldRegisters("mc6809-sched-held-registers", cl::desc("Keep an instruction that must have a register out of the stretches in which that register is held by name"), cl::init(true), cl::Hidden);

MC6809SchedStrategy::MC6809SchedStrategy(const MachineSchedContext *C) : GenericScheduler(C) {}

static cl::opt<bool> CopiesBeforeTestedOpt("mc6809-sched-copies-before-tested", cl::desc("Schedule a block's copies ahead of the value its closing test-and-branch reads"), cl::init(true), cl::Hidden);

namespace {
// A block that ends by testing a register against zero can branch on the
// flags of the instruction that made it, if nothing comes between. PHI
// elimination puts the copies for the successors' phis just before the
// terminator, after that instruction; a copy that has to go through D (one
// into a direct-page register from a stack slot, say) then destroys the
// flags, and is wrapped in a push and a pull of D besides, since D holds the
// value tested. A copy that only carries a value out of the block, into
// the tested value's own class (the one that can need its register), and
// does not depend on the tested value, is scheduled ahead of the
// instruction whose flags the branch would use. Copies into other classes
// (an index register) cannot disturb it and are left where they are. Only
// for a word tested: a byte is mostly the end of a borrow chain built in D,
// and a copy put into that chain costs spills.
class CopiesBeforeTested : public ScheduleDAGMutation {
public:
  void apply(ScheduleDAGInstrs *DAG) override {
    MachineBasicBlock *MBB = DAG->begin() == DAG->end() ? nullptr : DAG->begin()->getParent();
    if (!MBB || DAG->end() != MBB->getFirstTerminator() || DAG->end() == MBB->end())
      return;
    const MachineInstr &Term = *DAG->end();
    if (Term.getOpcode() != MC6809::TestBranch_i16_Reg)
      return;
    Register Tested = Term.getOperand(1).getReg();
    if (!Tested.isVirtual())
      return;
    const MachineRegisterInfo &MRI = DAG->MRI;
    const TargetRegisterInfo *TRI = DAG->TRI;
    const TargetRegisterClass *TestedRC = MRI.getRegClassOrNull(Tested);
    SUnit *Maker = nullptr;
    for (SUnit &SU : DAG->SUnits)
      if (SU.getInstr()->definesRegister(Tested, /*TRI=*/nullptr) && (!Maker || SU.NodeNum > Maker->NodeNum))
        Maker = &SU;
    if (!Maker)
      return;
    for (SUnit &SU : DAG->SUnits) {
      MachineInstr &MI = *SU.getInstr();
      if (&SU == Maker || !MI.isCopy() || SU.NodeNum < Maker->NodeNum)
        continue;
      if (MI.readsRegister(Tested, nullptr) || MI.definesRegister(Tested, nullptr))
        continue;
      // Only a copy that carries a value out of the block (as PHI
      // elimination's do): one read again in the block starts a value of its
      // own, and moving it up would lay that over the tested one.
      if (any_of(SU.Succs, [](const SDep &D) { return D.getKind() == SDep::Data; }))
        continue;
      Register Dst = MI.getOperand(0).getReg();
      const TargetRegisterClass *DstRC = Dst.isVirtual() ? MRI.getRegClassOrNull(Dst) : nullptr;
      if (!DstRC || !TestedRC || !TRI->getCommonSubClass(DstRC, TestedRC))
        continue;
      if (DAG->canAddEdge(Maker, &SU))
        DAG->addEdge(Maker, SDep(&SU, SDep::Artificial));
    }
  }
};
} // namespace

std::unique_ptr<ScheduleDAGMutation> llvm::createMC6809CopiesBeforeTestedMutation() {
  if (!CopiesBeforeTestedOpt)
    return nullptr;
  return std::make_unique<CopiesBeforeTested>();
}

void MC6809SchedStrategy::initialize(ScheduleDAGMI *DAG) {
  GenericScheduler::initialize(DAG);
  Held.compute(*DAG);
}

void MC6809SchedStrategy::schedNode(SUnit *SU, bool IsTopNode) {
  GenericScheduler::schedNode(SU, IsTopNode);
  if (!Held.involves(SU))
    return;
  Held.placed(SU, IsTopNode);
  // What its neighbours may now do has changed, and a candidate kept from
  // before was judged without it.
  TopCand.SU = nullptr;
  BotCand.SU = nullptr;
}

bool MC6809SchedStrategy::tryCandidate(SchedCandidate &Cand, SchedCandidate &TryCand, SchedBoundary *Zone) const {

  // Initialize the candidate if needed.
  if (!Cand.isValid()) {
    TryCand.Reason = NodeOrder;
    return true;
  }

  // Before any preference: a candidate that would leave an instruction with
  // no register to be in loses to one that would not.
  if (tryLess(Held.traps(TryCand.SU, TryCand.AtTop), Held.traps(Cand.SU, Cand.AtTop), TryCand, Cand, PhysReg))
    return TryCand.Reason != NoCand;

  if (tryLess(registerClassPressureDiff(MC6809::ACC8RegClass, TryCand.SU, TryCand.AtTop), registerClassPressureDiff(MC6809::ACC8RegClass, Cand.SU, Cand.AtTop), TryCand, Cand, PhysReg))
    return TryCand.Reason != NoCand;

  if (tryLess(registerClassPressureDiff(MC6809::INDEX16RegClass, TryCand.SU, TryCand.AtTop), registerClassPressureDiff(MC6809::INDEX16RegClass, Cand.SU, Cand.AtTop), TryCand, Cand, PhysReg))
    return TryCand.Reason != NoCand;

  // Avoid exceeding the target's limit.
  if (DAG->isTrackingPressure() && tryPressure(TryCand.RPDelta.Excess, Cand.RPDelta.Excess, TryCand, Cand, RegExcess, TRI, DAG->MF))
    return TryCand.Reason != NoCand;

  // Avoid increasing the max critical pressure in the scheduled region.
  if (DAG->isTrackingPressure() && tryPressure(TryCand.RPDelta.CriticalMax, Cand.RPDelta.CriticalMax, TryCand, Cand, RegCritical, TRI, DAG->MF))
    return TryCand.Reason != NoCand;

  // Avoid increasing the max pressure of the entire region.
  if (DAG->isTrackingPressure() && tryPressure(TryCand.RPDelta.CurrentMax, Cand.RPDelta.CurrentMax, TryCand, Cand, RegMax, TRI, DAG->MF))
    return TryCand.Reason != NoCand;

  // We only compare a subset of features when comparing nodes between
  // Top and Bottom boundary. Some properties are simply incomparable, in many
  // other instances we should only override the other boundary if something
  // is a clear good pick on one boundary. Skip heuristics that are more
  // "tie-breaking" in nature.
  bool SameBoundary = Zone != nullptr;
  if (SameBoundary) {
    // Fall through to original instruction order.
    if ((Zone->isTop() && TryCand.SU->NodeNum < Cand.SU->NodeNum) || (!Zone->isTop() && TryCand.SU->NodeNum > Cand.SU->NodeNum)) {
      TryCand.Reason = NodeOrder;
      return true;
    }
  }

  return false;
}

// Returns the change in pressure in a SU for a physical register.
int MC6809SchedStrategy::registerClassPressureDiff(const TargetRegisterClass &RC, const SUnit *SU, bool IsTop) const {
  const MachineInstr *MI = SU->getInstr();

  int PressureDiff = 0;
  // A physical D (or Q) holds A and B as well: a value pinned there, such
  // as ZEX16Implicit's result before the COPY that reads it out, occupies
  // both byte accumulators. Count it with them, or the copy drifts away
  // from its producer and D stays physically live across code that needs
  // A and B. The same goes for W, which holds E and F: uncounted, the copy
  // that loads it for a divide is taken for the top of the block, and W,
  // E, F and Q are out of use down to the divide.
  bool CountsWide = &RC == &MC6809::ACC8RegClass;
  for (const MachineOperand &MO : MI->operands()) {
    if (!MO.isReg() || !MO.getReg().isPhysical())
      continue;
    if (!RC.contains(MO.getReg()) && !(CountsWide && TRI->regsOverlap(MO.getReg(), MC6809::AQ)))
      continue;
    if (MO.isDef()) {
      PressureDiff += IsTop ? 1 : -1;
    } else {
      PressureDiff += IsTop ? -1 : 1;
    }
  }
  return PressureDiff;
}

const BitVector &MC6809HeldRegisters::certainUnits(const TargetRegisterClass *RC, const TargetRegisterInfo &TRI, const MachineRegisterInfo &MRI) {
  auto [It, New] = Certain.try_emplace(RC);
  BitVector &Units = It->second;
  if (!New)
    return Units;
  Units.resize(TRI.getNumRegUnits());
  bool First = true;
  for (MCPhysReg R : *RC) {
    if (MRI.isReserved(R))
      continue;
    BitVector Of(TRI.getNumRegUnits());
    for (MCRegUnit U : TRI.regunits(R))
      Of.set(static_cast<unsigned>(U));
    if (First)
      Units = Of;
    else
      Units &= Of;
    First = false;
  }
  return Units;
}

void MC6809HeldRegisters::compute(ScheduleDAGMI &DAG) {
  Stretches.clear();
  Involved.clear();
  AtTop.clear();
  AtBottom.clear();
  if (DAG.SUnits.empty() || !KeepOutOfHeldRegisters)
    return;
  const TargetRegisterInfo &TRI = *DAG.TRI;
  const MachineRegisterInfo &MRI = DAG.MRI;
  const unsigned NumUnits = TRI.getNumRegUnits();
  const unsigned NumNodes = DAG.SUnits.size();

  // What each instruction of the region needs for certain. Most regions
  // have no such instruction, and there is no more to do for them.
  SmallVector<BitVector, 0> Needs(NumNodes);
  BitVector Needed(NumUnits);
  for (SUnit &SU : DAG.SUnits) {
    BitVector &N = Needs[SU.NodeNum];
    N.resize(NumUnits);
    // A copy need not stay a copy: its value may be merged with the other,
    // or kept in memory, and then it needs no register where it stands.
    if (!SU.getInstr()->isTransient())
      for (const MachineOperand &MO : SU.getInstr()->operands())
        if (MO.isReg() && MO.getReg().isVirtual() && !MO.isUndef())
          N |= certainUnits(MRI.getRegClass(MO.getReg()), TRI, MRI);
    Needed |= N;
  }
  if (Needed.none())
    return;

  // The units live after each instruction, as the region stands: from the
  // end of the block back to the end of the region, then through it.
  MachineBasicBlock &MBB = *DAG.SUnits.front().getInstr()->getParent();
  LiveRegUnits Live(TRI);
  Live.addLiveOuts(MBB);
  for (MachineBasicBlock::iterator I = MBB.end(); I != DAG.end();)
    if (!(--I)->isDebugOrPseudoInstr())
      Live.stepBackward(*I);
  const BitVector LiveBelow = Live.getBitVector();
  SmallVector<BitVector, 0> LiveAfter(NumNodes);
  for (MachineBasicBlock::iterator I = DAG.end(); I != DAG.begin();) {
    if ((--I)->isDebugOrPseudoInstr())
      continue;
    if (SUnit *SU = DAG.getSUnit(&*I))
      LiveAfter[SU->NodeNum] = Live.getBitVector();
    Live.stepBackward(*I);
  }

  // Down the region, opening a stretch at each write that is read and
  // closing it at the next write.
  SmallVector<int, 0> Open(NumUnits, -1);
  for (unsigned U : Needed.set_bits())
    if (Live.getBitVector().test(U)) {
      Open[U] = Stretches.size();
      Stretches.emplace_back().Unit = U;
    }
  for (SUnit &SU : DAG.SUnits) {
    const MachineInstr &MI = *SU.getInstr();
    for (const MachineOperand &MO : MI.operands()) {
      if (!MO.isReg() || !MO.getReg().isPhysical() || !MO.readsReg())
        continue;
      for (MCRegUnit Unit : TRI.regunits(MO.getReg())) {
        const unsigned U = static_cast<unsigned>(Unit);
        if (Open[U] < 0)
          continue;
        auto &Readers = Stretches[Open[U]].Readers;
        if (Readers.empty() || Readers.back() != &SU)
          Readers.push_back(&SU);
      }
    }
    for (const MachineOperand &MO : MI.operands()) {
      if (!MO.isReg() || !MO.getReg().isPhysical() || !MO.isDef())
        continue;
      for (MCRegUnit Unit : TRI.regunits(MO.getReg())) {
        const unsigned U = static_cast<unsigned>(Unit);
        if (!Needed.test(U))
          continue;
        Open[U] = -1;
        // A write nothing reads holds nothing.
        if (!LiveAfter[SU.NodeNum].test(U))
          continue;
        Open[U] = Stretches.size();
        Stretch &S = Stretches.emplace_back();
        S.Unit = U;
        S.Def = &SU;
      }
    }
  }
  for (unsigned U : Needed.set_bits())
    if (Open[U] >= 0 && LiveBelow.test(U))
      Stretches[Open[U]].HeldBelow = true;

  // Who must stay out of each, and whether the graph leaves it a choice of
  // side. Instructions are numbered in the order the region has them, and
  // the graph has From before To when it could not take an edge the other
  // way.
  auto Ordered = [&DAG](SUnit *From, SUnit *To) { return !DAG.canAddEdge(From, To); };
  for (Stretch &S : Stretches) {
    unsigned LastReader = 0;
    for (const SUnit *R : S.Readers)
      LastReader = std::max(LastReader, R->NodeNum);
    for (SUnit &SU : DAG.SUnits) {
      if (!Needs[SU.NodeNum].test(S.Unit) || &SU == S.Def || is_contained(S.Readers, &SU))
        continue;
      const bool BelowDef = !S.Def || S.Def->NodeNum < SU.NodeNum;
      const bool AboveEnd = S.HeldBelow || SU.NodeNum < LastReader;
      if (BelowDef && AboveEnd)
        continue;
      Needy::Side Must = Needy::Either;
      if (!BelowDef) {
        // Above. It cannot go below a stretch that runs out of the region,
        // nor below one whose reader waits for it.
        if (S.HeldBelow || any_of(S.Readers, [&](SUnit *R) { return Ordered(&SU, R); }))
          Must = Needy::Above;
      } else if (!S.Def || Ordered(S.Def, &SU)) {
        // Below. It cannot go above a stretch that runs into the region,
        // nor above one whose start it waits for.
        Must = Needy::Below;
      }
      S.Out.push_back({&SU, Must});
    }
  }
  erase_if(Stretches, [](const Stretch &S) { return S.Out.empty(); });
  if (Stretches.empty())
    return;

  Involved.resize(NumNodes);
  AtTop.resize(NumNodes);
  AtBottom.resize(NumNodes);
  for (const Stretch &S : Stretches) {
    if (S.Def)
      Involved.set(S.Def->NodeNum);
    for (const SUnit *R : S.Readers)
      Involved.set(R->NodeNum);
    for (const Needy &N : S.Out)
      Involved.set(N.SU->NodeNum);
  }
}

void MC6809HeldRegisters::placed(const SUnit *SU, bool Top) { (Top ? AtTop : AtBottom).set(SU->NodeNum); }

// Next at the top is above everything not yet placed, and next at the bottom
// is below it.
bool MC6809HeldRegisters::traps(const SUnit *SU, bool Top) const {
  if (!involves(SU))
    return false;
  auto Above = [this](const SUnit *N) { return AtTop.test(N->NodeNum); };
  auto Below = [this](const SUnit *N) { return AtBottom.test(N->NodeNum); };
  for (const Stretch &S : Stretches) {
    const bool DefAbove = !S.Def || Above(S.Def);
    const bool ReaderBelow = S.HeldBelow || any_of(S.Readers, Below);

    // One that needs the unit: below the write, with a read still to come
    // under it; or above a read, with the write still to come over it.
    if (any_of(S.Out, [SU](const Needy &N) { return N.SU == SU; })) {
      if (Top ? DefAbove && (S.HeldBelow || !all_of(S.Readers, Above)) : ReaderBelow && !(S.Def && Below(S.Def)))
        return true;
      continue;
    }

    // The write at the top, or a read at the bottom, leaves on the far side
    // of it everything not yet placed. That is the wrong side for what had
    // only the near side to go to, and for everything if the other end of
    // the stretch is placed already, which closes it round them.
    if (Top ? SU == S.Def : is_contained(S.Readers, SU)) {
      const bool Closes = Top ? ReaderBelow : DefAbove;
      const Needy::Side Near = Top ? Needy::Above : Needy::Below;
      if (any_of(S.Out, [&](const Needy &N) { return unplaced(N.SU) && (Closes || N.Must == Near); }))
        return true;
    }
  }
  return false;
}
