//===-- MC6809MachineScheduler.h - MC6809 Instruction Scheduler -------*- C++
//-*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file declares the MC6809 machine instruction scheduler.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809MACHINESCHEDULER_H
#define LLVM_LIB_TARGET_MC6809_MC6809MACHINESCHEDULER_H

#include "llvm/ADT/BitVector.h"
#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/CodeGen/MachineScheduler.h"

namespace llvm {

// A value copied to a register by name, on its way to an instruction that
// takes it there, holds that register from the copy to the instruction, and
// the allocator cannot move it: a physical register's stretch is not split.
// An instruction with a virtual register that only that register can hold
// (a 32-bit value, which is Q; a value of one of the one-register classes)
// has no allocation inside such a stretch. Nothing in the dependence graph
// says so. The copy and the instruction share no register the scheduler
// knows of, so it is free to put the instruction between the two, and a
// function that had an allocation is left without one.
//
// This finds, in one scheduling region, the stretches and the instructions
// that must stay out of them, follows where the scheduler puts each, and
// says which of its candidates would leave an instruction inside. It says
// so only when that is certain, so it takes away no order that could have
// been allocated; and it adds nothing to the dependence graph, because an
// edge changes which end of a block is filled first even when it forbids
// nothing.
class MC6809HeldRegisters {
public:
  // Finds the stretches of the region the graph was built for.
  void compute(ScheduleDAGMI &DAG);

  // Records where an instruction has been put.
  void placed(const SUnit *SU, bool Top);

  // Whether an instruction has anything to do with a stretch.
  bool involves(const SUnit *SU) const { return SU->NodeNum < Involved.size() && Involved.test(SU->NodeNum); }

  // Whether putting this instruction next, at the top or at the bottom of
  // what is left, puts or leaves an instruction inside a stretch.
  bool traps(const SUnit *SU, bool Top) const;

private:
  // An instruction that needs a unit, and which side of a stretch of that
  // unit it can be on: the graph may leave it one side only.
  struct Needy {
    enum Side { Either, Above, Below };
    SUnit *SU;
    Side Must;
  };

  // One register unit, held from the instruction that writes it to the
  // last that reads what was written.
  struct Stretch {
    unsigned Unit = 0;
    // Null when the unit is held from above the region.
    SUnit *Def = nullptr;
    SmallVector<SUnit *, 2> Readers;
    // Read below the region.
    bool HeldBelow = false;
    // The instructions that need the unit and are not inside as the region
    // stands. One that is already inside is left alone: nothing here would
    // make it right.
    SmallVector<Needy, 4> Out;
  };

  // The register units that every allocatable register of a class has: what
  // a virtual register of that class is certain to occupy.
  const BitVector &certainUnits(const TargetRegisterClass *RC, const TargetRegisterInfo &TRI, const MachineRegisterInfo &MRI);

  bool unplaced(const SUnit *SU) const { return !AtTop.test(SU->NodeNum) && !AtBottom.test(SU->NodeNum); }

  SmallVector<Stretch, 4> Stretches;
  BitVector Involved;
  BitVector AtTop;
  BitVector AtBottom;
  DenseMap<const TargetRegisterClass *, BitVector> Certain;
};

class MC6809SchedStrategy : public GenericScheduler {
public:
  explicit MC6809SchedStrategy(const MachineSchedContext *C);

  void initialize(ScheduleDAGMI *DAG) override;

  void schedNode(SUnit *SU, bool IsTopNode) override;

  bool tryCandidate(SchedCandidate &Cand, SchedCandidate &TryCand, SchedBoundary *Zone) const override;

  int registerClassPressureDiff(const TargetRegisterClass &RC, const SUnit *SU, bool IsTop) const;

private:
  MC6809HeldRegisters Held;
};

/// Orders a block's copies ahead of the value its closing test-and-branch
/// reads, so the branch can use the flags of the instruction that made it.
/// Null when switched off.
std::unique_ptr<ScheduleDAGMutation> createMC6809CopiesBeforeTestedMutation();

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809MACHINESCHEDULER_H
