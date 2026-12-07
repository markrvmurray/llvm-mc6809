//===-- MC6809AccumulatorHints.cpp - Prefer D for worked-on words ---------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 pass that records, before register
// allocation, which 16-bit values want D.
//
// On the 6809 a 16-bit value worked on in place -- the tied accumulator of an
// add, a subtract, a logical operation -- is only ever operated on in D. The
// allocator may give it a direct-page register instead, and then every
// operation is `ldd <r ; ... ; std <r`, with `pshs d ; ... ; puls d` around
// it whenever A or B holds something else. Greedy does not see that cost: its
// spill weights count uses, and a byte that takes B first (a loop counter
// arriving there as an argument, with B as its copy hint) is never moved for
// the word, since greedy breaks no satisfied hint to save cost per use.
//
// The cost repeats on every pass of a loop for a value carried around it --
// a sum, a running product -- and that is where the allocator's choice goes
// wrong. Elsewhere the use counts already weigh the value fairly, and hinting
// every worked-on word in a large function only displaces other values (more
// spills at -Og, where more values stay live). So only a value accumulated
// around a loop is hinted: its in-place operation reads the loop header's phi.
// A value only stepped by a constant is a counter or an induction variable,
// better in X or Y (`leay -1,y` steps and tests it), so the operation must
// take something other than a constant as well.
// And only when it is the loop's one such value: D holds one, and where a
// loop carries several, which should have it is the allocator's ordinary
// choice; hinting them all only reorders everything else. And only in a loop
// of one block, where nothing else has as good a claim on D.
//
// Each such value gets a target hint for D (MC6809RI::PreferD). Greedy
// queues a value with a physical preference ahead of one without, so the
// word is placed first and takes D; the byte then goes elsewhere -- for a
// loop counter, its stack slot, where it is stepped and tested in place.
// The hint is carried across coalescing (MC6809RegisterInfo::
// updateRegAllocHint) and read by getRegAllocationHints.
//
// The HD6309 has W as well, and needs none of this.
//
// On both CPUs the pass also marks a loop's bounds (MC6809RI::CompareBound):
// 16-bit values only ever compared in place, set before every loop that
// compares them. getRegAllocationHints hints those to the direct-page
// registers, read in place by the compare. A value set inside the loop that
// compares it -- loaded afresh each pass -- is not marked: it would be
// staged into the direct page through D, saved round it, every pass.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/DenseMap.h"
#include "llvm/ADT/SmallVector.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/Debug.h"

#define DEBUG_TYPE "mc6809-accumulator-hints"

using namespace llvm;

STATISTIC(NumHinted, "16-bit values worked on in place hinted to D");
STATISTIC(NumBounds, "16-bit loop bounds marked for the direct page");

static cl::opt<bool> EnableAccumulatorHints("mc6809-enable-accumulator-hints", cl::init(true), cl::Hidden, cl::desc("Hint D for 16-bit values worked on in place (6809)"));

namespace {

class MC6809AccumulatorHints : public MachineFunctionPass {
public:
  static char ID;
  MC6809AccumulatorHints() : MachineFunctionPass(ID) { llvm::initializeMC6809AccumulatorHintsPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 accumulator hints"; }
  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<MachineLoopInfoWrapperPass>();
    AU.setPreservesAll();
    MachineFunctionPass::getAnalysisUsage(AU);
  }
};

} // namespace

// Mark the loop bounds: values only compared in place whose definition no
// loop that compares them contains.
static bool markCompareBounds(MachineRegisterInfo &MRI, const MachineLoopInfo &MLI) {
  bool Changed = false;
  for (unsigned I = 0, E = MRI.getNumVirtRegs(); I != E; ++I) {
    Register Reg = Register::index2VirtReg(I);
    if (MRI.reg_nodbg_empty(Reg) || !MC6809::ACC16RegClass.hasSubClassEq(MRI.getRegClass(Reg)) || MRI.getRegAllocationHint(Reg).first ||
        MRI.getRegAllocationHint(Reg).second || !MC6809RI::onlyComparedInPlace(Reg, MRI))
      continue;
    const MachineInstr *Def = MRI.getUniqueVRegDef(Reg);
    if (!Def)
      continue;
    const MachineBasicBlock *DefMBB = Def->getParent();
    if (any_of(MRI.use_nodbg_instructions(Reg), [&](const MachineInstr &U) {
          const MachineLoop *L = MLI.getLoopFor(U.getParent());
          return L && L->contains(DefMBB);
        }))
      continue;
    LLVM_DEBUG(dbgs() << "bound " << printReg(Reg) << "\n");
    MRI.setRegAllocationHint(Reg, MC6809RI::CompareBound, Register());
    ++NumBounds;
    Changed = true;
  }
  return Changed;
}

bool MC6809AccumulatorHints::runOnMachineFunction(MachineFunction &MF) {
  if (!EnableAccumulatorHints)
    return false;
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const MachineLoopInfo &MLI = getAnalysis<MachineLoopInfoWrapperPass>().getLI();
  bool Bounds = markCompareBounds(MRI, MLI);
  if (MF.getSubtarget<MC6809Subtarget>().has6309())
    return Bounds;
  // The candidates of each (innermost) loop.
  DenseMap<const MachineLoop *, SmallVector<Register, 2>> Carried;
  for (MachineBasicBlock &MBB : MF) {
    // A loop that is one block: there every pass pays for each `ldd`/`std`,
    // and little else competes for D. In a larger loop (an fmod's long
    // division) other values have as good a claim, and the hint displaced
    // them.
    const MachineLoop *L = MLI.getLoopFor(&MBB);
    if (!L || L->getNumBlocks() != 1)
      continue;
    for (MachineInstr &MI : MBB)
      for (unsigned I = 0, E = MI.getNumExplicitDefs(); I != E; ++I) {
        const MachineOperand &MO = MI.getOperand(I);
        unsigned UseIdx;
        if (!MO.isReg() || !MO.getReg().isVirtual() || MO.getSubReg() || !MI.isRegTiedToUseOperand(I, &UseIdx))
          continue;
        Register Reg = MO.getReg();
        if (!MC6809::ACC16RegClass.hasSubClassEq(MRI.getRegClass(Reg)) || MRI.getRegAllocationHint(Reg).second)
          continue;
        // Something other than a constant goes into it: not a counter.
        bool TakesValue = any_of(MI.explicit_uses(), [&](const MachineOperand &U) { return MI.getOperandNo(&U) != UseIdx && !U.isImm() && !U.isCImm(); });
        if (!TakesValue)
          continue;
        // Accumulated around the loop: the operation reads a phi of the
        // loop's header (the SSA form is still intact here).
        Register Src = MI.getOperand(UseIdx).getReg();
        const MachineInstr *SrcDef = Src.isVirtual() ? MRI.getVRegDef(Src) : nullptr;
        if (!SrcDef || !SrcDef->isPHI() || SrcDef->getParent() != L->getHeader())
          continue;
        LLVM_DEBUG(dbgs() << "candidate " << printReg(Reg) << " in " << printMBBReference(*L->getHeader()) << ": " << MI);
        Carried[L].push_back(Reg);
      }
  }
  bool Changed = Bounds;
  for (auto &[L, Regs] : Carried) {
    if (Regs.size() != 1)
      continue;
    LLVM_DEBUG(dbgs() << "hint " << printReg(Regs.front()) << " to D\n");
    MRI.setRegAllocationHint(Regs.front(), MC6809RI::PreferD, MC6809::AD);
    ++NumHinted;
    Changed = true;
  }
  return Changed;
}

char MC6809AccumulatorHints::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809AccumulatorHints, DEBUG_TYPE, "MC6809 accumulator hints", false, false)
INITIALIZE_PASS_DEPENDENCY(MachineLoopInfoWrapperPass)
INITIALIZE_PASS_END(MC6809AccumulatorHints, DEBUG_TYPE, "MC6809 accumulator hints", false, false)

MachineFunctionPass *llvm::createMC6809AccumulatorHintsPass() { return new MC6809AccumulatorHints(); }
