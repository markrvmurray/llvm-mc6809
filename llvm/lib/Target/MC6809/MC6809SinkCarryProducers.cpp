//===-- MC6809SinkCarryProducers.cpp - Carry producer next to its branch --===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A block that ends in a branch on the carry out of an add or subtract
// (`icmp eq (x + 1), 0`, a loop's exit counter, is the carry of `x + 1`) is
// selected to branch on C directly only when nothing between the add and
// the branch sets the flags. A loop latch stepping two counters put the
// other one's step between: the branch then had to keep the carry apart in
// a byte and test that.
//
// Before selection, move such an add down to just before its branch, where
// it can: with the adds with carry above it whose carry it takes (a word's
// add is a byte add and an add with carry by now), and with what between
// uses their results while leaving C alone (the merge of the bytes). Each
// carry must be used by the next alone, and nothing else between may use
// a moved value.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/InitializePasses.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Support/Debug.h"

#define DEBUG_TYPE "mc6809-sink-carry-producers"

using namespace llvm;

static cl::opt<bool> EnableSinkCarryProducers("mc6809-enable-sink-carry-producers", cl::init(true), cl::Hidden, cl::desc("Move an add or subtract whose carry a branch tests down to the branch"));

namespace {

class MC6809SinkCarryProducers : public MachineFunctionPass {
public:
  static char ID;
  MC6809SinkCarryProducers() : MachineFunctionPass(ID) { initializeMC6809SinkCarryProducersPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 sink carry producers to their branch"; }
  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.setPreservesCFG();
    MachineFunctionPass::getAnalysisUsage(AU);
  }
};

} // namespace

char MC6809SinkCarryProducers::ID = 0;

INITIALIZE_PASS(MC6809SinkCarryProducers, DEBUG_TYPE, "MC6809 sink carry producers to their branch", false, false)

MachineFunctionPass *llvm::createMC6809SinkCarryProducersPass() { return new MC6809SinkCarryProducers(); }

// A user of the moved values that may go along: it leaves C alone.
static bool movesAlong(const MachineInstr &MI) {
  switch (MI.getOpcode()) {
  case TargetOpcode::G_MERGE_VALUES:
  case TargetOpcode::G_UNMERGE_VALUES:
  case TargetOpcode::G_TRUNC:
  case TargetOpcode::COPY:
    return true;
  default:
    return false;
  }
}

bool MC6809SinkCarryProducers::runOnMachineFunction(MachineFunction &MF) {
  if (!EnableSinkCarryProducers || skipFunction(MF.getFunction()))
    return false;
  MachineRegisterInfo &MRI = MF.getRegInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    MachineBasicBlock::iterator BrIt = MBB.getFirstTerminator();
    if (BrIt == MBB.end() || BrIt->getOpcode() != TargetOpcode::G_BRCOND)
      continue;
    MachineInstr &Br = *BrIt;
    Register Cond = Br.getOperand(0).getReg();
    MachineInstr *Top = MRI.getVRegDef(Cond);
    if (!Top || Top->getParent() != &MBB || !MRI.hasOneNonDBGUse(Cond))
      continue;
    switch (Top->getOpcode()) {
    case TargetOpcode::G_UADDO:
    case TargetOpcode::G_USUBO:
    case TargetOpcode::G_UADDE:
    case TargetOpcode::G_USUBE:
      break;
    default:
      continue;
    }
    if (Top->getOperand(1).getReg() != Cond)
      continue;
    // The chain: an add or subtract and the adds or subtracts with carry
    // above it, each taking the carry of the one before, its only use.
    SmallVector<MachineInstr *, 4> Chain;
    for (MachineInstr *I = Top;;) {
      unsigned Opc = I->getOpcode();
      Chain.push_back(I);
      if (Opc == TargetOpcode::G_UADDO || Opc == TargetOpcode::G_USUBO)
        break;
      if (Opc != TargetOpcode::G_UADDE && Opc != TargetOpcode::G_USUBE) {
        Chain.clear();
        break;
      }
      Register CarryIn = I->getOperand(4).getReg();
      MachineInstr *Prev = MRI.getVRegDef(CarryIn);
      if (!Prev || Prev->getParent() != &MBB || !MRI.hasOneNonDBGUse(CarryIn)) {
        Chain.clear();
        break;
      }
      I = Prev;
    }
    if (Chain.empty())
      continue;
    SmallPtrSet<MachineInstr *, 8> Moving(Chain.begin(), Chain.end());
    MachineInstr *First = Chain.back();
    // Walk from the bottom of the chain to the branch: what uses a moved
    // value goes along if it leaves C alone; anything else that uses one
    // stops the move.
    SmallVector<MachineInstr *, 8> Order;
    bool Ok = true, Gap = false;
    for (auto It = First->getIterator(); It != BrIt; ++It) {
      MachineInstr &I = *It;
      if (Moving.count(&I)) {
        Order.push_back(&I);
        continue;
      }
      bool UsesMoved = any_of(I.uses(), [&](const MachineOperand &MO) {
        if (!MO.isReg() || !MO.getReg().isVirtual())
          return false;
        MachineInstr *D = MRI.getVRegDef(MO.getReg());
        return D && Moving.count(D);
      });
      // A debug value is neither a gap nor a reason to stay. One that
      // describes a moved value follows it down, to stand below it still.
      if (I.isDebugInstr()) {
        if (UsesMoved)
          Order.push_back(&I);
        continue;
      }
      if (!UsesMoved) {
        Gap = true;
        continue;
      }
      if (!movesAlong(I)) {
        Ok = false;
        break;
      }
      Moving.insert(&I);
      Order.push_back(&I);
    }
    if (!Ok || !Gap)
      continue;
    LLVM_DEBUG(dbgs() << "sink to its branch: " << *Top);
    for (MachineInstr *I : Order)
      I->moveBefore(&Br);
    Changed = true;
  }
  return Changed;
}
