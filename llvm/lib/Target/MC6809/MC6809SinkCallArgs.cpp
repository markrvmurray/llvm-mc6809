//===-- MC6809SinkCallArgs.cpp - Compute register arguments last ---------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 pass that moves the computation of a call's
// register arguments down to the argument copies, below the stores of its
// stack arguments.
//
// A call's argument values are usually computed before its frame opens: the
// IR computes them where the source does, and ADJCALLSTACKDOWN bounds the
// scheduler's regions, so nothing crosses it. A value bound for a register
// is then live across the stores of the stack arguments, and those stores
// need a register too. With two accumulators at most (D, and W on the
// HD6309) a byte argument in B and a word going to the stack is already
// more than the 6809 has: memset(p, c, n) copied n through a direct-page
// register, pushing and pulling D on both sides of it.
//
// So, after instruction selection, the chain that computes each register
// argument -- a load of an incoming argument, a truncation, a constant -- is
// moved to just before the first argument copy, after the stack stores.
// Chains that read a value from outside go first, since they may be its last
// use and free its register; chains that make their value from nothing (an
// incoming argument reloaded, a constant) go last, so that value is live for
// as short a time as it can be. memset(p + n, c, n) otherwise loaded c while
// n still held D for the pointer sum, and parked c in a direct-page register
// with a push and pull of D around it. Only
// single-use chains in the call's own block move, and only instructions with
// nothing to order them: no stores, no calls, no side effects, no loads but
// invariant ones, and no physical register they read or keep. Nothing after
// selection turns into a call, so this cannot nest one call's setup in
// another's.
//
// A jump in tail position has no frame and no stack stores, but the same
// holds of it: `f(v >> 16); return f(v);` loaded both halves of v on entry
// and kept the second in U over the first call, where it can be read from
// its place on the stack when the jump is made.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/Support/CommandLine.h"

#define DEBUG_TYPE "mc6809-sink-call-args"

using namespace llvm;

STATISTIC(NumSunk, "Instructions moved down to a call's argument copies");

static cl::opt<bool> EnableSinkCallArgs("mc6809-enable-sink-call-args", cl::init(true), cl::Hidden, cl::desc("Compute a call's register arguments after its stack arguments are stored"));

namespace {

class MC6809SinkCallArgs : public MachineFunctionPass {
public:
  static char ID;
  MC6809SinkCallArgs() : MachineFunctionPass(ID) { llvm::initializeMC6809SinkCallArgsPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 sink call arguments"; }

private:
  bool sinkForCall(MachineBasicBlock &MBB, MachineInstr &Call);
  bool collect(MachineInstr &MI, SmallPtrSetImpl<MachineInstr *> &Chain);

  const TargetInstrInfo *TII = nullptr;
  MachineRegisterInfo *MRI = nullptr;
};

} // namespace

// Whether MI may move down to the argument copies, past the frame setup and
// the stack stores, and so may everything it depends on that is not already
// in place. Collects the
// instructions to move.
bool MC6809SinkCallArgs::collect(MachineInstr &MI, SmallPtrSetImpl<MachineInstr *> &Chain) {
  if (Chain.contains(&MI))
    return true;
  if (MI.isCall() || MI.isPHI() || MI.isInlineAsm() || MI.isDebugInstr() || MI.hasUnmodeledSideEffects() || MI.mayStore() || TII->isFrameInstr(MI) || MI.isTerminator())
    return false;
  if (MI.mayLoad() && !MI.isDereferenceableInvariantLoad())
    return false;

  // One virtual register out, used once; physical registers only as dead
  // implicit definitions (the flags most instructions clobber).
  Register Def;
  for (const MachineOperand &MO : MI.operands()) {
    if (!MO.isReg() || !MO.getReg())
      continue;
    if (MO.getReg().isPhysical()) {
      if (MO.isUse() || !MO.isDead())
        return false;
      continue;
    }
    if (MO.isDef()) {
      if (Def)
        return false;
      Def = MO.getReg();
    }
  }
  if (!Def || !MRI->hasOneNonDBGUse(Def))
    return false;

  Chain.insert(&MI);

  // What it reads from the same block, above the frame, moves with it when
  // it can; otherwise it stays where it is, already available.
  for (const MachineOperand &MO : MI.uses()) {
    if (!MO.isReg() || !MO.getReg().isVirtual())
      continue;
    MachineInstr *DefMI = MRI->getVRegDef(MO.getReg());
    if (!DefMI || DefMI->getParent() != MI.getParent())
      continue;
    SmallPtrSet<MachineInstr *, 8> Sub(Chain.begin(), Chain.end());
    if (collect(*DefMI, Sub))
      Chain.insert(Sub.begin(), Sub.end());
  }
  return true;
}

bool MC6809SinkCallArgs::sinkForCall(MachineBasicBlock &MBB, MachineInstr &Call) {
  auto IsArgCopy = [](const MachineInstr &MI) { return MI.isCopy() && MI.getOperand(0).getReg().isPhysical() && MI.getOperand(1).getReg().isVirtual(); };

  // The argument copies, and the first of them: everything moved goes just
  // before it, after the stack stores. And where the call's own sequence
  // starts: only what is above that moves.
  MachineInstr *InsertBefore = nullptr;
  MachineInstr *Start = nullptr;
  SmallVector<MachineInstr *, 4> ArgCopies;
  if (Call.isReturn()) {
    // A jump in tail position opens no frame and stores nothing: its
    // sequence is the argument copies right above it.
    for (MachineBasicBlock::reverse_iterator I(Call.getReverseIterator()), E = MBB.rend(); ++I != E;) {
      if (I->isDebugInstr())
        continue;
      if (!IsArgCopy(*I))
        break;
      InsertBefore = &*I;
      ArgCopies.push_back(&*I);
    }
    Start = InsertBefore;
  } else {
    // The frame setup that opens this call's sequence, in the same block.
    for (MachineBasicBlock::reverse_iterator I(Call.getReverseIterator()), E = MBB.rend(); ++I != E;) {
      if (I->getOpcode() == TII->getCallFrameSetupOpcode()) {
        Start = &*I;
        break;
      }
      if (I->isCall() || I->getOpcode() == TII->getCallFrameDestroyOpcode())
        return false;
    }
    if (!Start)
      return false;
    for (MachineInstr &MI : make_range(std::next(MachineBasicBlock::iterator(Start)), MachineBasicBlock::iterator(Call))) {
      if (!IsArgCopy(MI))
        continue;
      if (!InsertBefore)
        InsertBefore = &MI;
      ArgCopies.push_back(&MI);
    }
  }
  if (!InsertBefore)
    return false;

  SmallPtrSet<MachineInstr *, 8> Chain;
  // The instructions of chains that read nothing defined outside them.
  SmallPtrSet<MachineInstr *, 8> SelfContained;
  for (MachineInstr *Copy : ArgCopies) {
    MachineInstr *DefMI = MRI->getVRegDef(Copy->getOperand(1).getReg());
    if (!DefMI || DefMI->getParent() != &MBB)
      continue;
    // Only what is above the call's sequence: anything already inside it is
    // where the call lowering put it.
    bool Above = false;
    for (MachineInstr &MI : make_range(MBB.begin(), MachineBasicBlock::iterator(Start)))
      if (&MI == DefMI) {
        Above = true;
        break;
      }
    if (!Above)
      continue;
    SmallPtrSet<MachineInstr *, 8> Sub(Chain.begin(), Chain.end());
    if (!collect(*DefMI, Sub))
      continue;
    SmallVector<MachineInstr *, 4> Added;
    for (MachineInstr *MI : Sub)
      if (!Chain.contains(MI))
        Added.push_back(MI);
    bool ReadsOutside = false;
    for (MachineInstr *MI : Added)
      for (const MachineOperand &MO : MI->uses())
        if (MO.isReg() && MO.getReg().isVirtual() && !Sub.contains(MRI->getVRegDef(MO.getReg())))
          ReadsOutside = true;
    Chain.insert(Added.begin(), Added.end());
    if (!ReadsOutside)
      SelfContained.insert(Added.begin(), Added.end());
  }
  if (Chain.empty())
    return false;

  // A moved instruction's dead physical definitions must not land on a value
  // something between its old place and the new one still reads.
  for (MachineInstr *MI : Chain) {
    for (const MachineOperand &MO : MI->operands()) {
      if (!MO.isReg() || !MO.isDef() || !MO.getReg().isPhysical())
        continue;
      for (MachineInstr &Between : make_range(std::next(MachineBasicBlock::iterator(MI)), MachineBasicBlock::iterator(InsertBefore)))
        if (!Chain.contains(&Between) && Between.readsRegister(MO.getReg(), MRI->getTargetRegisterInfo()))
          return false;
    }
  }

  // Move them, the chains that read outside values first and the
  // self-contained ones last, each in its original order, with their debug
  // values.
  SmallVector<MachineInstr *, 8> Order;
  for (bool Last : {false, true})
    for (MachineInstr &MI : make_range(MBB.begin(), MachineBasicBlock::iterator(Start)))
      if (Chain.contains(&MI) && SelfContained.contains(&MI) == Last)
        Order.push_back(&MI);
  for (MachineInstr *MI : Order) {
    Register Def = MI->getOperand(0).getReg();
    SmallVector<MachineInstr *, 2> Dbg;
    for (MachineInstr &U : MRI->use_instructions(Def))
      if (U.isDebugInstr() && U.getParent() == &MBB)
        Dbg.push_back(&U);
    MBB.splice(InsertBefore->getIterator(), &MBB, MI->getIterator());
    for (MachineInstr *D : Dbg)
      MBB.splice(InsertBefore->getIterator(), &MBB, D->getIterator());
    ++NumSunk;
  }
  return true;
}

bool MC6809SinkCallArgs::runOnMachineFunction(MachineFunction &MF) {
  if (!EnableSinkCallArgs || skipFunction(MF.getFunction()))
    return false;
  TII = MF.getSubtarget().getInstrInfo();
  MRI = &MF.getRegInfo();

  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    SmallVector<MachineInstr *, 4> Calls;
    for (MachineInstr &MI : MBB)
      if (MI.isCall())
        Calls.push_back(&MI);
    for (MachineInstr *Call : Calls)
      Changed |= sinkForCall(MBB, *Call);
  }
  return Changed;
}

char MC6809SinkCallArgs::ID = 0;

INITIALIZE_PASS(MC6809SinkCallArgs, DEBUG_TYPE, "MC6809 sink call arguments", false, false)

MachineFunctionPass *llvm::createMC6809SinkCallArgsPass() { return new MC6809SinkCallArgs(); }
