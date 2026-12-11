//===-- MC6809LateOptimization.cpp - MC6809 Late Optimization -------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 late optimization pass.
//
// This pass performs simple optimizations once pseudo-instructions have been
// fully lowered. These optimizations might otherwise increase register pressure
// and cause spills, so they're done opportunistically at the very end.
//
//===----------------------------------------------------------------------===//

#include "MC6809LateOptimization.h"

#include "MC6809.h"
#include "MC6809InstrBuilder.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MC6809ValueTracker.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/ADT/PostOrderIterator.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/ADT/SmallSet.h"
#include "llvm/ADT/Statistic.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/LivePhysRegs.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineJumpTableInfo.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "llvm/Support/CommandLine.h"

#include <array>
#include <optional>

#define DEBUG_TYPE "mc6809-late-opt"

STATISTIC(NumCompareZeroElided, "Redundant compares with zero removed");
STATISTIC(NumCompareZeroShortened, "Compares with zero replaced by a shorter test");
STATISTIC(NumStepsSunk, "Register steps moved down to the test of their register");
STATISTIC(NumConstantResultsInPlace, "Shared result transfers removed, each constant loaded where it is returned");
STATISTIC(NumCarryAsValue, "Carry tests made into a 0/1 byte without branches");
STATISTIC(NumImmediateOpsShortened, "Byte operations with a constant replaced by an inherent one or removed");
STATISTIC(NumPullPushElided, "puls r; pshs r pairs removed where r is rewritten next");
STATISTIC(NumDPReloadsElided, "Redundant direct-page reloads removed");
STATISTIC(NumBytePairsFused, "Byte pairs on one 16-bit location fused into a 16-bit instruction");
STATISTIC(NumDPReloadsHeldOnEntry, "Direct-page reloads of a value held since an earlier block removed");
STATISTIC(NumDPLoadsMovedToPredecessors, "Direct-page loads at the head of a block moved to the predecessors that lack the value");
STATISTIC(NumDPReloadsToTransfer, "Direct-page reloads replaced by a transfer from the storing register");
STATISTIC(NumDeadDPStores, "Dead stores to direct-page registers removed");
STATISTIC(NumDPByteReloadsElided, "Direct-page byte reloads of a register's own byte removed");
STATISTIC(NumLEAIntoLoad, "lea r,d; ld ,r folded to ld d,b");
STATISTIC(NumMemoryRMW, "ld; op; st of one byte folded to a memory operation");
STATISTIC(NumPostIncLeaAfter, "op ,r; lea r k,r folded to op ,r+");
STATISTIC(NumPostIncLeaBefore, "lea r k,r; op -k,r folded to op ,r+");
static cl::opt<bool> EnablePreDecFold("mc6809-pre-dec-fold", cl::init(true), cl::Hidden, cl::desc("Fold a step back of an index register into the access after it"));
STATISTIC(NumPreDecLeaBefore, "Steps back of an index register folded into the access after them");
STATISTIC(NumWalkingCompare, "Successor pointer steps folded into a walking compare");
STATISTIC(NumWalkingCompensation, "Compensating lea inserted on the taken path of a walking compare");
STATISTIC(NumDiamondHoist, "Diamond false-arm loads hoisted");
STATISTIC(NumConstantsHoisted, "Constant loads moved ahead of a flag producer to free its flags");
STATISTIC(NumConstantReloadsElided, "Loads of a constant the register already holds removed");
STATISTIC(NumDirectPageLoadsOfConstants, "Loads from a direct-page register of known bytes turned into loads of a number");
STATISTIC(NumConstantStoresElided, "Direct-page clears, stores and loads of a constant already in place removed");
STATISTIC(NumConstantTransfersFolded, "ldd #k; tfr d,r folded to a load of r");
STATISTIC(NumConstantTransfersElided, "Transfers to a register that already had the number removed");
STATISTIC(NumTransfersThroughDFolded, "Number of transfers through D made direct");
STATISTIC(NumTableJumps, "Table entries read into X for a call or jump read by the call or jump itself");
STATISTIC(NumLaterTransfersReloaded, "Second and later transfers of a word loaded into D done without D");
STATISTIC(NumDPLoadsFedByPredecessors, "Direct-page loads replaced by a transfer in a predecessor that stored the value");
STATISTIC(NumFetchesThroughReader, "Words fetched into a direct-page register through the register that reads them next");
STATISTIC(NumConstantLoadsNarrowed, "16-bit constant loads narrowed to the byte that differs");

using namespace llvm;

static cl::opt<bool> EnablePullPush("mc6809-enable-late-pullpush", cl::init(true), cl::Hidden, cl::desc("Remove a puls r; pshs r pair when r is loaded whole next"));

static cl::opt<bool> EnableDiamondFalseLoad("mc6809-enable-diamond-false-load", cl::init(true), cl::Hidden, cl::desc("Load a compare result's false value ahead of the compare"));

static cl::opt<bool> EnableKnownConstants("mc6809-enable-known-constants", cl::init(true), cl::Hidden, cl::desc("Remove a load of a constant the register already holds"));

namespace {

// A direct-page register and the machine register that holds its value.
struct HeldSlot {
  MCPhysReg Slot;
  MCPhysReg Reg;
  bool operator==(const HeldSlot &O) const { return Slot == O.Slot && Reg == O.Reg; }
};

class MC6809LateOptimization : public MachineFunctionPass {
public:
  static char ID;

  MC6809LateOptimization() : MachineFunctionPass(ID) { llvm::initializeMC6809LateOptimizationPass(*PassRegistry::getPassRegistry()); }

  bool runOnMachineFunction(MachineFunction &MF) override;
  bool elideKnownConstants(MachineFunction &MF) const;
  bool removeEmptyBlocks(MachineFunction &MF) const;
  bool elidePullPush(MachineBasicBlock &MBB) const;
  bool narrowZeroExtendedTest(MachineBasicBlock &MBB) const;
  bool sinkStepToTest(MachineBasicBlock &MBB) const;
  bool elideCompareZero(MachineBasicBlock &MBB) const;
  bool shortenCompareZero(MachineBasicBlock &MBB) const;
  bool jumpThroughTableEntry(MachineBasicBlock &MBB) const;
  bool shortenImmediateOps(MachineBasicBlock &MBB) const;
  bool carryAsValue(MachineFunction &MF) const;
  bool constantResultInPlace(MachineFunction &MF) const;
  bool fuseBytePairs(MachineBasicBlock &MBB) const;
  bool elideRedundantLoad(MachineBasicBlock &MBB, ArrayRef<HeldSlot> HeldOnEntry = {}) const;
  bool elideLoadsHeldOnEntry(MachineFunction &MF) const;
  bool elideDeadDPStore(MachineBasicBlock &MBB) const;
  bool foldLEAIntoLoad(MachineBasicBlock &MBB) const;
  bool formPostIncrement(MachineBasicBlock &MBB) const;
  bool formWalkingCompareBranch(MachineBasicBlock &MBB) const;
  bool hoistDiamondFalseLoad(MachineBasicBlock &MBB) const;
  bool foldMemoryRMW(MachineBasicBlock &MBB) const;
  bool likelyTargetFirst(MachineBasicBlock &MBB) const;
};
} // namespace

bool MC6809LateOptimization::runOnMachineFunction(MachineFunction &MF) {
  // A constant gone from between a value and its test leaves the test next
  // to what set the flags, so this goes first.
  bool Changed = elideKnownConstants(MF);
  for (MachineBasicBlock &MBB : MF) {
    Changed |= elidePullPush(MBB);
    // First, so that the byte test it makes can be found redundant.
    Changed |= narrowZeroExtendedTest(MBB);
    Changed |= sinkStepToTest(MBB);
    Changed |= elideCompareZero(MBB);
    // The pairs first, so that the reload elision sees the 16-bit loads
    // and stores they make.
    Changed |= fuseBytePairs(MBB);
    Changed |= elideRedundantLoad(MBB);
    Changed |= elideDeadDPStore(MBB);
    // A dead store gone from between two halves leaves a pair.
    Changed |= fuseBytePairs(MBB);
    Changed |= foldLEAIntoLoad(MBB);
    // A step folded into the access ahead of it no longer stands between
    // a value stored and the test of it (`std ,x++ ; bne`).
    if (formPostIncrement(MBB)) {
      Changed = true;
      elideCompareZero(MBB);
    }
    Changed |= formWalkingCompareBranch(MBB);
    Changed |= hoistDiamondFalseLoad(MBB);
    Changed |= foldMemoryRMW(MBB);
  }
  // After the blocks have each been done, so that the pairs are fused.
  Changed |= elideLoadsHeldOnEntry(MF);
  // Once more, for the constants the block passes moved.
  Changed |= elideKnownConstants(MF);
  Changed |= carryAsValue(MF);
  Changed |= constantResultInPlace(MF);
  // Last, so that everything above sees a compare with zero as one.
  for (MachineBasicBlock &MBB : MF) {
    Changed |= shortenImmediateOps(MBB);
    Changed |= shortenCompareZero(MBB);
    Changed |= jumpThroughTableEntry(MBB);
  }
  if (Changed)
    removeEmptyBlocks(MF);
  // With the blocks that are going gone: which block follows which decides
  // whether a block ends in two branches.
  for (MachineBasicBlock &MBB : MF)
    Changed |= likelyTargetFirst(MBB);
  return Changed;
}

// A block that ends in a conditional branch and a jump, neither of them to
// the block laid out after it, runs the jump whenever the conditional branch
// is not taken:
//     bne Report ; bra Next
// costs the likely path a `bra` (3 cycles) that
//     beq Next ; bra Report
// does not, at the same size. Block placement puts the likelier target on
// the conditional branch, except in a function optimized for size, where it
// leaves the branches as they were written so that a linker which folds
// identical code finds more of it. Nothing folds code here, so the same is
// done for every function.
bool MC6809LateOptimization::likelyTargetFirst(MachineBasicBlock &MBB) const {
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  MachineBasicBlock *TBB = nullptr, *FBB = nullptr;
  SmallVector<MachineOperand, 4> Cond;
  if (TII.analyzeBranch(MBB, TBB, FBB, Cond) || !TBB || !FBB || TBB == FBB || Cond.empty())
    return false;
  if (MBB.isLayoutSuccessor(TBB) || MBB.isLayoutSuccessor(FBB))
    return false;
  auto T = find(MBB.successors(), TBB), F = find(MBB.successors(), FBB);
  if (T == MBB.succ_end() || F == MBB.succ_end() || MBB.getSuccProbability(F) <= MBB.getSuccProbability(T))
    return false;
  if (TII.reverseBranchCondition(Cond))
    return false;
  DebugLoc DL = MBB.findBranchDebugLoc();
  TII.removeBranch(MBB);
  TII.insertBranch(MBB, FBB, TBB, Cond, DL);
  return true;
}

// A block left with nothing in it (its one constant load was already held)
// is still a branch target, and still jumped over:
//     beq L1 ; clrb ; bra L2 ; L1: ; L2:
// Whatever reaches such a block goes to the block after it instead, and the
// block goes. A jump left pointing at the next block goes too, and so does
// a conditional branch that has nowhere else to go:
//     beq L2 ; clrb ; L2:
bool MC6809LateOptimization::removeEmptyBlocks(MachineFunction &MF) const {
  bool Changed = false;
  auto IsEmpty = [](const MachineBasicBlock &MBB) { return all_of(MBB, [](const MachineInstr &MI) { return MI.isDebugInstr(); }); };
  for (MachineBasicBlock &MBB : make_early_inc_range(MF)) {
    MachineBasicBlock *Next = MBB.getNextNode();
    if (&MBB == &MF.front() || !Next || !IsEmpty(MBB) || MBB.succ_size() != 1 || *MBB.succ_begin() != Next || MBB.isEHPad() || MBB.hasAddressTaken())
      continue;
    SmallVector<MachineBasicBlock *, 4> Preds(MBB.predecessors());
    for (MachineBasicBlock *P : Preds)
      P->ReplaceUsesOfBlockWith(&MBB, Next);
    if (MachineJumpTableInfo *JTI = MF.getJumpTableInfo())
      JTI->ReplaceMBBInJumpTables(&MBB, Next);
    // What was live into the empty block is live into the next one, or
    // could not have got there.
    MBB.removeSuccessor(Next);
    MBB.eraseFromParent();
    Changed = true;
  }
  if (!Changed)
    return false;
  for (MachineBasicBlock &MBB : MF) {
    MachineBasicBlock *Next = MBB.getNextNode();
    if (!Next)
      continue;
    // Peel branches to the next block off the end: first a jump, then a
    // conditional branch that now has the same target as falling through.
    while (true) {
      auto Last = MBB.getLastNonDebugInstr();
      if (Last == MBB.end() || !Last->isBranch() || Last->isIndirectBranch())
        break;
      bool ToNext = false;
      if (Last->isUnconditionalBranch())
        ToNext = Last->getNumOperands() >= 1 && Last->getOperand(0).isMBB() && Last->getOperand(0).getMBB() == Next;
      else if (Last->isConditionalBranch())
        ToNext = Last->getNumOperands() >= 2 && Last->getOperand(1).isMBB() && Last->getOperand(1).getMBB() == Next;
      if (!ToNext)
        break;
      Last->eraseFromParent();
    }
  }
  return true;
}

// Two staged operations in a row each save the accumulator they borrow and
// put it back, so between them it is pulled and at once pushed again:
//     pshs d ; ldd <a ; ... ; std <a ; puls d
//     pshs d ; ldd <b ; ... ; std <b ; puls d
// A pull followed by a push of the same register leaves the stack as it was
// and only reloads the register, so when the next instruction is a load of
// all of it that does not read it the pair does nothing and both go. The first
// save then covers both operations. (Pull and push leave CC alone.)
bool MC6809LateOptimization::elidePullPush(MachineBasicBlock &MBB) const {
  if (!EnablePullPush)
    return false;
  const TargetRegisterInfo &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  // The one register a PULSs or PSHSs names, if it names just one.
  auto SoleReg = [](const MachineInstr &MI) -> Register {
    Register R;
    for (const MachineOperand &MO : MI.explicit_operands()) {
      if (!MO.isReg())
        return Register();
      if (R)
        return Register();
      R = MO.getReg();
    }
    return R;
  };
  // The register a load writes whole, from its opcode. Not an implicit def:
  // a byte operation can carry an implicit def of D while writing one half.
  auto LoadedReg = [](const MachineInstr &MI) -> Register {
    if (auto LS = MC6809InstrInfo::getIdxLoadStore(MI.getOpcode()); LS && !LS->IsStore)
      return LS->Value;
    if (auto LS = MC6809InstrInfo::getDirLoadStore(MI.getOpcode()); LS && !LS->IsStore)
      return LS->Value;
    switch (MI.getOpcode()) {
    case MC6809::LDAi8:
    case MC6809::LDAe:
      return MC6809::AA;
    case MC6809::LDBi8:
    case MC6809::LDBe:
      return MC6809::AB;
    case MC6809::LDDi16:
      return MC6809::AD;
    case MC6809::LDXi16:
      return MC6809::IX;
    case MC6809::LDYi16:
      return MC6809::IY;
    case MC6809::LDUi16:
      return MC6809::SU;
    default:
      return Register();
    }
  };
  auto NextReal = [&](MachineBasicBlock::iterator I) {
    for (++I; I != MBB.end() && I->isDebugInstr(); ++I)
      ;
    return I;
  };
  bool Changed = false;
  for (MachineBasicBlock::iterator I = MBB.begin(); I != MBB.end();) {
    MachineInstr &Pull = *I;
    MachineBasicBlock::iterator PushI = NextReal(I);
    if (Pull.getOpcode() != MC6809::PULSs || PushI == MBB.end() || PushI->getOpcode() != MC6809::PSHSs) {
      ++I;
      continue;
    }
    Register R = SoleReg(Pull);
    MachineBasicBlock::iterator NextI = NextReal(PushI);
    if (!R || R == MC6809::CC || SoleReg(*PushI) != R || NextI == MBB.end() || !LoadedReg(*NextI) || !TRI.isSuperRegisterEq(R, LoadedReg(*NextI)) || NextI->readsRegister(R, &TRI)) {
      ++I;
      continue;
    }
    MachineBasicBlock::iterator After = std::next(PushI);
    PushI->eraseFromParent();
    Pull.eraseFromParent();
    I = After;
    ++NumPullPushElided;
    Changed = true;
  }
  return Changed;
}

using MC6809::FlagRegs;
using MC6809::FlagUse;
using MC6809::flagUseAfter;

// A byte loaded, changed and stored back to the same place, with the
// accumulator dead after, is one memory operation:
//     ldb 4,x ; andb #$f0 ; stb 4,x   ->   aim #$f0,4,x     (6309: and/or/eor)
//     ldb <v  ; incb      ; stb <v    ->   inc <v           (inc/dec, either CPU)
// The memory forms set N, Z and V as the store did (and leave C, as the
// logical immediates and inc/dec do); `add #1`/`sub #1` set C where inc/dec
// do not, so those fold only where C is dead. Indexed, direct-page and
// extended forms; not a volatile access.
bool MC6809LateOptimization::foldMemoryRMW(MachineBasicBlock &MBB) const {
  MachineFunction &MF = *MBB.getParent();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  bool Is6309 = MF.getSubtarget<MC6809Subtarget>().has6309();
  if (!MF.getRegInfo().tracksLiveness())
    return false;
  enum class Op { None, And, Or, Eor, Inc, Dec, Rol, Ror, Asl, Asr, Lsr, Neg, Com };
  // The access's form: indexed (with its IdxForm), direct page or extended.
  enum class Kind { None, Idx, Dir, Ext };
  auto Access = [&](const MachineInstr &MI, bool Store, Register &R, MC6809::IdxForm &F) {
    if (auto LS = MC6809InstrInfo::getIdxLoadStore(MI.getOpcode()); LS && LS->IsStore == Store) {
      R = LS->Value;
      F = *MC6809InstrInfo::getIdxForm(MI.getOpcode());
      return Kind::Idx;
    }
    if (auto LS = MC6809InstrInfo::getDirLoadStore(MI.getOpcode()); LS && LS->IsStore == Store) {
      R = LS->Value;
      return Kind::Dir;
    }
    switch (MI.getOpcode()) {
    case MC6809::LDAe:
      R = MC6809::AA;
      return Store ? Kind::None : Kind::Ext;
    case MC6809::LDBe:
      R = MC6809::AB;
      return Store ? Kind::None : Kind::Ext;
    case MC6809::STAe:
      R = MC6809::AA;
      return Store ? Kind::Ext : Kind::None;
    case MC6809::STBe:
      R = MC6809::AB;
      return Store ? Kind::Ext : Kind::None;
    default:
      return Kind::None;
    }
  };
  // The operation on R, its immediate for and/or/eor, and whether the
  // memory form sets C differently (add/sub #1 against inc/dec).
  auto Operation = [&](const MachineInstr &MI, Register R, int64_t &Imm, bool &SetsC) {
    bool A = R == MC6809::AA;
    unsigned O = MI.getOpcode();
    SetsC = false;
    auto ImmIs = [&](int64_t V) { return MI.getOperand(0).isImm() && MI.getOperand(0).getImm() == V; };
    if (O == (A ? MC6809::INCAa : MC6809::INCBa))
      return Op::Inc;
    if (O == (A ? MC6809::DECAa : MC6809::DECBa))
      return Op::Dec;
    if (O == (A ? MC6809::ADDAi8 : MC6809::ADDBi8) && ImmIs(1)) {
      SetsC = true;
      return Op::Inc;
    }
    if (O == (A ? MC6809::SUBAi8 : MC6809::SUBBi8) && ImmIs(1)) {
      SetsC = true;
      return Op::Dec;
    }
    if (O == (A ? MC6809::ROLAa : MC6809::ROLBa))
      return Op::Rol;
    if (O == (A ? MC6809::RORAa : MC6809::RORBa))
      return Op::Ror;
    if (O == (A ? MC6809::ASLAa : MC6809::ASLBa))
      return Op::Asl;
    if (O == (A ? MC6809::ASRAa : MC6809::ASRBa))
      return Op::Asr;
    if (O == (A ? MC6809::LSRAa : MC6809::LSRBa))
      return Op::Lsr;
    if (O == (A ? MC6809::NEGAa : MC6809::NEGBa))
      return Op::Neg;
    if (O == (A ? MC6809::COMAa : MC6809::COMBa))
      return Op::Com;
    if (!Is6309 || !MI.getOperand(0).isImm())
      return Op::None;
    Imm = MI.getOperand(0).getImm();
    if (O == (A ? MC6809::ANDAi8 : MC6809::ANDBi8))
      return Op::And;
    if (O == (A ? MC6809::ORAi8 : MC6809::ORBi8))
      return Op::Or;
    if (O == (A ? MC6809::EORAi8 : MC6809::EORBi8))
      return Op::Eor;
    return Op::None;
  };
  auto NextReal = [&](MachineBasicBlock::iterator It) {
    for (++It; It != MBB.end() && It->isDebugInstr(); ++It)
      ;
    return It;
  };
  auto ReadLater = [&](MachineBasicBlock::iterator After, Register R) {
    LivePhysRegs Live(TRI);
    Live.addLiveOuts(MBB);
    for (auto It = MBB.end(); It != After;)
      Live.stepBackward(*--It);
    return !Live.available(MF.getRegInfo(), R);
  };

  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &Ld = *It++;
    Register R;
    MC6809::IdxForm LF{}, SF{};
    Kind K = Access(Ld, false, R, LF);
    if (K == Kind::None || (R != MC6809::AA && R != MC6809::AB) || MC6809InstrInfo::hasOrderedMemOperand(Ld))
      continue;
    auto OIt = NextReal(Ld.getIterator());
    if (OIt == MBB.end())
      continue;
    int64_t Imm = 0;
    bool SetsC;
    Op O = Operation(*OIt, R, Imm, SetsC);
    if (O == Op::None)
      continue;
    auto SIt = NextReal(OIt);
    if (SIt == MBB.end())
      continue;
    MachineInstr &St = *SIt;
    Register SR;
    if (Access(St, true, SR, SF) != K || SR != R || (K == Kind::Idx && SF != LF) || MC6809InstrInfo::hasOrderedMemOperand(St))
      continue;
    // The same address: the explicit operands of the load and the store
    // name it (for a direct-page register, as a plain and an undef use).
    unsigned NL = Ld.getNumExplicitOperands(), NS = St.getNumExplicitOperands();
    if (NL != NS)
      continue;
    bool Same = true;
    for (unsigned I = 0; I < NL && Same; ++I) {
      const MachineOperand &A = Ld.getOperand(I), &B = St.getOperand(I);
      if (A.isReg() && B.isReg())
        Same = A.getReg() == B.getReg();
      else
        Same = A.isIdenticalTo(B);
    }
    if (!Same)
      continue;
    auto After = std::next(SIt);
    if (ReadLater(After, R) || (SetsC && ReadLater(After, MC6809::C)))
      continue;
    // The store set V clear; the memory form leaves V as the operation
    // makes it (N xor C after a rotate or shift left, overflow after an
    // increment, and so on). So V must not be read afterwards.
    if (flagUseAfter(MBB, St, TRI).Named & MC6809CC::FlagV)
      continue;
    struct Forms {
      Op O;
      unsigned Idx, Dir, Ext;
    };
    static const Forms Table[] = {
        {Op::And, MC6809::AIMii_o0, MC6809::AIMid, MC6809::AIMie}, {Op::Or, MC6809::OIMii_o0, MC6809::OIMid, MC6809::OIMie}, {Op::Eor, MC6809::EIMii_o0, MC6809::EIMid, MC6809::EIMie}, {Op::Inc, MC6809::INCi_o0, MC6809::INCd, MC6809::INCe},
        {Op::Dec, MC6809::DECi_o0, MC6809::DECd, MC6809::DECe},    {Op::Rol, MC6809::ROLi_o0, MC6809::ROLd, MC6809::ROLe},   {Op::Ror, MC6809::RORi_o0, MC6809::RORd, MC6809::RORe},    {Op::Asl, MC6809::ASLi_o0, MC6809::ASLd, MC6809::ASLe},
        {Op::Asr, MC6809::ASRi_o0, MC6809::ASRd, MC6809::ASRe},    {Op::Lsr, MC6809::LSRi_o0, MC6809::LSRd, MC6809::LSRe},   {Op::Neg, MC6809::NEGi_o0, MC6809::NEGd, MC6809::NEGe},    {Op::Com, MC6809::COMi_o0, MC6809::COMd, MC6809::COMe},
    };
    const Forms *F = nullptr;
    for (const Forms &Each : Table)
      if (Each.O == O)
        F = &Each;
    unsigned NewOpc = !F ? 0 : K == Kind::Idx ? MC6809InstrInfo::getIdxSibling(F->Idx, LF) : K == Kind::Dir ? F->Dir : F->Ext;
    bool HasImm = O == Op::And || O == Op::Or || O == Op::Eor;
    if (!NewOpc)
      continue;
    MachineInstrBuilder New = BuildMI(MBB, St, St.getDebugLoc(), TII.get(NewOpc));
    // The indexed forms take the immediate first (`aim #v,o,r`); the direct
    // and extended forms take it after the address (`(ins addr, val)`).
    if (HasImm && K == Kind::Idx)
      New.addImm(Imm & 0xFF);
    for (unsigned I = 0; I < NL; ++I)
      New.add(Ld.getOperand(I)); // the load's: a plain read of the address
    if (HasImm && K != Kind::Idx)
      New.addImm(Imm & 0xFF);
    for (const MachineOperand &MO : St.implicit_operands())
      if (MO.isReg() && MO.isDef() && !TRI.regsOverlap(MO.getReg(), MC6809::CC))
        New.add(MO); // the direct-page register the store writes
    New.cloneMergedMemRefs({&Ld, &St});
    if (It == OIt || It == SIt)
      It = std::next(SIt);
    Ld.eraseFromParent();
    OIt->eraseFromParent();
    St.eraseFromParent();
    ++NumMemoryRMW;
    Changed = true;
  }
  return Changed;
}

// The register a LEA{X,Y,U} of the `k,r` (o5) form steps, and k, when it
// steps its own base register (`leax 1,x`); an invalid register otherwise.
static Register leaSelfStep(const MachineInstr &MI, int &K) {
  switch (MI.getOpcode()) {
  case MC6809::LEAXi_o5:
  case MC6809::LEAYi_o5:
  case MC6809::LEAUi_o5:
    break;
  default:
    return Register();
  }
  // Operands: (imm, base); the stepped register is the descriptor's def.
  const MachineOperand &Off = MI.getOperand(0);
  if (!(Off.isImm() || Off.isCImm()) || !MI.getOperand(1).isReg())
    return Register();
  Register Stepped = MI.getOpcode() == MC6809::LEAXi_o5 ? MC6809::IX : MI.getOpcode() == MC6809::LEAYi_o5 ? MC6809::IY : MC6809::SU;
  if (MI.getOperand(1).getReg() != Stepped)
    return Register();
  K = Off.isImm() ? Off.getImm() : Off.getCImm()->getSExtValue();
  return Stepped;
}

// An indexed access `op off,r` (o0, or o5 with an immediate): its base and
// offset.
static bool indexedBaseOffset(const MachineInstr &MI, Register &Base, int &Off) {
  int64_t O;
  bool Found = MC6809InstrInfo::getIdxBaseOffset(MI, Base, O);
  Off = static_cast<int>(O);
  return Found;
}

// Fold a step of an index register into the access it belongs with:
//   op ,r ; lea r k,r      ->  op ,r+   (k = the access width)
// and the other order, which is how selection leaves a read it has folded
// into an instruction below the pointer's step (`ldb ,x+ ; leay 1,y ; cmpb
// -1,y` for two strings compared in step):
//   lea r k,r ; op -k,r    ->  op ,r+
// (A step back read at the stepped address, `lea r -k,r ; op ,r`, becomes
// `op ,-r`: below.)
// The step's own Z (LEAX/LEAY set it) must be dead, and the access must
// neither write the register it steps (`ldx ,x+` is not `ldx ,x ; leax
// 2,x`) nor read its value as an operand: the 6809 steps the register
// before the operation, so `stx ,x++` stores the stepped X and `cmpx ,x++`
// compares it.
// Does MI read R other than as its indexed base -- as an implicit operand
// (the stored register of STX, the compared register of CMPX)?
static bool readsAsValue(const MachineInstr &MI, Register R) {
  for (const MachineOperand &MO : MI.implicit_operands())
    if (MO.isReg() && MO.isUse() && MO.getReg() == R)
      return true;
  // The index-register stores and compares read their register whether or
  // not an expander spelled that out.
  switch (MI.getOpcode()) {
  case MC6809::STXi_o0:
  case MC6809::STXi_o5:
  case MC6809::CMPXi_o0:
  case MC6809::CMPXi_o5:
    return R == MC6809::IX;
  case MC6809::STYi_o0:
  case MC6809::STYi_o5:
  case MC6809::CMPYi_o0:
  case MC6809::CMPYi_o5:
    return R == MC6809::IY;
  case MC6809::STUi_o0:
  case MC6809::STUi_o5:
  case MC6809::CMPUi_o0:
  case MC6809::CMPUi_o5:
    return R == MC6809::SU;
  default:
    return false;
  }
}

// A search loop compares through its pointer and steps it afterwards, on
// the way round:
//     ldb ,x ; cmpb ,y ; bne FOUND     (this block)
//     ... ; leax 1,x ; leay 1,y ; ...  (the sole fall-through successor)
// Each step folds into the access it belongs with (`ldb ,x+ ; cmpb ,y+`)
// when the successor is reached from here alone: the compare's step, and
// the steps of the accesses just before the compare (the loads that feed
// it), wherever the step sits among the successor's first instructions,
// provided nothing between the access and its step touches the register.
// On the branch-taken path the register is then one step ahead; if it is
// live there, that path gets `lea r -k,r` at its start -- on a block of its
// own when the taken block is reached from elsewhere too -- provided
// nothing there reads the flags before writing them (LEAX sets Z).
bool MC6809LateOptimization::formWalkingCompareBranch(MachineBasicBlock &MBB) const {
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  auto FirstTerm = MBB.getFirstTerminator();
  if (FirstTerm == MBB.begin() || FirstTerm == MBB.end())
    return false;
  // Terminators: one conditional branch, then optionally an unconditional
  // one (or fall-through). Taken and not-taken successors.
  MachineInstr &Bcc = *FirstTerm;
  if (!Bcc.isConditionalBranch() || !Bcc.getOperand(1).isMBB())
    return false;
  MachineBasicBlock *Taken = Bcc.getOperand(1).getMBB();
  MachineBasicBlock *Through = nullptr;
  auto Next = std::next(FirstTerm);
  if (Next == MBB.end()) {
    // Fall-through: the layout successor.
    auto LI = std::next(MBB.getIterator());
    if (LI == MBB.getParent()->end() || !MBB.isSuccessor(&*LI))
      return false;
    Through = &*LI;
  } else if (Next->isUnconditionalBranch() && Next->getOperand(0).isMBB() && std::next(Next) == MBB.end()) {
    Through = Next->getOperand(0).getMBB();
  } else {
    return false;
  }
  if (Through == Taken || Through->pred_size() != 1)
    return false;
  // The candidates: the compare (last non-terminator) and the indexed
  // accesses just before it, each through X, Y or U at offset 0, neither
  // writing nor reading its base as a value.
  SmallVector<MachineInstr *, 4> Cands;
  for (auto It = std::prev(FirstTerm);; --It) {
    Register Base;
    int Off;
    if (It->isDebugInstr()) {
      if (It == MBB.begin())
        break;
      continue;
    }
    if (!indexedBaseOffset(*It, Base, Off) || Off != 0 || (Base != MC6809::IX && Base != MC6809::IY && Base != MC6809::SU) || It->modifiesRegister(Base, &TRI) || readsAsValue(*It, Base))
      break;
    Cands.push_back(&*It);
    if (It == MBB.begin() || Cands.size() == 4)
      break;
  }
  if (Cands.empty())
    return false;
  // The successor's head: where the steps may sit.
  SmallVector<MachineInstr *, 8> Head;
  for (MachineInstr &MI : *Through) {
    if (MI.isDebugInstr())
      continue;
    if (MI.isTerminator() || MI.isCall() || Head.size() == 8)
      break;
    Head.push_back(&MI);
  }
  bool Changed = false;
  MachineBasicBlock *CompDest = nullptr; // where compensations go
  SmallVector<Register, 2> Done;
  for (MachineInstr *Acc : Cands) {
    Register Base;
    int Off;
    indexedBaseOffset(*Acc, Base, Off);
    // Not the stack pointer: moving a step of S changes the offset of every
    // S-relative access and the frame's CFI, which this rewrite does not
    // model.
    if (Base == MC6809::SS || llvm::is_contained(Done, Base))
      continue;
    // Its step in the head.
    MachineInstr *Step = nullptr;
    int K = 0;
    for (MachineInstr *MI : Head)
      if (leaSelfStep(*MI, K) == Base) {
        Step = MI;
        break;
      }
    if (!Step || K <= 0)
      continue;
    unsigned IncOpc = MC6809InstrInfo::getPostIncrementOpcode(Acc->getOpcode(), K);
    if (!IncOpc)
      continue;
    // Nothing between the access and its step may touch the register.
    bool Touched = false;
    for (auto It = std::next(Acc->getIterator()); It != MBB.end(); ++It)
      if (It->readsRegister(Base, &TRI) || It->modifiesRegister(Base, &TRI)) {
        Touched = true;
        break;
      }
    for (MachineInstr *MI : Head) {
      if (MI == Step)
        break;
      if (MI->readsRegister(Base, &TRI) || MI->modifiesRegister(Base, &TRI))
        Touched = true;
    }
    if (Touched)
      continue;
    // The step's own Z must be dead where it was.
    if (Through->computeRegisterLiveness(&TRI, MC6809::Z, MachineBasicBlock::const_iterator(std::next(Step->getIterator()))) != MachineBasicBlock::LQR_Dead)
      continue;
    // The taken path: the register either dead there, or compensated at
    // its start.
    bool NeedCompensation = false;
    for (const auto &LI : Taken->liveins())
      if (TRI.regsOverlap(LI.PhysReg, Base))
        NeedCompensation = true;
    if (NeedCompensation) {
      // Nothing on the taken path may read a flag before it is written (the
      // compensating LEA sets Z); stop at the first flag def.
      bool FlagRead = false;
      for (const MachineInstr &MI : *(CompDest ? CompDest : Taken)) {
        if (MI.isDebugInstr())
          continue;
        for (Register F : {MC6809::N, MC6809::Z, MC6809::V, MC6809::C})
          if (MI.readsRegister(F, &TRI))
            FlagRead = true;
        if (FlagRead || MI.modifiesRegister(MC6809::Z, &TRI))
          break;
      }
      if (FlagRead)
        continue;
      // Compensating LEA at the head of the taken block, or on a block of
      // its own on the edge when the taken block is reached from elsewhere.
      if (!CompDest) {
        CompDest = Taken;
        if (Taken->pred_size() != 1) {
          CompDest = MBB.SplitCriticalEdge(Taken, *const_cast<MC6809LateOptimization *>(this));
          if (!CompDest)
            return Changed;
        }
      }
      unsigned LeaOpc;
      switch (Base) {
      case MC6809::IX:
        LeaOpc = MC6809::LEAXi_o5;
        break;
      case MC6809::IY:
        LeaOpc = MC6809::LEAYi_o5;
        break;
      case MC6809::SU:
        LeaOpc = MC6809::LEAUi_o5;
        break;
      default:
        llvm_unreachable("walking access through a non-index register");
      }
      auto At = CompDest->begin();
      while (At != CompDest->end() && At->isDebugInstr())
        ++At;
      ++NumWalkingCompensation;
      BuildMI(*CompDest, At, Bcc.getDebugLoc(), TII.get(LeaOpc)).addImm(-K).addReg(Base);
    }
    // Rewrite the access and drop the step.
    for (unsigned I = 0; I < Acc->getNumOperands(); ++I)
      if (Acc->getOperand(I).isImm() || Acc->getOperand(I).isCImm()) {
        Acc->removeOperand(I);
        break;
      }
    Acc->setDesc(TII.get(IncOpc));
    llvm::erase(Head, Step);
    Step->eraseFromParent();
    Done.push_back(Base);
    ++NumWalkingCompare;
    Changed = true;
  }
  return Changed;
}

// A materialised compare result is a diamond of two immediate loads:
//     cmpx #n ; beq T      (this block)
//     ldb #0 ; bra J       (F: the fall-through, reached from here alone)
//   T: ldb #1              (reached from here alone, falls into J)
//   J:
// The false load moves ahead of the flag producer, whose flags overwrite
// the load's, and the branch inverts over the true load:
//     ldb #0 ; cmpx #n ; bne J ; ldb #1 ; J:
// One conditional branch instead of a conditional and an unconditional,
// and a block fewer. Only when the register the loads write is free across
// the producer: not read or written by it, and not live before it -- known
// here, after allocation (a byte compare `cmpb` uses B itself; the value
// would then have to go elsewhere).
bool MC6809LateOptimization::hoistDiamondFalseLoad(MachineBasicBlock &MBB) const {
  if (!EnableDiamondFalseLoad)
    return false;
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  auto ImmLoadReg = [](const MachineInstr &MI) -> Register {
    switch (MI.getOpcode()) {
    case MC6809::LDAi8:
      return MC6809::AA;
    case MC6809::LDBi8:
      return MC6809::AB;
    case MC6809::LDEi8:
      return MC6809::AE;
    case MC6809::LDFi8:
      return MC6809::AF;
    default:
      return Register();
    }
  };
  // This block: flag producer, then one conditional branch, no unconditional.
  auto Term = MBB.getFirstTerminator();
  if (Term == MBB.end() || Term == MBB.begin() || !Term->isConditionalBranch() || std::next(Term) != MBB.end() || !Term->getOperand(1).isMBB())
    return false;
  MachineInstr &Bcc = *Term;
  // The instruction above the branch, debug values apart.
  auto ProducerIt = Term;
  do {
    if (ProducerIt == MBB.begin())
      return false;
    --ProducerIt;
  } while (ProducerIt->isDebugInstr());
  MachineInstr &Producer = *ProducerIt;
  // The producer must define every flag the branch could read (a load's
  // own N/Z/V must not leak through) -- a compare or test, not a LEA.
  for (Register F : {MC6809::N, MC6809::Z, MC6809::V})
    if (!Producer.modifiesRegister(F, &TRI))
      return false;
  MachineBasicBlock *T = Bcc.getOperand(1).getMBB();
  MachineBasicBlock *F = MBB.getNextNode();
  if (!F || F == T || !MBB.isSuccessor(F) || F->pred_size() != 1 || T->pred_size() != 1 || F->getNextNode() != T)
    return false;
  MachineBasicBlock *J = T->getNextNode();
  if (!J || T->succ_size() != 1 || !T->isSuccessor(J) || F->succ_size() != 1 || !F->isSuccessor(J))
    return false;
  // F: `ld r #k1 ; bra J`. T: `ld r #k2` (falls through).
  auto FI = F->begin(), TI = T->begin();
  while (FI != F->end() && FI->isDebugInstr())
    ++FI;
  while (TI != T->end() && TI->isDebugInstr())
    ++TI;
  if (FI == F->end() || TI == T->end())
    return false;
  MachineInstr &FalseLoad = *FI, &TrueLoad = *TI;
  Register R = ImmLoadReg(FalseLoad);
  if (!R || ImmLoadReg(TrueLoad) != R)
    return false;
  auto FNext = std::next(FI);
  while (FNext != F->end() && FNext->isDebugInstr())
    ++FNext;
  if (FNext == F->end() || !FNext->isUnconditionalBranch() || !FNext->getOperand(0).isMBB() || FNext->getOperand(0).getMBB() != J || std::next(FNext) != F->end())
    return false;
  auto TNext = std::next(TI);
  while (TNext != T->end() && TNext->isDebugInstr())
    ++TNext;
  if (TNext != T->end())
    return false;
  // R free across the producer: it neither reads nor writes R, and R is not
  // live into the producer (nothing after the branch reads it before the
  // loads: T and F both write it first, so only the producer matters).
  if (Producer.readsRegister(R, &TRI) || Producer.modifiesRegister(R, &TRI))
    return false;
  if (MBB.computeRegisterLiveness(&TRI, R, MachineBasicBlock::const_iterator(Producer.getIterator())) != MachineBasicBlock::LQR_Dead)
    return false;
  MC6809CC::CondCode Inv = MC6809CC::getOppositeCondition(MC6809CC::CondCode(Bcc.getOperand(0).getImm()));
  if (Inv == MC6809CC::INVALID)
    return false;
  // Move the false load ahead of the producer (its flags now dead), invert
  // the branch to J, drop F, and let T fall through into J.
  FalseLoad.removeFromParent();
  MBB.insert(Producer.getIterator(), &FalseLoad);
  for (MachineOperand &MO : FalseLoad.operands())
    if (MO.isReg() && MO.isDef() && MO.isImplicit() && (MO.getReg() == MC6809::NZ || MO.getReg() == MC6809::N || MO.getReg() == MC6809::Z || MO.getReg() == MC6809::V))
      MO.setIsDead();
  Bcc.getOperand(0).setImm(Inv);
  Bcc.getOperand(1).setMBB(J);
  auto PT = MBB.getSuccProbability(llvm::find(MBB.successors(), T));
  auto PF = MBB.getSuccProbability(llvm::find(MBB.successors(), F));
  MBB.removeSuccessor(F);
  MBB.removeSuccessor(T);
  MBB.addSuccessor(J, PF);
  MBB.addSuccessor(T, PT);
  F->removeSuccessor(J);
  F->eraseFromParent();
  // The register the loads write is live out of MBB into J now (through
  // the false load); T's live-ins already exclude it (T defines it).
  if (!J->isLiveIn(R))
    J->addLiveIn(R);
  (void)TII;
  ++NumDiamondHoist;
  return true;
}

bool MC6809LateOptimization::formPostIncrement(MachineBasicBlock &MBB) const {
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  bool Changed = false;
  auto NextReal = [&](MachineBasicBlock::iterator It) {
    ++It;
    while (It != MBB.end() && It->isDebugInstr())
      ++It;
    return It;
  };
  auto Rewrite = [&](MachineInstr &Access, MachineInstr &Lea, unsigned IncOpc) {
    // The Inc form's explicit operand is the register alone: drop the
    // offset immediate of an o5 form.
    for (unsigned I = 0; I < Access.getNumOperands(); ++I)
      if (Access.getOperand(I).isImm() || Access.getOperand(I).isCImm()) {
        Access.removeOperand(I);
        break;
      }
    Access.setDesc(TII.get(IncOpc));
    // The indexed opcode does not model the register's step: say that it
    // writes it, and keep copy propagation from renaming it -- after
    // `tfr x,y`, `stu ,--y` is not `stu ,--x`, which would step X instead.
    int K;
    if (Register Stepped = leaSelfStep(Lea, K)) {
      for (MachineOperand &MO : Access.operands())
        if (MO.isReg() && MO.getReg() == Stepped)
          MO.setIsRenamable(false);
      Access.addOperand(MachineOperand::CreateReg(Stepped, /*isDef=*/true, /*isImp=*/true));
    }
    Lea.eraseFromParent();
    Changed = true;
  };
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &MI = *It++;
    Register Base;
    int Off, K;
    // op ,r ; lea r k,r
    if (!indexedBaseOffset(MI, Base, Off) || Off != 0)
      continue;
    auto NIt = NextReal(MI.getIterator());
    if (NIt == MBB.end())
      continue;
    MachineInstr &Lea = *NIt;
    if (leaSelfStep(Lea, K) != Base || K <= 0 || MI.modifiesRegister(Base, &TRI) || readsAsValue(MI, Base))
      continue;
    unsigned IncOpc = MC6809InstrInfo::getPostIncrementOpcode(MI.getOpcode(), K);
    if (!IncOpc)
      continue;
    if (Lea.modifiesRegister(MC6809::Z, &TRI) && MBB.computeRegisterLiveness(&TRI, MC6809::Z, NextReal(NIt)) != MachineBasicBlock::LQR_Dead)
      continue;
    It = NextReal(NIt);
    ++NumPostIncLeaAfter;
    Rewrite(MI, Lea, IncOpc);
  }
  // lea r k,r ; op -k,r   ->   op ,r+
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &Lea = *It++;
    int K, Off;
    Register Base = leaSelfStep(Lea, K), B;
    if (!Base || K <= 0 || Base == MC6809::SS)
      continue;
    auto NIt = NextReal(Lea.getIterator());
    if (NIt == MBB.end())
      continue;
    MachineInstr &Access = *NIt;
    if (!indexedBaseOffset(Access, B, Off) || B != Base || Off != -K || Access.modifiesRegister(Base, &TRI) || readsAsValue(Access, Base))
      continue;
    unsigned IncOpc = MC6809InstrInfo::getPostIncrementOpcode(Access.getOpcode(), K);
    if (!IncOpc)
      continue;
    // The step's Z goes with it: the access has to set its own, or no one
    // may be reading it.
    if (Lea.modifiesRegister(MC6809::Z, &TRI) && !Access.modifiesRegister(MC6809::Z, &TRI) && MBB.computeRegisterLiveness(&TRI, MC6809::Z, NextReal(NIt)) != MachineBasicBlock::LQR_Dead)
      continue;
    It = NextReal(NIt);
    ++NumPostIncLeaBefore;
    Rewrite(Access, Lea, IncOpc);
  }
  // lea r -k,r ; ... ; op ,r   ->   ... ; op ,-r
  if (!EnablePreDecFold)
    return Changed;
  // A pointer stepped back and then read at the stepped address (a search
  // backwards: `cmpb ,-x`). Nothing between may touch the register, and the
  // step's own Z must be dead.
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &Lea = *It++;
    int K;
    Register Base = leaSelfStep(Lea, K);
    if (!Base || K >= 0 || Base == MC6809::SS)
      continue;
    // `tfr x,y ; leay -2,y` becomes `leay -2,x` later, which is cheaper than
    // `tfr x,y ; ... ,--y`: leave a step of a register just copied alone.
    if (Lea.getIterator() != MBB.begin()) {
      auto P = std::prev(Lea.getIterator());
      while (P != MBB.begin() && P->isDebugInstr())
        --P;
      if (P->isCopy() || P->getOpcode() == MC6809::TFRp)
        if (P->getOperand(0).isReg() && P->getOperand(0).getReg() == Base)
          continue;
    }
    if (Lea.modifiesRegister(MC6809::Z, &TRI) && MBB.computeRegisterLiveness(&TRI, MC6809::Z, MachineBasicBlock::const_iterator(std::next(MachineBasicBlock::iterator(Lea)))) != MachineBasicBlock::LQR_Dead)
      continue;
    MachineInstr *Access = nullptr;
    for (auto J = std::next(Lea.getIterator()); J != MBB.end(); ++J) {
      if (J->isDebugInstr())
        continue;
      Register B;
      int Off;
      if (indexedBaseOffset(*J, B, Off) && B == Base && Off == 0 && !J->modifiesRegister(Base, &TRI) && !readsAsValue(*J, Base)) {
        Access = &*J;
        break;
      }
      if (J->readsRegister(Base, &TRI) || J->modifiesRegister(Base, &TRI) || J->isCall() || J->isTerminator())
        break;
    }
    if (!Access)
      continue;
    unsigned DecOpc = MC6809InstrInfo::getPreDecrementOpcode(Access->getOpcode(), -K);
    if (!DecOpc)
      continue;
    if (It == Access->getIterator())
      ++It;
    ++NumPreDecLeaBefore;
    Rewrite(*Access, Lea, DecOpc);
  }
  return Changed;
}

// Bug #360: drop a redundant `CMPD/CMPW #0` when the immediately preceding
// instruction already produced the compared register and set its N/Z flags
// (e.g. `addd #-1; cmpd #0; bne` from a decrement loop — the ADDD's Z is
// exactly what the compare recomputes).
//
// Flag semantics gate: a compare-with-0 sets Z and N from the value and
// clears V and C. A value-producing op (ADDD/SUBD/LDD/…) sets the same Z/N
// but leaves V/C reflecting the operation, not 0. So the compare is only
// redundant for branches that test Z and/or N alone — EQ/NE (Z) and MI/PL
// (N). Conditions that consult V (signed GE/LT/GT/LE, VS/VC) or C
// (HI/LS/CC/CS) are NOT safe and are left untouched.
//
// A constant wanted after the branch (a return value, a phi's input) is
// loaded at the end of the block, between the value and its test:
//     anda #16 ; ldb #7 ; tsta ; beq
// The load destroys the flags the value set, which is the only reason the
// test is there. When nothing from the producer on touches the constant's
// register, the load moves ahead of the producer and the test goes:
//     ldb #7 ; anda #16 ; beq
static bool flagDeadAfter(MachineBasicBlock &MBB, MachineInstr &MI, Register F, const TargetRegisterInfo &TRI);
static Register constantLoadReg(const MachineInstr &MI);
static bool accumulatorDeadAfter(const MachineBasicBlock &MBB, MachineBasicBlock::const_iterator From, const TargetRegisterInfo &TRI, bool TrustLiveOuts = false);

// A 16-bit test of a byte that was widened with a zero:
//
//     andb #2 ; clra ; cmpd #0 ; bne
//
// A is zero, so D is zero exactly when B is, and when Z is all that is wanted
// the test is one of B: a byte long instead of three or four, and usually
// redundant after the instruction that made B. (N is another matter: it is
// clear for D and B's sign for B.)
bool MC6809LateOptimization::narrowZeroExtendedTest(MachineBasicBlock &MBB) const {
  const auto &STI = MBB.getParent()->getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();
  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &MI = *It++;
    if (MI.getOpcode() != MC6809::TSTDa && (MI.getOpcode() != MC6809::CMPDi16 || !MI.getOperand(0).isImm() || MI.getOperand(0).getImm() != 0))
      continue;
    // The last thing to write A, with no call between.
    bool HighIsZero = false;
    for (auto PIt = MI.getIterator(); PIt != MBB.begin();) {
      const MachineInstr &P = *--PIt;
      if (P.isDebugInstr())
        continue;
      if (P.getOpcode() == MC6809::CLRAa || (P.getOpcode() == MC6809::LDAi8 && P.getOperand(0).isImm() && P.getOperand(0).getImm() == 0)) {
        HighIsZero = true;
        break;
      }
      if (P.isCall() || P.isInlineAsm() || P.modifiesRegister(MC6809::AA, &TRI))
        break;
    }
    if (!HighIsZero)
      continue;
    FlagUse Use = flagUseAfter(MBB, MI, TRI);
    if ((Use.Tested & ~MC6809CC::FlagZ) || (Use.Named & MC6809CC::FlagC))
      continue;
    BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(MC6809::TSTBa));
    MI.eraseFromParent();
    ++NumCompareZeroShortened;
    Changed = true;
  }
  return Changed;
}

// The register a test with zero tests: TSTr, or CMPr #0.
static Register zeroTestReg(const MachineInstr &MI) {
  Register R;
  bool IsTst = false;
  switch (MI.getOpcode()) {
  case MC6809::TSTAa:
    R = MC6809::AA, IsTst = true;
    break;
  case MC6809::TSTBa:
    R = MC6809::AB, IsTst = true;
    break;
  case MC6809::TSTDa:
    R = MC6809::AD, IsTst = true;
    break;
  case MC6809::TSTEa:
    R = MC6809::AE, IsTst = true;
    break;
  case MC6809::TSTFa:
    R = MC6809::AF, IsTst = true;
    break;
  case MC6809::TSTWa:
    R = MC6809::AW, IsTst = true;
    break;
  case MC6809::CMPAi8:
    R = MC6809::AA;
    break;
  case MC6809::CMPBi8:
    R = MC6809::AB;
    break;
  case MC6809::CMPEi8:
    R = MC6809::AE;
    break;
  case MC6809::CMPFi8:
    R = MC6809::AF;
    break;
  case MC6809::CMPDi16:
    R = MC6809::AD;
    break;
  case MC6809::CMPWi16:
    R = MC6809::AW;
    break;
  case MC6809::CMPXi16:
    R = MC6809::IX;
    break;
  case MC6809::CMPYi16:
    R = MC6809::IY;
    break;
  case MC6809::CMPUi16:
    R = MC6809::SU;
    break;
  default:
    return Register();
  }
  if (!IsTst && (!MI.getOperand(0).isImm() || MI.getOperand(0).getImm() != 0))
    return Register();
  return R;
}

// A loop counter is stepped at the top of the body and tested at the
// bottom, its flags long lost:
//
//     decb ; lda ,u+ ; sta ,x+ ; tstb ; bne
//
// Moved down to the test, the step sets the flags itself and the test can
// go (elideCompareZero decides): `lda ,u+ ; sta ,x+ ; decb ; bne`. Taken for
// a step that works on the tested register alone (no memory, no carry in)
// when nothing between reads or writes that register or reads the flags.
bool MC6809LateOptimization::sinkStepToTest(MachineBasicBlock &MBB) const {
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  bool Changed = false;
  for (MachineInstr &MI : MBB) {
    Register R = zeroTestReg(MI);
    if (!R)
      continue;
    MachineInstr *Step = nullptr;
    bool Between = false;
    for (auto PIt = MI.getIterator(); PIt != MBB.begin();) {
      MachineInstr &P = *--PIt;
      if (P.isDebugInstr())
        continue;
      if (P.modifiesRegister(R, &TRI)) {
        Step = &P;
        break;
      }
      if (P.isCall() || P.isInlineAsm() || P.readsRegister(R, &TRI) || P.readsRegister(MC6809::NZ, &TRI) || P.readsRegister(MC6809::N, &TRI) || P.readsRegister(MC6809::Z, &TRI) || P.readsRegister(MC6809::V, &TRI) || P.readsRegister(MC6809::C, &TRI) ||
          P.readsRegister(MC6809::CC, &TRI))
        break;
      Between = true;
    }
    if (!Step || !Between)
      continue;
    // A register step: no memory, no flag read (ROLA's carry would then be
    // a different one), and only constants besides registers.
    if (Step->mayLoadOrStore() || Step->isCall() || Step->isInlineAsm() || Step->isTerminator() || Step->isPseudo() || any_of(Step->operands(), [](const MachineOperand &MO) {
          return MO.isReg() ? MO.isUse() && (MO.getReg() == MC6809::NZ || MO.getReg() == MC6809::N || MO.getReg() == MC6809::Z || MO.getReg() == MC6809::V || MO.getReg() == MC6809::C || MO.getReg() == MC6809::CC) : !MO.isImm();
        }))
      continue;
    // It reads and writes nothing but the register and the flags.
    bool Own = true;
    for (const MachineOperand &MO : Step->operands()) {
      if (!MO.isReg() || !MO.getReg())
        continue;
      Register OR = MO.getReg();
      if (OR == MC6809::NZ || OR == MC6809::N || OR == MC6809::Z || OR == MC6809::V || OR == MC6809::C)
        continue;
      if (MO.isDef() ? !TRI.isSubRegisterEq(R, OR) : !TRI.regsOverlap(R, OR))
        Own = false;
    }
    if (!Own || !Step->modifiesRegister(MC6809::Z, &TRI))
      continue;
    // A flag the step sets and the test does not (the carry, after a TST)
    // would be the step's after the test instead of what came between, so
    // nothing may read it.
    bool FlagsOK = true;
    for (MCRegister F : {MCRegister(MC6809::N), MCRegister(MC6809::Z), MCRegister(MC6809::V), MCRegister(MC6809::C)})
      if (Step->modifiesRegister(F, &TRI) && !MI.modifiesRegister(F, &TRI) && !flagDeadAfter(MBB, MI, F, TRI))
        FlagsOK = false;
    if (!FlagsOK)
      continue;
    MBB.splice(MI.getIterator(), &MBB, Step->getIterator());
    ++NumStepsSunk;
    Changed = true;
  }
  return Changed;
}

bool MC6809LateOptimization::elideCompareZero(MachineBasicBlock &MBB) const {
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &MI = *It++;
    // The redundant flag-setter: a CMPr #0 (immediate compare against zero,
    // ACC or index) or a TSTr (an inherent compare-with-zero of its
    // register). CmpReg is the register whose value the flags reflect.
    Register CmpReg;
    bool IsTst = false;
    switch (MI.getOpcode()) {
    case MC6809::CMPDi16:
      CmpReg = MC6809::AD;
      break;
    case MC6809::CMPWi16:
      CmpReg = MC6809::AW;
      break;
    case MC6809::CMPXi16:
      CmpReg = MC6809::IX;
      break;
    case MC6809::CMPYi16:
      CmpReg = MC6809::IY;
      break;
    case MC6809::CMPUi16:
      CmpReg = MC6809::SU;
      break;
    case MC6809::CMPAi8:
      CmpReg = MC6809::AA;
      break;
    case MC6809::CMPBi8:
      CmpReg = MC6809::AB;
      break;
    case MC6809::CMPEi8:
      CmpReg = MC6809::AE;
      break;
    case MC6809::CMPFi8:
      CmpReg = MC6809::AF;
      break;
    case MC6809::TSTAa:
      CmpReg = MC6809::AA;
      IsTst = true;
      break;
    case MC6809::TSTBa:
      CmpReg = MC6809::AB;
      IsTst = true;
      break;
    case MC6809::TSTDa:
      CmpReg = MC6809::AD;
      IsTst = true;
      break;
    case MC6809::TSTWa:
      CmpReg = MC6809::AW;
      IsTst = true;
      break;
    case MC6809::TSTEa:
      CmpReg = MC6809::AE;
      IsTst = true;
      break;
    case MC6809::TSTFa:
      CmpReg = MC6809::AF;
      IsTst = true;
      break;
    default:
      continue;
    }
    if (!IsTst && (!MI.getOperand(0).isImm() || MI.getOperand(0).getImm() != 0))
      continue;
    if (MI.getIterator() == MBB.begin())
      continue;

    auto ModifiesFlags = [&](const MachineInstr &I) { return I.modifiesRegister(MC6809::N, &TRI) || I.modifiesRegister(MC6809::Z, &TRI) || I.modifiesRegister(MC6809::V, &TRI); };

    // Producer search: walk back over instructions that leave the flags AND
    // CmpReg untouched, stopping at the first instruction that sets the flags
    // — that is the producer whose N/Z the compare would recompute. The skip
    // lets a flag-transparent instruction sit between producer and compare:
    //   addd #-1 ; tfr y,x ; tstd   (the tfr touches neither flags nor AD).
    // A skipped instruction that rewrites CmpReg would leave the producer's
    // flags stale for the value the compare tests, so bail in that case.
    // Constant loads into other registers are stepped over as well, to be
    // moved ahead of the producer if the compare turns out to be redundant.
    MachineInstr *Producer = nullptr;
    SmallVector<MachineInstr *, 2> Consts;
    for (auto PIt = MI.getIterator(); PIt != MBB.begin();) {
      MachineInstr &P = *--PIt;
      if (P.isDebugInstr())
        continue;
      if (Register KR = constantLoadReg(P); KR && !TRI.regsOverlap(KR, CmpReg)) {
        Consts.push_back(&P);
        continue;
      }
      if (ModifiesFlags(P)) {
        Producer = &P;
        break;
      }
      // A copy into the compared register, which sets no flags: the value
      // is the source's, so what set the flags from the source has set
      // them for this. `ldx m ; tfr x,d ; cmpd #0` needs no compare.
      if (P.getOpcode() == MC6809::TFRp && P.getOperand(0).getReg() == CmpReg && TRI.getRegSizeInBits(*TRI.getMinimalPhysRegClass(P.getOperand(1).getReg())) == TRI.getRegSizeInBits(*TRI.getMinimalPhysRegClass(CmpReg))) {
        CmpReg = P.getOperand(1).getReg();
        continue;
      }
      if (P.modifiesRegister(CmpReg, &TRI))
        break;
    }
    if (!Producer)
      continue;
    // Each load must be free to move up to the producer: nothing from there
    // to the load reads or writes its register, or reads the carry a clear
    // would reset. If a clear moves ahead of something that sets the carry,
    // the carry after the test is no longer the clear's, so it must be dead.
    bool CanMove = true;
    for (MachineInstr *K : Consts) {
      Register KR = constantLoadReg(*K);
      bool SetsC = K->modifiesRegister(MC6809::C, &TRI);
      bool CrossesC = false;
      for (auto It = Producer->getIterator(); &*It != K && CanMove; ++It) {
        if (It->isDebugInstr())
          continue;
        if (It->readsRegister(KR, &TRI) || It->modifiesRegister(KR, &TRI) || (SetsC && It->readsRegister(MC6809::C, &TRI)))
          CanMove = false;
        CrossesC |= It->modifiesRegister(MC6809::C, &TRI);
      }
      if (CanMove && SetsC && CrossesC && !flagDeadAfter(MBB, MI, MC6809::C, TRI))
        CanMove = false;
    }
    if (!CanMove)
      continue;

    // The producer's flags must describe exactly the compared register, at
    // its width. That is not something the producer's operands can say: `ldd`
    // defines A and B as well as D though its flags are D's (D=$0100 is not
    // zero, B is), `mul` likewise, and `stb a,x` reads A beside the B it
    // stores. Each instruction's definition records the one register its
    // flags describe, and an instruction with no such record -- a compare,
    // `sex`, a divide, anything not yet looked at -- is never a producer.
    std::optional<MC6809InstrInfo::ValueFlags> Flags = MC6809InstrInfo::getValueFlags(*Producer);
    if (!Flags || Flags->Value != CmpReg)
      continue;

    // With the compare gone, what follows reads the producer's flags. Z is
    // the same; the others are the same only for some producers:
    //   - N is the register's sign after anything but LEAX, LEAY and MUL,
    //     which leave it alone;
    //   - V is clear after the compare, and after a load, a store, a logical
    //     operation or a test, but an addition sets it from the sum, and a
    //     right shift leaves it alone;
    //   - C is clear after a CMP #0. A TST leaves C alone, so removing one
    //     changes nothing there; removing a CMP leaves whatever C was.
    // So the compare can go when nothing afterwards tests a flag that would
    // differ. After `ldd m` that is every signed condition as well as EQ and
    // NE; after `addd` it is EQ, NE, MI and PL.
    unsigned Differs = 0;
    if (!Flags->Sign)
      Differs |= MC6809CC::FlagN;
    if (!Flags->ClearsV)
      Differs |= MC6809CC::FlagV;
    if (!IsTst)
      Differs |= MC6809CC::FlagC;
    FlagUse Use = flagUseAfter(MBB, MI, TRI);
    if (Use.Tested & Differs)
      continue;
    // A flag that is listed without being tested must still have been set
    // by something, and what sets it now is the producer.
    unsigned Defined = MC6809CC::FlagC;
    for (auto [Reg, Bit] : FlagRegs)
      if (Producer->definesRegister(Reg, &TRI))
        Defined |= Bit;
    if (!IsTst && !Producer->definesRegister(MC6809::C, &TRI))
      Defined &= ~MC6809CC::FlagC;
    if (Use.Named & ~Defined)
      continue;

    // The branch will now read the producer's flags; clear any stale dead
    // markers (regalloc may have flagged them when the compare was the only
    // flag consumer).
    for (MachineOperand &MO : Producer->operands())
      if (MO.isReg() && MO.isDef() && (MO.getReg() == MC6809::N || MO.getReg() == MC6809::Z || MO.getReg() == MC6809::NZ || MO.getReg() == MC6809::V))
        MO.setIsDead(false);

    // The loads were found last first; moved in that order, each to just
    // ahead of the producer, they end in the order they had.
    for (MachineInstr *K : reverse(Consts))
      MBB.splice(Producer->getIterator(), &MBB, K->getIterator());
    NumConstantsHoisted += Consts.size();

    MI.eraseFromParent();
    ++NumCompareZeroElided;
    Changed = true;
  }
  return Changed;
}

// A test of D that was copied from X or Y a moment before, when only Z is
// wanted:
//
//     lbsr f ; tfr x,d ; cmpd #0 ; beq
//
// The value is still in the index register, where `leax ,x` tests it in two
// bytes; and if D was copied only to be tested, the copy goes too. On the
// 6309, where the test of D is two bytes as well, it is done only when the
// copy goes.
static bool testCopySource(MachineBasicBlock &MBB, MachineInstr &MI, bool Is6309, const TargetInstrInfo &TII, const TargetRegisterInfo &TRI) {
  if (MI.getOpcode() != MC6809::TSTDa && (MI.getOpcode() != MC6809::CMPDi16 || !MI.getOperand(0).isImm() || MI.getOperand(0).getImm() != 0))
    return false;
  MachineInstr *Copy = nullptr;
  bool ReadBetween = false;
  for (auto PIt = MI.getIterator(); PIt != MBB.begin();) {
    MachineInstr &P = *--PIt;
    if (P.isDebugInstr())
      continue;
    if (P.getOpcode() == MC6809::TFRp && P.getOperand(0).getReg() == MC6809::AD) {
      if (P.getOperand(1).getReg() == MC6809::IX || P.getOperand(1).getReg() == MC6809::IY)
        Copy = &P;
      break;
    }
    // Anything that might change D or the register it came from.
    if (P.isCall() || P.isInlineAsm() || P.modifiesRegister(MC6809::AD, &TRI) || P.modifiesRegister(MC6809::IX, &TRI) || P.modifiesRegister(MC6809::IY, &TRI))
      break;
    ReadBetween |= P.readsRegister(MC6809::AD, &TRI);
  }
  if (!Copy)
    return false;
  if (flagUseAfter(MBB, MI, TRI).Named & ~MC6809CC::FlagZ)
    return false;
  bool CopyDead = !ReadBetween && accumulatorDeadAfter(MBB, MachineBasicBlock::const_iterator(MI.getIterator()), TRI, /*TrustLiveOuts=*/true);
  if (Is6309 && !CopyDead)
    return false;
  Register Src = Copy->getOperand(1).getReg();
  // The test now reads the index register, so no earlier read of it may
  // claim to be its last: the copy's own read is usually marked so.
  for (auto It = Copy->getIterator(); It != MI.getIterator(); ++It)
    It->clearRegisterKills(Src, &TRI);
  BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(Src == MC6809::IX ? MC6809::LEAXi_o0 : MC6809::LEAYi_o0)).addReg(Src);
  MI.eraseFromParent();
  if (CopyDead)
    Copy->eraseFromParent();
  return true;
}

// An unsigned comparison's result as a value is the carry, or its opposite.
// The diamond that makes a 0/1 byte from it
//
//     cmpx 2,s ; blo .t ; clrb ; bra .j ; .t: ldb #1 ; .j:
//
// is `cmpx 2,s ; ldb #0 ; rolb` (LDB leaves the carry and ROLB takes it in),
// and for the opposite, `ldb #1 ; sbcb #0`: four bytes or three less, and no
// branch. Taken when both arms are those single loads into the same byte
// register, each reached only from the head, and nothing at the join reads
// the flags they leave (they differ: ROL sets the carry from bit 7, SBC from
// the borrow).
bool MC6809LateOptimization::carryAsValue(MachineFunction &MF) const {
  const auto &STI = MF.getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  bool Changed = false;
  // A block that is one load of K into A or B, then optionally a jump or a
  // return.
  auto LoadOf = [](MachineBasicBlock &B, Register &R, int64_t &K, MachineBasicBlock *&Jump, MachineInstr *&Ret) {
    Jump = nullptr;
    Ret = nullptr;
    MachineInstr *Load = nullptr;
    for (MachineInstr &MI : B) {
      if (MI.isDebugInstr())
        continue;
      if (!Load) {
        Load = &MI;
        continue;
      }
      if (Jump || Ret)
        return false;
      if (MI.isReturn() && MI.isTerminator()) {
        Ret = &MI;
        continue;
      }
      if (!MI.isUnconditionalBranch() || !MI.getOperand(0).isMBB())
        return false;
      Jump = MI.getOperand(0).getMBB();
    }
    if (!Load)
      return false;
    switch (Load->getOpcode()) {
    case MC6809::CLRAa:
      R = MC6809::AA, K = 0;
      return true;
    case MC6809::CLRBa:
      R = MC6809::AB, K = 0;
      return true;
    case MC6809::LDAi8:
    case MC6809::LDBi8:
      if (!Load->getOperand(0).isImm())
        return false;
      R = Load->getOpcode() == MC6809::LDAi8 ? MC6809::AA : MC6809::AB;
      K = Load->getOperand(0).getImm() & 0xff;
      return true;
    default:
      return false;
    }
  };
  for (auto HeadIt = MF.begin(); HeadIt != MF.end(); ++HeadIt) {
    MachineBasicBlock &Head = *HeadIt; // the arms erased below come after it
    auto BrIt = Head.getLastNonDebugInstr();
    if (BrIt == Head.end() || !BrIt->isConditionalBranch() || !BrIt->getOperand(0).isImm() || !BrIt->getOperand(1).isMBB())
      continue;
    int64_t CC = BrIt->getOperand(0).getImm();
    if (CC != MC6809CC::LO && CC != MC6809CC::HS)
      continue;
    MachineBasicBlock *Taken = BrIt->getOperand(1).getMBB();
    MachineBasicBlock *Fall = Head.getNextNode();
    if (!Fall || Fall == Taken || Head.succ_size() != 2 || !Head.isSuccessor(Fall) || Taken->pred_size() != 1 || Fall->pred_size() != 1)
      continue;
    Register RT, RF;
    int64_t KT, KF;
    MachineBasicBlock *JT, *JF;
    MachineInstr *RetT, *RetF;
    if (!LoadOf(*Taken, RT, KT, JT, RetT) || !LoadOf(*Fall, RF, KF, JF, RetF) || RT != RF || !((KT == 1 && KF == 0) || (KT == 0 && KF == 1)))
      continue;
    // Both arms return the same way (the value is the return value; the
    // flags die with the function), or both end at the same join: by a
    // jump, or by falling into it.
    bool Returns = RetT && RetF && RetT->isIdenticalTo(*RetF) && Taken->succ_empty() && Fall->succ_empty();
    MachineBasicBlock *Join = JF;
    if (!Returns) {
      if (!Join || Taken->succ_size() != 1 || Fall->succ_size() != 1 || *Fall->succ_begin() != Join || *Taken->succ_begin() != Join)
        continue;
      if (JT ? JT != Join : Taken->getNextNode() != Join)
        continue;
      if (Join->isLiveIn(MC6809::N) || Join->isLiveIn(MC6809::Z) || Join->isLiveIn(MC6809::V) || Join->isLiveIn(MC6809::C) || Join->isLiveIn(MC6809::NZ) || Join->isLiveIn(MC6809::CC))
        continue;
    }
    // The value is 1 when the branch is taken if the taken arm loads 1.
    // LO takes it on carry set, HS on carry clear.
    bool OneOnCarry = (CC == MC6809CC::LO) == (KT == 1);
    bool A = RT == MC6809::AA;
    const DebugLoc DL = BrIt->getDebugLoc();
    if (OneOnCarry) {
      BuildMI(Head, BrIt, DL, TII.get(A ? MC6809::LDAi8 : MC6809::LDBi8)).addImm(0);
      BuildMI(Head, BrIt, DL, TII.get(A ? MC6809::ROLAa : MC6809::ROLBa));
    } else {
      BuildMI(Head, BrIt, DL, TII.get(A ? MC6809::LDAi8 : MC6809::LDBi8)).addImm(1);
      BuildMI(Head, BrIt, DL, TII.get(A ? MC6809::SBCAi8 : MC6809::SBCBi8)).addImm(0);
    }
    BrIt->eraseFromParent();
    Head.removeSuccessor(Taken);
    Head.removeSuccessor(Fall);
    if (Returns) {
      Head.insert(Head.end(), MF.CloneMachineInstr(RetF));
    } else {
      // Where the join is not next once the arms are gone, jump to it.
      MachineInstr *Jump = &*Fall->getLastNonDebugInstr();
      if (Taken->getNextNode() != Join || Fall->getNextNode() != Taken)
        BuildMI(&Head, DL, TII.get(Jump->getOpcode())).addMBB(Join);
      Head.addSuccessor(Join);
      Taken->removeSuccessor(Join);
      Fall->removeSuccessor(Join);
    }
    Taken->eraseFromParent();
    Fall->eraseFromParent();
    ++NumCarryAsValue;
    Changed = true;
  }
  return Changed;
}

// A byte operation with a constant that an inherent instruction does in one
// byte, when nothing afterwards looks at the flag in which they differ:
//
//     addb #1, subb #-1  ->  incb     INC leaves C as it was; ADD and SUB
//     addb #-1, subb #1  ->  decb     set it. N, Z and V come out the same.
//     eorb #$ff          ->  comb     COM sets C; EOR leaves it.
//     andb #$ff          ->  (gone)   B is unchanged, and only the flags it
//                                     would set are lost: N, Z and V.
//
// Each is two bytes shorter and a cycle quicker (the AND, all of it). The
// same for A, and for E and F on the 6309 where it has the instruction.
// H, which ADD sets and nothing here reads, is not modelled.
bool MC6809LateOptimization::shortenImmediateOps(MachineBasicBlock &MBB) const {
  const auto &STI = MBB.getParent()->getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();
  struct Row {
    unsigned Add, Sub, Eor, And, Inc, Dec, Com;
  };
  static const Row Rows[] = {
      {MC6809::ADDAi8, MC6809::SUBAi8, MC6809::EORAi8, MC6809::ANDAi8, MC6809::INCAa, MC6809::DECAa, MC6809::COMAa},
      {MC6809::ADDBi8, MC6809::SUBBi8, MC6809::EORBi8, MC6809::ANDBi8, MC6809::INCBa, MC6809::DECBa, MC6809::COMBa},
      {MC6809::ADDEi8, MC6809::SUBEi8, 0, 0, MC6809::INCEa, MC6809::DECEa, MC6809::COMEa},
      {MC6809::ADDFi8, MC6809::SUBFi8, 0, 0, MC6809::INCFa, MC6809::DECFa, MC6809::COMFa},
  };
  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &MI = *It++;
    unsigned Opc = MI.getOpcode();
    const Row *R = nullptr;
    for (const Row &Each : Rows)
      if (Opc && (Opc == Each.Add || Opc == Each.Sub || Opc == Each.Eor || Opc == Each.And))
        R = &Each;
    if (!R || !MI.getOperand(0).isImm())
      continue;
    int64_t K = MI.getOperand(0).getImm() & 0xff;
    unsigned NewOpc = 0;
    unsigned Differs = 0; // flags that come out differently
    if ((Opc == R->Add && K == 1) || (Opc == R->Sub && K == 0xff)) {
      NewOpc = R->Inc;
      Differs = MC6809CC::FlagC;
    } else if ((Opc == R->Add && K == 0xff) || (Opc == R->Sub && K == 1)) {
      NewOpc = R->Dec;
      Differs = MC6809CC::FlagC;
    } else if (Opc == R->Eor && K == 0xff) {
      NewOpc = R->Com;
      Differs = MC6809CC::FlagC;
    } else if (Opc == R->And && K == 0xff) {
      Differs = MC6809CC::FlagsNZV;
    } else {
      continue;
    }
    // The flag that differs must be neither tested nor listed by anything
    // that reads it before it is set again.
    if (flagUseAfter(MBB, MI, TRI).Named & Differs)
      continue;
    if (NewOpc)
      BuildMI(MBB, MI, MI.getDebugLoc(), TII.get(NewOpc));
    MI.eraseFromParent();
    ++NumImmediateOpsShortened;
    Changed = true;
  }
  return Changed;
}

// A compare with zero that has to stay need not be a compare. What the code
// after it tests decides how little will do:
//
//     cmpb #0      tstb         when C is not tested (TST leaves C alone)
//     cmpd #0      tsta         when only the sign is: N and V of D are A's
//                  tstd         on the 6309, when C is not tested
//                  subd #0      otherwise: the same four flags, D unchanged,
//                               a byte and a cycle less than the compare
//     cmpw #0      tstw         when C is not tested
//     cmpx #0      leax ,x      when only Z is tested, which is all LEA sets
//     cmpy #0      leay ,y      likewise; two bytes and a cycle less
//
// U and S have no shorter test: LEAU and LEAS set no flags.
bool MC6809LateOptimization::shortenCompareZero(MachineBasicBlock &MBB) const {
  const MachineFunction &MF = *MBB.getParent();
  const auto &STI = MF.getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();
  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &MI = *It++;
    if (testCopySource(MBB, MI, STI.has6309(), TII, TRI)) {
      ++NumCompareZeroShortened;
      Changed = true;
      continue;
    }
    unsigned Tst = 0; // the TST of the same register, if there is one
    unsigned Lea = 0; // the LEA of the register onto itself
    Register Reg;
    switch (MI.getOpcode()) {
    case MC6809::CMPAi8:
      Tst = MC6809::TSTAa;
      break;
    case MC6809::CMPBi8:
      Tst = MC6809::TSTBa;
      break;
    case MC6809::CMPEi8:
      Tst = MC6809::TSTEa;
      break;
    case MC6809::CMPFi8:
      Tst = MC6809::TSTFa;
      break;
    case MC6809::CMPDi16:
      Tst = STI.has6309() ? MC6809::TSTDa : 0;
      break;
    case MC6809::CMPWi16:
      Tst = MC6809::TSTWa;
      break;
    case MC6809::CMPXi16:
      Lea = MC6809::LEAXi_o0;
      Reg = MC6809::IX;
      break;
    case MC6809::CMPYi16:
      Lea = MC6809::LEAYi_o0;
      Reg = MC6809::IY;
      break;
    default:
      continue;
    }
    if (!MI.getOperand(0).isImm() || MI.getOperand(0).getImm() != 0)
      continue;
    FlagUse Use = flagUseAfter(MBB, MI, TRI);
    const DebugLoc &DL = MI.getDebugLoc();
    if (Lea) {
      if (Use.Named & ~MC6809CC::FlagZ)
        continue;
      BuildMI(MBB, MI, DL, TII.get(Lea)).addReg(Reg);
    } else if (MI.getOpcode() == MC6809::CMPDi16 && !(Use.Tested & ~(MC6809CC::FlagN | MC6809CC::FlagV)) && !(Use.Named & MC6809CC::FlagC)) {
      BuildMI(MBB, MI, DL, TII.get(MC6809::TSTAa));
    } else if (Tst && !(Use.Named & MC6809CC::FlagC)) {
      BuildMI(MBB, MI, DL, TII.get(Tst));
    } else if (MI.getOpcode() == MC6809::CMPDi16) {
      BuildMI(MBB, MI, DL, TII.get(MC6809::SUBDi16)).addImm(0);
    } else {
      continue;
    }
    MI.eraseFromParent();
    ++NumCompareZeroShortened;
    Changed = true;
  }
  return Changed;
}
namespace {

// The index-LEA addressing suffix we can fold into a load. Constant (o5/o8/o16)
// carry an explicit (offset, base) operand pair; accumulator (oA/oB/oD and the
// HD6309 oE/oF/oW) carry only the base, with the accumulator as an implicit use.
// PC-relative (o8PC/o16PC) is intentionally absent: a global addressed
// PC-relatively is folded into the load/store at instruction selection now (the
// deferred _Sym pseudo + its post-RA expander), so no `leax sym,pc; ld ,x` pair
// survives to here. Indirect (`…I`), auto inc/dec, and LEAS/LEAU are not
// foldable. Enum values index the LoadTab columns below.
enum class IdxSuf : int { o5 = 0, o8, o16, oA, oB, oD, oE, oF, oW, None = -1 };
} // namespace

static IdxSuf leaIdxSuffix(unsigned LeaOpc) {
  switch (LeaOpc) {
  case MC6809::LEAXi_o5:
  case MC6809::LEAYi_o5:
  case MC6809::LEAUi_o5:
    return IdxSuf::o5;
  case MC6809::LEAXi_o8:
  case MC6809::LEAYi_o8:
  case MC6809::LEAUi_o8:
    return IdxSuf::o8;
  case MC6809::LEAXi_o16:
  case MC6809::LEAYi_o16:
  case MC6809::LEAUi_o16:
    return IdxSuf::o16;
  case MC6809::LEAXi_oA:
  case MC6809::LEAYi_oA:
  case MC6809::LEAUi_oA:
    return IdxSuf::oA;
  case MC6809::LEAXi_oB:
  case MC6809::LEAYi_oB:
  case MC6809::LEAUi_oB:
    return IdxSuf::oB;
  case MC6809::LEAXi_oD:
  case MC6809::LEAYi_oD:
  case MC6809::LEAUi_oD:
    return IdxSuf::oD;
  case MC6809::LEAXi_oE:
  case MC6809::LEAYi_oE:
  case MC6809::LEAUi_oE:
    return IdxSuf::oE;
  case MC6809::LEAXi_oF:
  case MC6809::LEAYi_oF:
  case MC6809::LEAUi_oF:
    return IdxSuf::oF;
  case MC6809::LEAXi_oW:
  case MC6809::LEAYi_oW:
  case MC6809::LEAUi_oW:
    return IdxSuf::oW;
  default:
    return IdxSuf::None;
  }
}

// The value register a zero-offset register-indirect load (`ld ,r`) loads into.
static Register loadO0ValueReg(unsigned LoadOpc) {
  auto LS = MC6809InstrInfo::getIdxLoadStore(LoadOpc);
  if (!LS || LS->IsStore || MC6809InstrInfo::getIdxForm(LoadOpc) != MC6809::IdxForm::O0)
    return MC6809::NoRegister;
  // The registers whose `ld ,r` the LEA fold takes (not E, F, W, Q or S).
  switch (LS->Value) {
  case MC6809::AA:
  case MC6809::AB:
  case MC6809::AD:
  case MC6809::IX:
  case MC6809::IY:
  case MC6809::SU:
    return LS->Value;
  default:
    return MC6809::NoRegister;
  }
}

// The value register a zero-offset register-indirect store (`st ,r`) stores.
static Register storeO0ValueReg(unsigned StoreOpc) {
  auto LS = MC6809InstrInfo::getIdxLoadStore(StoreOpc);
  if (!LS || !LS->IsStore || MC6809InstrInfo::getIdxForm(StoreOpc) != MC6809::IdxForm::O0)
    return MC6809::NoRegister;
  switch (LS->Value) {
  case MC6809::AA:
  case MC6809::AB:
  case MC6809::AD:
  case MC6809::IX:
  case MC6809::IY:
  case MC6809::SU:
    return LS->Value;
  default:
    return MC6809::NoRegister;
  }
}

// The store opcode that stores ValueReg using addressing suffix Suf, as
// indexedLoadOpcode for loads.
static unsigned indexedStoreOpcode(Register ValueReg, IdxSuf Suf) {
  if (Suf == IdxSuf::None)
    return 0;
#define ROW(R) MC6809::R##i_o5, MC6809::R##i_o8, MC6809::R##i_o16, MC6809::R##i_oA, MC6809::R##i_oB, MC6809::R##i_oD, MC6809::R##i_oE, MC6809::R##i_oF, MC6809::R##i_oW
  static const unsigned StoreTab[6][9] = {{ROW(STA)}, {ROW(STB)}, {ROW(STD)}, {ROW(STX)}, {ROW(STY)}, {ROW(STU)}};
#undef ROW
  static const Register Rows[6] = {MC6809::AA, MC6809::AB, MC6809::AD, MC6809::IX, MC6809::IY, MC6809::SU};
  for (int Row = 0; Row < 6; ++Row)
    if (Rows[Row] == ValueReg)
      return StoreTab[Row][static_cast<int>(Suf)];
  return 0;
}

// The load opcode that loads ValueReg using addressing suffix Suf. Rows are the
// value-register families; columns are the IdxSuf order {o5,o8,o16,oA,oB,oD,oE,
// oF,oW}. (HD6309 value families E/F/W are not folded — they fall to 0.)
static unsigned indexedLoadOpcode(Register ValueReg, IdxSuf Suf) {
  if (Suf == IdxSuf::None)
    return 0;
  static const unsigned LoadTab[6][9] = {
      /* AA */ {MC6809::LDAi_o5, MC6809::LDAi_o8, MC6809::LDAi_o16, MC6809::LDAi_oA, MC6809::LDAi_oB, MC6809::LDAi_oD, MC6809::LDAi_oE, MC6809::LDAi_oF, MC6809::LDAi_oW},
      /* AB */ {MC6809::LDBi_o5, MC6809::LDBi_o8, MC6809::LDBi_o16, MC6809::LDBi_oA, MC6809::LDBi_oB, MC6809::LDBi_oD, MC6809::LDBi_oE, MC6809::LDBi_oF, MC6809::LDBi_oW},
      /* AD */ {MC6809::LDDi_o5, MC6809::LDDi_o8, MC6809::LDDi_o16, MC6809::LDDi_oA, MC6809::LDDi_oB, MC6809::LDDi_oD, MC6809::LDDi_oE, MC6809::LDDi_oF, MC6809::LDDi_oW},
      /* IX */ {MC6809::LDXi_o5, MC6809::LDXi_o8, MC6809::LDXi_o16, MC6809::LDXi_oA, MC6809::LDXi_oB, MC6809::LDXi_oD, MC6809::LDXi_oE, MC6809::LDXi_oF, MC6809::LDXi_oW},
      /* IY */ {MC6809::LDYi_o5, MC6809::LDYi_o8, MC6809::LDYi_o16, MC6809::LDYi_oA, MC6809::LDYi_oB, MC6809::LDYi_oD, MC6809::LDYi_oE, MC6809::LDYi_oF, MC6809::LDYi_oW},
      /* SU */ {MC6809::LDUi_o5, MC6809::LDUi_o8, MC6809::LDUi_o16, MC6809::LDUi_oA, MC6809::LDUi_oB, MC6809::LDUi_oD, MC6809::LDUi_oE, MC6809::LDUi_oF, MC6809::LDUi_oW},
  };
  int Row;
  switch (ValueReg) {
  case MC6809::AA:
    Row = 0;
    break;
  case MC6809::AB:
    Row = 1;
    break;
  case MC6809::AD:
    Row = 2;
    break;
  case MC6809::IX:
    Row = 3;
    break;
  case MC6809::IY:
    Row = 4;
    break;
  case MC6809::SU:
    Row = 5;
    break;
  default:
    return 0;
  }
  return LoadTab[Row][static_cast<int>(Suf)];
}

// Bug #361: fold an address-generating index-LEA into the register-indirect load
// that immediately dereferences it:
//     leax d,x ; ldx ,x   ->   ldx d,x      (dst == base, always safe)
//     leax 4,u ; ldx ,x   ->   ldx 4,u      (base is the LEA's input, not X)
//     leax d,x ; ldy ,x   ->   ldy d,x      (dst != base — only when X dies here)
// The folded load addresses memory the way the LEA did, loading the o0 load's
// value register. Two safety regimes:
//   * dst == base (value reg == index reg == the load's base): the load
// The register a direct-page load fills, or a direct-page store writes to
// its slot (operand 0, an imaginary register in the cases handled here).
static Register dpLoadValueReg(unsigned Opc) {
  auto LS = MC6809InstrInfo::getDirLoadStore(Opc);
  return LS && !LS->IsStore ? LS->Value : Register();
}
static Register dpStoreValueReg(unsigned Opc) {
  auto LS = MC6809InstrInfo::getDirLoadStore(Opc);
  return LS && LS->IsStore ? LS->Value : Register();
}

// The flag F that MI leaves is dead: the next access to it is a write, or
// nothing reads it before the end of a block it is not live out of.
static bool flagDeadAfter(MachineBasicBlock &MBB, MachineInstr &MI, Register F, const TargetRegisterInfo &TRI) {
  for (auto It = std::next(MI.getIterator()); It != MBB.end(); ++It) {
    if (It->isDebugInstr())
      continue;
    if (It->readsRegister(F, &TRI))
      return false;
    if (It->modifiesRegister(F, &TRI))
      return true;
  }
  LivePhysRegs LiveOut(TRI);
  LiveOut.addLiveOuts(MBB);
  for (MCRegAliasIterator AI(F, &TRI, /*IncludeSelf=*/true); AI.isValid(); ++AI)
    if (LiveOut.contains(*AI))
      return false;
  return true;
}

namespace {
// A 16-bit operation done as two byte operations, B on the low byte and A on
// the high: the three opcodes in each addressing form that can name both
// halves of one word. The indexed opcodes stand for their families (any
// constant-offset form).
struct BytePairOp {
  unsigned LoIdx, HiIdx, WideIdx; // 16-bit-offset indexed forms
  unsigned LoDir, HiDir, WideDir; // direct page
  unsigned LoImm, HiImm, WideImm; // immediate; 0 if there is none
  bool Chain;                     // low then high, joined by the carry
};
// One byte operand, and the word two of them make.
struct ByteOperand {
  enum Kind { None, Idx, Dir, Imm } K = None;
  Register Base;   // Idx: the index register. Dir: the direct-page register.
  int64_t Val = 0; // Idx: the offset. Imm: the value.
  bool Kill = false;
};
} // namespace

static const BytePairOp BytePairOps[] = {
    {MC6809::LDBi_o16, MC6809::LDAi_o16, MC6809::LDDi_o16, MC6809::LDBd, MC6809::LDAd, MC6809::LDDd, MC6809::LDBi8, MC6809::LDAi8, MC6809::LDDi16, false},
    {MC6809::STBi_o16, MC6809::STAi_o16, MC6809::STDi_o16, MC6809::STBd, MC6809::STAd, MC6809::STDd, 0, 0, 0, false},
    {MC6809::ADDBi_o16, MC6809::ADCAi_o16, MC6809::ADDDi_o16, MC6809::ADDBd, MC6809::ADCAd, MC6809::ADDDd, MC6809::ADDBi8, MC6809::ADCAi8, MC6809::ADDDi16, true},
    {MC6809::SUBBi_o16, MC6809::SBCAi_o16, MC6809::SUBDi_o16, MC6809::SUBBd, MC6809::SBCAd, MC6809::SUBDd, MC6809::SUBBi8, MC6809::SBCAi8, MC6809::SUBDi16, true},
};
static const BytePairOp &ByteStoreOp = BytePairOps[1];

// MI as one half of a pair: the operand it names, if it is the indexed,
// direct-page or immediate form given. Not a volatile access.
static ByteOperand byteOperandOf(const MachineInstr &MI, unsigned IdxFamily, unsigned DirOpc, unsigned ImmOpc) {
  ByteOperand O;
  unsigned Opc = MI.getOpcode();
  if (MC6809InstrInfo::hasOrderedMemOperand(MI))
    return O;
  if (ImmOpc && Opc == ImmOpc && MI.getOperand(0).isImm()) {
    O.K = ByteOperand::Imm;
    O.Val = MI.getOperand(0).getImm();
    return O;
  }
  if (Opc == DirOpc) {
    // Only a direct-page register: a loaded one is a plain use, a stored
    // one an undef use beside its def.
    if (MI.getOperand(0).isReg() && MI.getOperand(0).getReg().isPhysical()) {
      O.K = ByteOperand::Dir;
      O.Base = MI.getOperand(0).getReg();
      O.Kill = MI.getOperand(0).isKill();
    }
    return O;
  }
  auto Form = MC6809InstrInfo::getIdxForm(Opc);
  if (!Form || *Form > MC6809::IdxForm::O16 || MC6809InstrInfo::getIdxSibling(Opc, MC6809::IdxForm::O16) != IdxFamily)
    return O;
  if (MC6809InstrInfo::getIdxBaseOffset(MI, O.Base, O.Val))
    O.K = ByteOperand::Idx;
  return O;
}

// The word whose low byte is Lo and high byte Hi, if they are the two bytes
// of one: adjacent offsets from one base with the high byte first, the two
// halves of one direct-page register, or two immediates.
static ByteOperand wordOf(const ByteOperand &Lo, const ByteOperand &Hi, const TargetRegisterInfo &TRI) {
  ByteOperand W;
  if (Lo.K != Hi.K || Lo.K == ByteOperand::None)
    return W;
  switch (Lo.K) {
  case ByteOperand::Imm:
    W.K = ByteOperand::Imm;
    W.Val = static_cast<int16_t>(((Hi.Val & 0xFF) << 8) | (Lo.Val & 0xFF));
    break;
  case ByteOperand::Idx:
    if (Lo.Base == Hi.Base && Lo.Val == Hi.Val + 1) {
      W.K = ByteOperand::Idx;
      W.Base = Hi.Base;
      W.Val = Hi.Val;
    }
    break;
  case ByteOperand::Dir:
    for (MCSuperRegIterator SI(Lo.Base, &TRI); SI.isValid(); ++SI)
      if (MC6809::Imag16RegClass.contains(*SI) && MC6809InstrInfo::getSubRegByteOffset(TRI, *SI, Lo.Base) == 1 && MC6809InstrInfo::getSubRegByteOffset(TRI, *SI, Hi.Base) == 0) {
        W.K = ByteOperand::Dir;
        W.Base = *SI;
        W.Kill = Lo.Kill && Hi.Kill;
      }
    break;
  default:
    break;
  }
  return W;
}

// Whether the bytes A and B name may be the same byte of memory.
static bool mayBeSameByte(const ByteOperand &A, const ByteOperand &B, const TargetRegisterInfo &TRI) {
  if (A.K == ByteOperand::Imm || B.K == ByteOperand::Imm)
    return false;
  // A direct-page register is reached only by naming it.
  if (A.K == ByteOperand::Dir || B.K == ByteOperand::Dir)
    return A.K == B.K && TRI.regsOverlap(A.Base, B.Base);
  return A.Base != B.Base || A.Val == B.Val;
}

// Two byte instructions on the two halves of one 16-bit location, with the
// low half in B and the high in A, are the 16-bit instruction on D:
//     ldb <__rs0lo ; lda <__rs0hi   ->   ldd <__rs0
//     ldb 9,s ; lda 8,s             ->   ldd 8,s
//     stb 1,s ; sta ,s              ->   std ,s
//     addb 9,s ; adca 8,s           ->   addd 8,s
//     subb #$10 ; sbca #$27         ->   subd #$2710
// Narrowed 16-bit arithmetic leaves these where its operands and results are
// already adjacent bytes; fusing them moves no value to another register.
// The pair's flags differ from the 16-bit instruction's only in Z (the pair
// has the last byte's) and, when the low byte comes last, in N: those must be
// dead. An add or subtract takes low then high, joined by the carry, and
// leaves C and V as the 16-bit form does.
//
// The low half of an add or subtract is often stored before the high half is
// computed, and a loaded low byte before the high byte is fetched. A store
// leaves the carry and both accumulators alone, so the 16-bit operation can
// come first:
//     addb 9,s ; stb 1,s ; adca 8,s   ->   addd 8,s ; stb 1,s
// provided the store does not write the byte the high half reads. What
// follows is then usually `sta ,s`, and the two stores are the next pair.
bool MC6809LateOptimization::fuseBytePairs(MachineBasicBlock &MBB) const {
  MachineFunction &MF = *MBB.getParent();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  if (!MF.getRegInfo().tracksLiveness())
    return false;
  auto NextReal = [&](MachineBasicBlock::iterator It) {
    for (++It; It != MBB.end() && It->isDebugInstr(); ++It)
      ;
    return It;
  };
  // The 16-bit instruction of Op on the word W, before Before.
  auto Build = [&](const BytePairOp &Op, const ByteOperand &W, MachineInstr &Before, bool Store) -> MachineInstr * {
    const DebugLoc &DL = Before.getDebugLoc();
    switch (W.K) {
    case ByteOperand::Imm:
      return BuildMI(MBB, Before, DL, TII.get(Op.WideImm)).addImm(W.Val);
    case ByteOperand::Dir:
      if (Store)
        return BuildMI(MBB, Before, DL, TII.get(Op.WideDir)).addReg(W.Base, RegState::Undef).addReg(W.Base, RegState::ImplicitDefine);
      return BuildMI(MBB, Before, DL, TII.get(Op.WideDir)).addReg(W.Base, getKillRegState(W.Kill));
    case ByteOperand::Idx: {
      unsigned Opc = MC6809InstrInfo::getIdxFormForOffset(Op.WideIdx, W.Val);
      if (!Opc)
        return nullptr;
      MachineInstrBuilder MIB = BuildMI(MBB, Before, DL, TII.get(Opc));
      if (*MC6809InstrInfo::getIdxForm(Opc) != MC6809::IdxForm::O0)
        MIB.addImm(W.Val);
      return MIB.addReg(W.Base);
    }
    default:
      return nullptr;
    }
  };

  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &X = *It;
    if (X.isDebugInstr()) {
      ++It;
      continue;
    }
    auto YIt = NextReal(It);
    if (YIt == MBB.end())
      break;
    MachineInstr &Y = *YIt;
    bool Fused = false;
    for (const BytePairOp &Op : BytePairOps) {
      bool Store = &Op == &ByteStoreOp;
      ByteOperand XLo = byteOperandOf(X, Op.LoIdx, Op.LoDir, Op.LoImm);
      ByteOperand XHi = Op.Chain ? ByteOperand() : byteOperandOf(X, Op.HiIdx, Op.HiDir, Op.HiImm);
      // Adjacent halves, in either order unless the carry joins them.
      ByteOperand W;
      bool LowLast = false;
      if (XLo.K != ByteOperand::None) {
        W = wordOf(XLo, byteOperandOf(Y, Op.HiIdx, Op.HiDir, Op.HiImm), TRI);
      } else if (XHi.K != ByteOperand::None) {
        W = wordOf(byteOperandOf(Y, Op.LoIdx, Op.LoDir, Op.LoImm), XHi, TRI);
        LowLast = true;
      }
      if (W.K != ByteOperand::None && flagDeadAfter(MBB, Y, MC6809::Z, TRI) && (!LowLast || flagDeadAfter(MBB, Y, MC6809::N, TRI))) {
        if (MachineInstr *New = Build(Op, W, X, Store)) {
          It = New->getIterator();
          X.eraseFromParent();
          Y.eraseFromParent();
          Fused = true;
          break;
        }
      }
      // The low half's result stored between the halves (for a load, the
      // low byte itself, saved before the high byte is fetched).
      if (Store || XLo.K == ByteOperand::None)
        continue;
      ByteOperand Stored = byteOperandOf(Y, ByteStoreOp.LoIdx, ByteStoreOp.LoDir, 0);
      auto ZIt = Stored.K != ByteOperand::None ? NextReal(YIt) : MBB.end();
      if (ZIt == MBB.end())
        continue;
      ByteOperand ZHi = byteOperandOf(*ZIt, Op.HiIdx, Op.HiDir, Op.HiImm);
      W = wordOf(XLo, ZHi, TRI);
      if (W.K == ByteOperand::None || mayBeSameByte(Stored, ZHi, TRI))
        continue;
      // The store's flags now follow where the high half's did.
      if (!flagDeadAfter(MBB, *ZIt, MC6809::N, TRI) || !flagDeadAfter(MBB, *ZIt, MC6809::Z, TRI) || !flagDeadAfter(MBB, *ZIt, MC6809::V, TRI))
        continue;
      if (MachineInstr *New = Build(Op, W, X, false)) {
        X.eraseFromParent();
        ZIt->eraseFromParent();
        // Y, the store, comes next: it may be half of a pair itself.
        It = std::next(New->getIterator());
        Fused = true;
        break;
      }
    }
    if (Fused) {
      ++NumBytePairsFused;
      Changed = true;
      continue; // look again from the new instruction
    }
    ++It;
  }
  return Changed;
}

// The direct-page register MI loads from or stores to, and the register it
// loads or stores: one of LoadReg and StoreReg is set, with Slot, or none.
static void directPageAccess(const MachineInstr &MI, Register &LoadReg, Register &StoreReg, Register &Slot) {
  LoadReg = dpLoadValueReg(MI.getOpcode());
  StoreReg = dpStoreValueReg(MI.getOpcode());
  Slot = Register();
  if ((LoadReg || StoreReg) && MI.getOperand(0).isReg() && MI.getOperand(0).getReg().isPhysical())
    Slot = MI.getOperand(0).getReg();
  else
    LoadReg = StoreReg = Register();
}

// What MI does to the record of which register holds which direct-page
// register. Every concrete instruction is marked as having side effects, so
// that flag says nothing here. What ends a mirror is a def of its holder or
// of its slot, and each instruction names the registers it writes; a call,
// a trap or inline assembly may write anything.
static void stepHeldSlots(MC6809ValueTracker &T, MachineInstr &MI) {
  if (MI.isDebugInstr())
    return;
  bool WritesAnything = MI.isCall() || MI.isInlineAsm() || MI.getOpcode() == MC6809::SWIx || MI.getOpcode() == MC6809::SWI2x || MI.getOpcode() == MC6809::SWI3x || MI.getOpcode() == MC6809::OS9x;
  for (const MachineOperand &MO : MI.operands())
    WritesAnything |= MO.isRegMask();
  if (WritesAnything) {
    T.clear();
    return;
  }
  Register LoadReg, StoreReg, Slot;
  directPageAccess(MI, LoadReg, StoreReg, Slot);
  if (MI.mayStore())
    T.storeAlias(MI, false, Register());
  for (const MachineOperand &MO : MI.operands())
    if (MO.isReg() && MO.isDef() && MO.getReg().isPhysical()) {
      T.clearHolder(MO.getReg());
      T.clearBase(MO.getReg());
    }
  if (LoadReg)
    T.set({Slot, 0}, LoadReg, MI);
  else if (StoreReg)
    T.set({Slot, 0}, StoreReg, MI);
}

static void extendKnownRegLiveness(MachineInstr &MI, unsigned I, const TargetRegisterInfo &TRI);
static bool extendHolderLiveness(MachineInstr &MI, Register Holder, const TargetRegisterInfo &TRI);
static unsigned sameAccessOf(unsigned Opc, Register To, bool IsStore);
static unsigned sameLoadOf(unsigned Opc, Register To);
static bool accumulatorDeadAfter(const MachineBasicBlock &MBB, MachineBasicBlock::const_iterator From, const TargetRegisterInfo &TRI, bool TrustLiveOuts);

// Access, a load or store of D, made again ahead of Before as Opc, the same
// access of an index register: its operands, and what it says besides its
// own D and flags, which is that a store into the direct page defines the
// register kept there.
static MachineInstr *buildSameAccess(MachineBasicBlock &MBB, MachineBasicBlock::iterator Before, const MachineInstr &Access, unsigned Opc, const TargetInstrInfo &TII, const TargetRegisterInfo &TRI) {
  MachineInstrBuilder Direct = BuildMI(MBB, Before, Access.getDebugLoc(), TII.get(Opc));
  for (const MachineOperand &MO : Access.explicit_operands())
    Direct.add(MO);
  for (const MachineOperand &MO : Access.implicit_operands())
    if (MO.isReg() && !TRI.regsOverlap(MO.getReg(), MC6809::AD) && !TRI.regsOverlap(MO.getReg(), MC6809::CC))
      Direct.add(MO);
  Direct.cloneMemRefs(Access);
  Direct->setFlags(Access.getFlags());
  return Direct;
}

// Drop a direct-page load whose value register still provably holds the same
// slot's contents, from an earlier identical load or from the store that
// filled the slot:
//     ldd <__rs0> ; std <__rs1> ; ldd <__rs0>   ->   ldd <__rs0> ; std <__rs1>
//     addd #-1 ; std <__rs0> ; ldd <__rs0>      ->   addd #-1 ; std <__rs0>
//     std <__rs0> ; ldb <__rs0lo> ; lda <__rs0hi>   ->   std <__rs0>
// The store copies D out without disturbing D, so the reload is pure waste.
// Which register holds which slot is MC6809ValueTracker's: a store naming an
// overlapping imaginary register drops the mirror, as does a def of the
// holder; a call or inline assembly drops everything. Nothing else reaches a
// direct-page register: it is the compiler's own, as a machine register is,
// and no pointer leads to it. The dropped load's N/Z/V must be dead, or
// still exactly what the access that set up the mirror left (both loads and
// stores set N and Z from the value and clear V) with nothing in between
// rewriting them.
//
// HeldOnEntry is what the registers hold where the block starts, on every
// way into it (elideLoadsHeldOnEntry). A load of one of those goes as well,
// if its flags are dead, and the register is made live back to wherever it
// was written.
bool MC6809LateOptimization::elideRedundantLoad(MachineBasicBlock &MBB, ArrayRef<HeldSlot> HeldOnEntry) const {
  MachineFunction &MF = *MBB.getParent();
  const auto &TRI = *MF.getSubtarget().getRegisterInfo();
  if (!MF.getRegInfo().tracksLiveness())
    return false;
  bool Changed = false;

  auto ModifiesFlags = [&](const MachineInstr &I) { return I.modifiesRegister(MC6809::N, &TRI) || I.modifiesRegister(MC6809::Z, &TRI) || I.modifiesRegister(MC6809::V, &TRI); };
  auto ReadsFlags = [&](const MachineInstr &I) { return I.readsRegister(MC6809::N, &TRI) || I.readsRegister(MC6809::Z, &TRI) || I.readsRegister(MC6809::V, &TRI); };
  // The flags MI leaves are dead: the first later flag access writes them,
  // or none reads them before the block ends and they are not live out.
  auto FlagsDeadAfter = [&](MachineInstr &MI) {
    for (auto FIt = std::next(MI.getIterator()); FIt != MBB.end(); ++FIt) {
      if (ReadsFlags(*FIt))
        return false;
      if (ModifiesFlags(*FIt))
        return true;
    }
    LivePhysRegs LiveOut(TRI);
    LiveOut.addLiveOuts(MBB);
    return !LiveOut.contains(MC6809::N) && !LiveOut.contains(MC6809::Z) && !LiveOut.contains(MC6809::V) && !LiveOut.contains(MC6809::NZ);
  };

  // A value moved from one register to another by way of a direct-page
  // register that is then dead:
  //     stx <__rs0 ; ldd <__rs0                    ->   tfr x,d
  //     stx <__rs0 ; ldb <__rs0lo ; lda <__rs0hi   ->   tfr x,d
  // The store goes too (elideDeadDPStore), which is the gain: against a
  // store that has to stay, the direct-page load is the cheaper instruction.
  // So the mirror must come from a store, nothing may read the slot between
  // it and the load, and the slot must be dead after. A transfer sets no
  // flags, so the load's must be dead.
  bool Is6309 = MF.getSubtarget<MC6809Subtarget>().has6309();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  auto Transferable = [&](Register R) { return R == MC6809::AD || R == MC6809::IX || R == MC6809::IY || R == MC6809::SU || (Is6309 && R == MC6809::AW); };
  // No part of Slot is live after MI.
  auto SlotDeadAfter = [&](MachineInstr &MI, Register Slot) {
    LivePhysRegs Live(TRI);
    Live.addLiveOuts(MBB);
    for (auto It = MBB.end(); It != std::next(MI.getIterator());)
      if (!(--It)->isDebugInstr())
        Live.stepBackward(*It);
    for (MCRegAliasIterator AI(Slot, &TRI, /*IncludeSelf=*/true); AI.isValid(); ++AI)
      if (Live.contains(*AI))
        return false;
    return true;
  };
  // The mirror W of Slot can stand in for a load at Last (the load itself,
  // or the second of a pair of byte loads): W is a store, and nothing from
  // it up to the first load First reads Slot.
  auto StoreFeedsOnly = [&](const MC6809ValueTracker::Mirror &W, Register Slot, MachineInstr &First, MachineInstr &Last) {
    if (!W.Est || !dpStoreValueReg(W.Est->getOpcode()))
      return false;
    for (const MachineInstr &I : instructionsWithoutDebug(std::next(MachineBasicBlock::iterator(W.Est)), MachineBasicBlock::iterator(First)))
      if (I.readsRegister(Slot, &TRI))
        return false;
    return FlagsDeadAfter(Last) && SlotDeadAfter(Last, Slot);
  };
  auto Transfer = [&](MachineInstr &At, Register Dst, Register Src) {
    MC6809ValueTracker::clearKillsToPriorDef(At, Src, TRI);
    BuildMI(MBB, At, At.getDebugLoc(), TII.get(MC6809::TFRp)).addDef(Dst).addUse(Src);
    ++NumDPReloadsToTransfer;
    Changed = true;
  };

  MC6809ValueTracker T(MF, TRI);
  for (const HeldSlot &H : HeldOnEntry)
    T.setHeld(H.Slot, H.Reg);
  for (MachineInstr &MI : llvm::make_early_inc_range(MBB)) {
    if (MI.isDebugInstr())
      continue;
    Register LoadReg, StoreReg, Slot;
    directPageAccess(MI, LoadReg, StoreReg, Slot);

    if (LoadReg) {
      MC6809ValueTracker::Key K{Slot, 0};
      MC6809ValueTracker::Mirror *M = T.find(K);
      // Held since before the block. There is no access here whose flags
      // could stand for the load's.
      if (M && M->Reg == LoadReg && !M->Est && FlagsDeadAfter(MI) && extendHolderLiveness(MI, LoadReg, TRI)) {
        MI.eraseFromParent();
        ++NumDPReloadsHeldOnEntry;
        Changed = true;
        continue;
      }
      if (M && M->Reg == LoadReg && M->Est) {
        MachineInstr &Prior = *M->Est;
        bool Ok = FlagsDeadAfter(MI);
        if (!Ok) {
          // Live, but the same as the prior access left them?
          Ok = true;
          for (auto BIt = std::next(Prior.getIterator()); BIt != MI.getIterator(); ++BIt)
            if (ModifiesFlags(*BIt) || BIt->modifiesRegister(MC6809::NZ, &TRI))
              Ok = false;
          if (Ok)
            for (Register F : {MC6809::N, MC6809::Z, MC6809::V, MC6809::NZ})
              Prior.clearRegisterDeads(F);
        }
        if (Ok) {
          MC6809ValueTracker::clearKillsBeforeErasing(MI, TRI);
          MI.eraseFromParent();
          ++NumDPReloadsElided;
          Changed = true;
          continue;
        }
      }
      // The slot's value is in another register: transfer it.
      if (M && M->Reg.isValid() && M->Reg != LoadReg && Transferable(LoadReg) && Transferable(M->Reg) && StoreFeedsOnly(*M, Slot, MI, MI)) {
        Register Src = M->Reg;
        // The load may be marked as defining more than the transfer does.
        MC6809ValueTracker::clearKillsBeforeErasing(MI, TRI, LoadReg);
        Transfer(MI, LoadReg, Src);
        MI.eraseFromParent();
        T.clearHolder(LoadReg);
        T.clearBase(LoadReg);
        continue;
      }
      // The slot's value is in D, which fetched it from memory for the
      // store and is wanted for nothing else, and the slot is read again
      // later, so that the store stays:
      //     ldd 4,y ; std <__rs0 ; ldx <__rs0   ->   ldx 4,y ; stx <__rs0
      // The word is fetched through the register that wants it. Nothing
      // from the fetch to here may read or write either register (the fetch
      // itself may address through the index register). Each of the three
      // sets N and Z from the word and clears V, and so does each of the
      // two.
      if (M && M->Reg == MC6809::AD && M->Est && (LoadReg == MC6809::IX || LoadReg == MC6809::IY || LoadReg == MC6809::SU) && M->Est->getIterator() != MBB.begin()) {
        MachineInstr &Store = *M->Est;
        MachineInstr &Fetch = *prev_nodbg(MachineBasicBlock::iterator(Store), MBB.begin());
        unsigned FetchOpc = sameLoadOf(Fetch.getOpcode(), LoadReg);
        unsigned StoreOpc = sameAccessOf(Store.getOpcode(), LoadReg, /*IsStore=*/true);
        bool Ok = FetchOpc && StoreOpc && accumulatorDeadAfter(MBB, MachineBasicBlock::const_iterator(MI), TRI, /*TrustLiveOuts=*/true);
        bool FlagsKept = true;
        if (Ok)
          for (const MachineInstr &I : instructionsWithoutDebug(std::next(MachineBasicBlock::iterator(Store)), MachineBasicBlock::iterator(MI))) {
            for (Register R : {Register(MC6809::AD), LoadReg})
              Ok &= !I.readsRegister(R, &TRI) && !I.modifiesRegister(R, &TRI);
            // `abx` names neither register it uses.
            Ok &= I.getOpcode() != MC6809::ABXx;
            FlagsKept &= !ModifiesFlags(I) && !I.modifiesRegister(MC6809::NZ, &TRI);
          }
        if (Ok && (FlagsKept || FlagsDeadAfter(MI))) {
          buildSameAccess(MBB, Fetch.getIterator(), Fetch, FetchOpc, TII, TRI);
          MachineInstr *Kept = buildSameAccess(MBB, Store.getIterator(), Store, StoreOpc, TII, TRI);
          Fetch.eraseFromParent();
          Store.eraseFromParent();
          MI.eraseFromParent();
          T.clearHolder(MC6809::AD);
          T.clearHolder(LoadReg);
          T.clearBase(LoadReg);
          T.set(K, LoadReg, *Kept);
          ++NumFetchesThroughReader;
          Changed = true;
          continue;
        }
      }
      // One byte of a slot whose whole value a register holds, loaded into
      // that register's own byte of it:
      //     std <__rs0 ; ldb <__rs0lo ; lda <__rs0hi
      // B and A already are those bytes. A byte load sets N and Z from the
      // byte, not from the word the mirror's access left them for, so here
      // the load's flags have to be dead. (A mirror of the byte itself that
      // has gone stale is no mirror.)
      if (!M || !M->Reg.isValid()) {
        bool Held = false;
        for (auto &E : T.entries()) {
          const MC6809ValueTracker::Mirror &W = E.second;
          if (!W.Reg.isValid() || !W.Est || !W.IsImaginary || E.first.Offset != 0 || !TRI.isSuperRegister(Slot, E.first.Base))
            continue;
          int InSlot = MC6809InstrInfo::getSubRegByteOffset(TRI, E.first.Base, Slot);
          Held = InSlot >= 0 && W.Reg != LoadReg && MC6809InstrInfo::getSubRegByteOffset(TRI, W.Reg, LoadReg) == InSlot;
          if (Held)
            break;
        }
        if (Held && FlagsDeadAfter(MI)) {
          MC6809ValueTracker::clearKillsBeforeErasing(MI, TRI);
          MI.eraseFromParent();
          ++NumDPByteReloadsElided;
          Changed = true;
          continue;
        }
        // Both bytes of a slot another register holds, loaded into B and A
        // one after the other: that is the word, transferred to D. Seen at
        // the second load, looking back at the first.
        auto PIt = MI.getIterator();
        MachineInstr *First = nullptr;
        while (PIt != MBB.begin()) {
          --PIt;
          if (!PIt->isDebugInstr()) {
            First = &*PIt;
            break;
          }
        }
        Register FirstReg = First ? dpLoadValueReg(First->getOpcode()) : Register();
        bool Halves = (LoadReg == MC6809::AA && FirstReg == MC6809::AB) || (LoadReg == MC6809::AB && FirstReg == MC6809::AA);
        if (Halves && First->getOperand(0).isReg()) {
          Register FirstSlot = First->getOperand(0).getReg();
          for (auto &E : T.entries()) {
            const MC6809ValueTracker::Mirror &W = E.second;
            Register Whole = E.first.Base;
            if (!W.Reg.isValid() || !W.IsImaginary || E.first.Offset != 0 || W.Reg == MC6809::AD || !Transferable(W.Reg) || !TRI.isSuperRegister(Slot, Whole) || !TRI.isSuperRegister(FirstSlot, Whole))
              continue;
            // Each byte into D's byte at the same position.
            if (MC6809InstrInfo::getSubRegByteOffset(TRI, Whole, Slot) != MC6809InstrInfo::getSubRegByteOffset(TRI, MC6809::AD, LoadReg) ||
                MC6809InstrInfo::getSubRegByteOffset(TRI, Whole, FirstSlot) != MC6809InstrInfo::getSubRegByteOffset(TRI, MC6809::AD, FirstReg))
              continue;
            if (!StoreFeedsOnly(W, Whole, *First, MI))
              continue;
            Register Src = W.Reg;
            Transfer(MI, MC6809::AD, Src);
            First->eraseFromParent();
            MI.eraseFromParent();
            T.clearHolder(MC6809::AD);
            T.clearBase(MC6809::AD);
            Held = true;
            break;
          }
          if (Held)
            continue;
        }
      }
    }

    stepHeldSlots(T, MI);
  }
  return Changed;
}

// Drop a store to a direct-page register that nothing reads before the
// register is written again, or before the end of a block it is not live out
// of:
//     ldd <__rs0 ; std <__rs2 ; addd <__rs1 ; std <__rs2 ; lsra ; rorb ; std <__rs2
// A chain computed in D stores each step to the value's direct-page home,
// and only the last store is read. A direct-page register is private memory
// that only an instruction naming it reaches, so its liveness is exact: the
// walk is bottom-up with the block's live-outs. The store's N, Z and V must
// be dead as well. A clear of one of its bytes goes the same way.
bool MC6809LateOptimization::elideDeadDPStore(MachineBasicBlock &MBB) const {
  MachineFunction &MF = *MBB.getParent();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();
  if (!MF.getRegInfo().tracksLiveness())
    return false;
  LivePhysRegs Live(TRI);
  Live.addLiveOuts(MBB);
  // R, a register inside it, or one containing it, is live.
  auto AnyLive = [&](Register R) {
    for (MCRegAliasIterator AI(R, &TRI, /*IncludeSelf=*/true); AI.isValid(); ++AI)
      if (Live.contains(*AI))
        return true;
    return false;
  };
  bool Changed = false;
  for (MachineInstr &MI : llvm::make_early_inc_range(llvm::reverse(MBB))) {
    if (MI.isDebugInstr())
      continue;
    // A store, or a clear, which writes the register as a store does and
    // resets the carry as well.
    bool IsClear = MI.getOpcode() == MC6809::CLRd;
    if ((IsClear || dpStoreValueReg(MI.getOpcode())) && MI.getNumExplicitOperands() == 1 && MI.getOperand(0).isReg() && MI.getOperand(0).getReg().isPhysical()) {
      Register Slot = MI.getOperand(0).getReg();
      // A direct-page register, or one byte of a 16-bit one (the bytes are
      // in no register class of their own).
      bool Imaginary = MC6809::Imag8RegClass.contains(Slot) || MC6809::Imag16RegClass.contains(Slot);
      for (MCSuperRegIterator SI(Slot, &TRI); SI.isValid() && !Imaginary; ++SI)
        Imaginary = MC6809::Imag16RegClass.contains(*SI);
      if (Imaginary && !AnyLive(Slot) && !AnyLive(MC6809::N) && !AnyLive(MC6809::Z) && !AnyLive(MC6809::V) && !(IsClear && AnyLive(MC6809::C))) {
        // No instruction reads the slot, but a debug value may name it: up
        // to the next write of the slot it follows the register that was
        // stored while that still holds the value, and is unknown after.
        Register Value = IsClear ? Register() : dpStoreValueReg(MI.getOpcode());
        for (MachineInstr &After : make_range(std::next(MachineBasicBlock::iterator(MI)), MBB.end())) {
          if (!After.isDebugInstr()) {
            if (After.modifiesRegister(Slot, &TRI))
              break;
            if (Value && After.modifiesRegister(Value, &TRI))
              Value = Register();
            continue;
          }
          if (!After.isDebugValue())
            continue;
          for (MachineOperand &MO : After.debug_operands()) {
            if (!MO.isReg() || !MO.getReg().isPhysical() || !TRI.regsOverlap(MO.getReg(), Slot))
              continue;
            if (Value && MO.getReg() == Slot)
              MO.setReg(Value);
            else
              After.setDebugValueUndef();
          }
        }
        MI.eraseFromParent();
        ++NumDeadDPStores;
        Changed = true;
        continue;
      }
    }
    Live.stepBackward(MI);
  }
  return Changed;
}

//===----------------------------------------------------------------------===//
// Constants a register already holds
//===----------------------------------------------------------------------===//
//
// A constant is loaded wherever it is wanted, whatever the register holds:
// the start value of a guarded loop is loaded for the skipped-loop result
// and again for the loop, a second field is zeroed with a fresh
// `clra ; clrb`, the high byte of a zero-extended value is cleared again
// for the next one. A forward scan over the function, block states joined
// at merges, knows which constants the accumulator bytes and the index
// registers hold; a load of the constant already there goes, and a 16-bit
// load one of whose bytes is already there loads only the other. A branch
// on equality adds what it has just proved: where `cmpx #0 ; beq` goes, X
// is zero, and `return NULL` there needs no load.
//
// The bytes of the direct-page imaginary registers are followed in the same
// way. Only an instruction that names such a register reaches it, so a
// byte is known after it is cleared or a known register is stored to it,
// and a second clear or store of the same number goes like a second load.

namespace {

// The registers followed: the accumulator bytes and the index registers
// (D, W and Q are made of the bytes), then every byte of the direct-page
// imaginary registers.
enum : unsigned { KA, KB, KE, KF, KX, KY, KU, NumRealKnown };
constexpr unsigned MaxKnown = 48;
constexpr unsigned MaxFollowedImag8 = 16;

struct KnownRegTable {
  SmallVector<MCPhysReg, MaxKnown> Regs;
  // An imaginary register's bytes, high first, as places in Regs.
  DenseMap<MCPhysReg, SmallVector<unsigned, 2>> ImaginaryBytes;
};

struct KnownConstants {
  std::array<std::optional<uint16_t>, MaxKnown> Val;
  bool operator==(const KnownConstants &O) const { return Val == O.Val; }
  bool operator!=(const KnownConstants &O) const { return !(*this == O); }
  // Keep what both agree on.
  void meet(const KnownConstants &O) {
    for (unsigned I = 0; I < MaxKnown; ++I)
      if (Val[I] != O.Val[I])
        Val[I].reset();
  }
};

// A followed register and the value it is given.
using KnownPiece = std::pair<unsigned, uint16_t>;

struct ConstantLoad {
  Register Reg;
  uint32_t Value;
};

} // namespace

static const KnownRegTable &knownRegTable(const TargetRegisterInfo &TRI) {
  static const KnownRegTable Table = [&TRI] {
    KnownRegTable T;
    T.Regs.assign({MC6809::AA, MC6809::AB, MC6809::AE, MC6809::AF, MC6809::IX, MC6809::IY, MC6809::SU});
    auto Place = [&T](MCPhysReg Byte) {
      auto [It, New] = T.ImaginaryBytes.try_emplace(Byte);
      if (New) {
        It->second.push_back(T.Regs.size());
        T.Regs.push_back(Byte);
      }
      return It->second.front();
    };
    // The class has room for 256 byte registers; the first few are the
    // ones in use, and one that is not followed is simply never known.
    for (MCPhysReg R : make_range(MC6809::Imag8RegClass.begin(), MC6809::Imag8RegClass.begin() + std::min(MC6809::Imag8RegClass.getNumRegs(), MaxFollowedImag8)))
      Place(R);
    for (MCPhysReg R : MC6809::Imag16RegClass) {
      MCPhysReg HiReg = TRI.getSubReg(R, MC6809::sub_hi_byte), LoReg = TRI.getSubReg(R, MC6809::sub_lo_byte);
      if (!HiReg || !LoReg || T.Regs.size() + 2 > MaxKnown)
        continue;
      unsigned Hi = Place(HiReg);
      unsigned Lo = Place(LoReg);
      T.ImaginaryBytes[R] = {Hi, Lo};
    }
    assert(T.Regs.size() <= MaxKnown && "more registers to follow than there is room for");
    return T;
  }();
  return Table;
}

// The real followed registers that make up R, high byte first, with the
// part of V each one gets. None for a register that is not followed.
static void knownPiecesOf(Register R, uint32_t V, SmallVectorImpl<KnownPiece> &P) {
  switch (R.id()) {
  case MC6809::AA:
    P.push_back({KA, V & 0xff});
    break;
  case MC6809::AB:
    P.push_back({KB, V & 0xff});
    break;
  case MC6809::AE:
    P.push_back({KE, V & 0xff});
    break;
  case MC6809::AF:
    P.push_back({KF, V & 0xff});
    break;
  case MC6809::AD:
    P.push_back({KA, (V >> 8) & 0xff});
    P.push_back({KB, V & 0xff});
    break;
  case MC6809::AW:
    P.push_back({KE, (V >> 8) & 0xff});
    P.push_back({KF, V & 0xff});
    break;
  case MC6809::AQ:
    P.push_back({KA, (V >> 24) & 0xff});
    P.push_back({KB, (V >> 16) & 0xff});
    P.push_back({KE, (V >> 8) & 0xff});
    P.push_back({KF, V & 0xff});
    break;
  case MC6809::IX:
    P.push_back({KX, V & 0xffff});
    break;
  case MC6809::IY:
    P.push_back({KY, V & 0xffff});
    break;
  case MC6809::SU:
    P.push_back({KU, V & 0xffff});
    break;
  default:
    break;
  }
}

// The constant in R, if every part of it is known.
static std::optional<uint32_t> knownValueOf(Register R, const KnownConstants &K) {
  SmallVector<KnownPiece, 4> P;
  knownPiecesOf(R, 0, P);
  if (P.empty())
    return std::nullopt;
  uint32_t V = 0;
  for (const KnownPiece &Piece : P) {
    if (!K.Val[Piece.first])
      return std::nullopt;
    V = (V << (Piece.first >= KX ? 16 : 8)) | *K.Val[Piece.first];
  }
  return V;
}

// The width in bits of a register a transfer can carry a constant between.
static unsigned knownRegBits(Register R) {
  switch (R.id()) {
  case MC6809::AA:
  case MC6809::AB:
  case MC6809::AE:
  case MC6809::AF:
    return 8;
  case MC6809::AD:
  case MC6809::AW:
  case MC6809::IX:
  case MC6809::IY:
  case MC6809::SU:
    return 16;
  default:
    return 0;
  }
}

// MI as a load of a plain number into a register (not of an address).
static std::optional<ConstantLoad> constantLoadOf(const MachineInstr &MI) {
  Register R;
  switch (MI.getOpcode()) {
  case MC6809::CLRAa:
    return ConstantLoad{MC6809::AA, 0};
  case MC6809::CLRBa:
    return ConstantLoad{MC6809::AB, 0};
  case MC6809::CLREa:
    return ConstantLoad{MC6809::AE, 0};
  case MC6809::CLRFa:
    return ConstantLoad{MC6809::AF, 0};
  case MC6809::CLRDa:
    return ConstantLoad{MC6809::AD, 0};
  case MC6809::CLRWa:
    return ConstantLoad{MC6809::AW, 0};
  case MC6809::LDAi8:
    R = MC6809::AA;
    break;
  case MC6809::LDBi8:
    R = MC6809::AB;
    break;
  case MC6809::LDEi8:
    R = MC6809::AE;
    break;
  case MC6809::LDFi8:
    R = MC6809::AF;
    break;
  case MC6809::LDDi16:
    R = MC6809::AD;
    break;
  case MC6809::LDWi16:
    R = MC6809::AW;
    break;
  case MC6809::LDXi16:
    R = MC6809::IX;
    break;
  case MC6809::LDYi16:
    R = MC6809::IY;
    break;
  case MC6809::LDUi16:
    R = MC6809::SU;
    break;
  default:
    return std::nullopt;
  }
  if (MI.getNumExplicitOperands() != 1 || !MI.getOperand(0).isImm())
    return std::nullopt;
  return ConstantLoad{R, uint32_t(MI.getOperand(0).getImm())};
}

static Register constantLoadReg(const MachineInstr &MI) {
  auto L = constantLoadOf(MI);
  return L ? L->Reg : Register();
}

// A result that is a constant on every way into a shared block is loaded
// into D on each way and moved at the block's start:
//
//     L1: clra ; clrb ; bra L3
//     L2: ldd #12
//     L3: tfr d,x ; leas 10,s ; puls y,u,pc
//
// Each way can load its constant where the result goes (`ldx #0`, `ldx #12`)
// and the transfer goes: two bytes and six cycles less on every path, and a
// byte more for each `clra ; clrb` that becomes a three-byte load. Taken when
// every predecessor ends in such a load and goes only to the block, nothing
// after the load reads D, the result register or the flags, D is dead after
// the transfer, and the bytes do not grow.
bool MC6809LateOptimization::constantResultInPlace(MachineFunction &MF) const {
  const auto &STI = MF.getSubtarget<MC6809Subtarget>();
  const TargetInstrInfo &TII = *STI.getInstrInfo();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  bool Changed = false;
  auto IsFlag = [](Register R) { return R == MC6809::NZ || R == MC6809::N || R == MC6809::Z || R == MC6809::V || R == MC6809::C || R == MC6809::CC; };
  auto Size = [&](const MachineInstr &MI) { return TII.getInstSizeInBytes(MI); };
  for (MachineBasicBlock &J : MF) {
    if (&J == &MF.front() || J.pred_empty() || J.isEHPad() || J.hasAddressTaken())
      continue;
    auto TfrIt = J.getFirstNonDebugInstr();
    if (TfrIt == J.end() || TfrIt->getOpcode() != MC6809::TFRp || TfrIt->getOperand(1).getReg() != MC6809::AD)
      continue;
    Register R = TfrIt->getOperand(0).getReg();
    unsigned LoadOpc;
    switch (R) {
    case MC6809::IX:
      LoadOpc = MC6809::LDXi16;
      break;
    case MC6809::IY:
      LoadOpc = MC6809::LDYi16;
      break;
    case MC6809::SU:
      LoadOpc = MC6809::LDUi16;
      break;
    case MC6809::AW:
      LoadOpc = MC6809::LDWi16;
      break;
    default:
      continue;
    }
    // D and the flags dead after the transfer.
    LivePhysRegs Live(TRI);
    Live.addLiveOuts(J);
    for (MachineInstr &MI : reverse(J))
      if (&MI != &*TfrIt)
        Live.stepBackward(MI);
      else
        break;
    if (!Live.available(MRI, MC6809::AD) || !Live.available(MRI, MC6809::N) || !Live.available(MRI, MC6809::Z) || !Live.available(MRI, MC6809::V) || !Live.available(MRI, MC6809::C))
      continue;
    if (MF.getJumpTableInfo() && any_of(MF.getJumpTableInfo()->getJumpTables(), [&](const MachineJumpTableEntry &E) { return is_contained(E.MBBs, &J); }))
      continue;
    // Each way in: the instructions that put a constant in D, and the value.
    struct Way {
      MachineBasicBlock *P;
      SmallVector<MachineInstr *, 2> Loads;
      uint32_t Value;
    };
    SmallVector<Way, 4> Ways;
    bool All = true;
    int Bytes = -int(Size(*TfrIt));
    for (MachineBasicBlock *P : J.predecessors()) {
      Way W{P, {}, 0};
      std::optional<uint32_t> Hi, Lo;
      bool OK = P->succ_size() == 1;
      for (auto It = P->getFirstTerminator(); OK && It != P->begin() && !(Hi && Lo);) {
        MachineInstr &MI = *--It;
        if (MI.isDebugInstr())
          continue;
        auto L = constantLoadOf(MI);
        if (L && (L->Reg == MC6809::AD || L->Reg == MC6809::AA || L->Reg == MC6809::AB)) {
          if (L->Reg == MC6809::AD) {
            if (!Hi)
              Hi = (L->Value >> 8) & 0xff;
            if (!Lo)
              Lo = L->Value & 0xff;
          } else if (L->Reg == MC6809::AA) {
            if (!Hi)
              Hi = L->Value & 0xff;
          } else if (!Lo) {
            Lo = L->Value & 0xff;
          }
          W.Loads.push_back(&MI);
          continue;
        }
        // Between the loads and the end: nothing that reads or writes D or
        // the result register, reads the flags, or calls.
        if (MI.isCall() || MI.isInlineAsm() ||
            any_of(MI.operands(), [&](const MachineOperand &MO) { return MO.isRegMask() || (MO.isReg() && MO.getReg() && (TRI.regsOverlap(MO.getReg(), MC6809::AD) || TRI.regsOverlap(MO.getReg(), R) || (MO.isUse() && IsFlag(MO.getReg())))); }))
          OK = false;
      }
      if (!OK || !Hi || !Lo) {
        All = false;
        break;
      }
      W.Value = (*Hi << 8) | *Lo;
      for (MachineInstr *L : W.Loads)
        Bytes -= Size(*L);
      Bytes += (R == MC6809::AW && W.Value == 0) ? 2 : (R == MC6809::IY || R == MC6809::AW) ? 4 : 3;
      Ways.push_back(W);
    }
    if (!All || Ways.empty() || Bytes > 0)
      continue;
    for (Way &W : Ways) {
      MachineInstr *Last = W.Loads.front(); // the latest, found first
      const DebugLoc DL = Last->getDebugLoc();
      if (R == MC6809::AW && W.Value == 0)
        BuildMI(*W.P, Last->getIterator(), DL, TII.get(MC6809::CLRWa));
      else
        BuildMI(*W.P, Last->getIterator(), DL, TII.get(LoadOpc)).addImm(int16_t(W.Value));
      for (MachineInstr *L : W.Loads)
        L->eraseFromParent();
    }
    TfrIt->eraseFromParent();
    J.removeLiveIn(MC6809::AD);
    J.removeLiveIn(MC6809::AA);
    J.removeLiveIn(MC6809::AB);
    J.addLiveIn(R);
    ++NumConstantResultsInPlace;
    Changed = true;
  }
  return Changed;
}

// The followed registers MI writes, as a mask. An index register is written
// by anything that defines it. An accumulator byte needs more care, because
// an instruction often carries a definition of a wider register than it
// writes, so that the wider one is seen to be live after it: an operation
// on one byte (`ldb`, `adda`) names the pair, or Q. The other byte is as it
// was. Such an instruction is known by what its description defines --
// bytes and no pair -- and of the bytes it leaves alone it writes only
// what one of its own operands names.
static uint64_t knownRegsWritten(const MachineInstr &MI, const TargetRegisterInfo &TRI) {
  const KnownRegTable &Table = knownRegTable(TRI);
  bool Bytes = false, Pair = false, Q = false;
  for (MCPhysReg D : MI.getDesc().implicit_defs()) {
    switch (D) {
    case MC6809::AE:
    case MC6809::AF:
    case MC6809::AA:
    case MC6809::AB:
      Bytes = true;
      break;
    case MC6809::AW:
    case MC6809::AD:
      Pair = true;
      break;
    case MC6809::AQ:
      Q = true;
      break;
    default:
      break;
    }
  }
  bool ByteOp = Bytes && !Pair && !Q;
  uint64_t Mask = 0;
  for (unsigned I = 0; I < NumRealKnown; ++I) {
    MCPhysReg R = Table.Regs[I];
    bool Exact = I < KX && ByteOp;
    if (!Exact) {
      if (MI.modifiesRegister(R, &TRI))
        Mask |= uint64_t(1) << I;
      continue;
    }
    for (const MachineOperand &MO : MI.operands()) {
      if (MO.isRegMask() && MO.clobbersPhysReg(R))
        Mask |= uint64_t(1) << I;
      if (!MO.isReg() || !MO.isDef() || !MO.getReg().isPhysical())
        continue;
      if (MO.getReg() == R || (!MO.isImplicit() && TRI.regsOverlap(MO.getReg(), R)))
        Mask |= uint64_t(1) << I;
    }
  }
  // A direct-page byte is written by whatever defines it or the register it
  // is half of -- and, in case one does not say so, by anything that names
  // it and may store.
  for (const MachineOperand &MO : MI.operands()) {
    if (MO.isRegMask()) {
      for (unsigned I = NumRealKnown; I < Table.Regs.size(); ++I)
        if (MO.clobbersPhysReg(Table.Regs[I]))
          Mask |= uint64_t(1) << I;
      continue;
    }
    if (!MO.isReg() || !MO.getReg().isPhysical() || !(MO.isDef() || MI.mayStore()))
      continue;
    if (auto It = Table.ImaginaryBytes.find(MO.getReg()); It != Table.ImaginaryBytes.end())
      for (unsigned I : It->second)
        Mask |= uint64_t(1) << I;
  }
  // The few instructions that change a register none of their operands is
  // sure to name: a pull of W, `abx`, an access that steps its index
  // register, and whatever hands control to something else.
  switch (MI.getOpcode()) {
  case MC6809::PULSWx:
  case MC6809::PULUWx:
    Mask |= uint64_t(1) << KE | uint64_t(1) << KF;
    break;
  case MC6809::ABXx:
    Mask |= uint64_t(1) << KX;
    break;
  case MC6809::SWIx:
  case MC6809::SWI2x:
  case MC6809::SWI3x:
  case MC6809::OS9x:
  case MC6809::CWAIi8:
  case MC6809::SYNCx:
  case MC6809::RTIr:
    return ~uint64_t(0);
  default:
    break;
  }
  if (MC6809::stepsIndexRegister(MI.getDesc().TSFlags))
    for (const MachineOperand &MO : MI.explicit_operands())
      for (unsigned I = KX; I <= KU; ++I)
        if (MO.isReg() && MO.getReg() == Table.Regs[I])
          Mask |= uint64_t(1) << I;
  return Mask;
}

namespace {
enum class DirectPageEffect { None, Clear, Store, Load };
} // namespace

// MI as something that leaves known numbers behind by way of a direct-page
// register: a clear of one of its bytes, a store to it of a register whose
// value is known, or a load from it when its bytes are known. P gets the
// followed registers written and their values -- the direct-page bytes for
// a clear or a store, the loaded register's parts for a load.
static DirectPageEffect directPageEffect(const MachineInstr &MI, const KnownConstants &K, const TargetRegisterInfo &TRI, SmallVectorImpl<KnownPiece> &P) {
  const KnownRegTable &Table = knownRegTable(TRI);
  if (MI.getNumExplicitOperands() != 1 || !MI.getOperand(0).isReg())
    return DirectPageEffect::None;
  auto Bytes = Table.ImaginaryBytes.find(MI.getOperand(0).getReg());
  if (Bytes == Table.ImaginaryBytes.end())
    return DirectPageEffect::None;
  if (MI.getOpcode() == MC6809::CLRd) {
    if (Bytes->second.size() != 1)
      return DirectPageEffect::None;
    P.push_back({Bytes->second.front(), 0});
    return DirectPageEffect::Clear;
  }
  auto LS = MC6809InstrInfo::getDirLoadStore(MI.getOpcode());
  if (!LS || knownRegBits(LS->Value) != 8 * Bytes->second.size())
    return DirectPageEffect::None;
  if (LS->IsStore) {
    auto V = knownValueOf(LS->Value, K);
    if (!V)
      return DirectPageEffect::None;
    for (unsigned N = 0; N < Bytes->second.size(); ++N)
      P.push_back({Bytes->second[N], (*V >> (8 * (Bytes->second.size() - 1 - N))) & 0xff});
    return DirectPageEffect::Store;
  }
  uint32_t V = 0;
  for (unsigned I : Bytes->second) {
    if (!K.Val[I])
      return DirectPageEffect::None;
    V = (V << 8) | *K.Val[I];
  }
  knownPiecesOf(LS->Value, V, P);
  return DirectPageEffect::Load;
}

// What is known after MI, from what was known before it.
static void stepKnownConstants(const MachineInstr &MI, KnownConstants &K, const TargetRegisterInfo &TRI) {
  if (MI.isDebugInstr())
    return;
  if (MI.isCall() || MI.isInlineAsm()) {
    K = KnownConstants();
    return;
  }
  // A transfer between registers of one width carries the constant along.
  Register MovedTo;
  std::optional<uint32_t> Moved;
  if (MI.getOpcode() == MC6809::TFRp && MI.getOperand(0).isReg() && MI.getOperand(1).isReg()) {
    Register Dst = MI.getOperand(0).getReg(), Src = MI.getOperand(1).getReg();
    if (knownRegBits(Dst) && knownRegBits(Dst) == knownRegBits(Src)) {
      MovedTo = Dst;
      Moved = knownValueOf(Src, K);
    }
  }
  // What a store or a load leaves is worked out from what is known before
  // it, and put in after what it writes has been forgotten.
  SmallVector<KnownPiece, 4> P;
  if (auto L = constantLoadOf(MI))
    knownPiecesOf(L->Reg, L->Value, P);
  else if (Moved)
    knownPiecesOf(MovedTo, *Moved, P);
  else
    directPageEffect(MI, K, TRI, P);
  uint64_t Written = knownRegsWritten(MI, TRI);
  for (unsigned I = 0; I < MaxKnown; ++I)
    if (Written & (uint64_t(1) << I))
      K.Val[I].reset();
  for (const KnownPiece &Piece : P)
    K.Val[Piece.first] = Piece.second;
}

// What a branch on equality says about a register, on the edge taken when Z
// is set: after `cmpx #5 ; beq`, X is 5 where the branch goes; after
// `ldd 4,s ; bne`, D is zero where it does not. ZeroSucc is that successor
// of MBB and Fact the register and its value there, if the block ends in
// one conditional branch on Z whose flags come from a compare of a register
// with a number, a test of one, or a load or store of one, and the register
// is not written between that and the branch.
static bool branchEqualityFact(const MachineBasicBlock &MBB, const TargetRegisterInfo &TRI, const MachineBasicBlock *&ZeroSucc, ConstantLoad &Fact) {
  auto Term = MBB.getFirstTerminator();
  if (Term == MBB.end() || !Term->isConditionalBranch() || Term->getNumOperands() < 2 || !Term->getOperand(0).isImm() || !Term->getOperand(1).isMBB() || MBB.succ_size() != 2)
    return false;
  const MachineInstr &Bcc = *Term;
  // Nothing else but a jump to the other successor may follow it.
  auto After = std::next(Term);
  while (After != MBB.end() && After->isDebugInstr())
    ++After;
  if (After != MBB.end() && (!After->isUnconditionalBranch() || std::next(After) != MBB.end()))
    return false;
  const MachineBasicBlock *Taken = Bcc.getOperand(1).getMBB();
  const MachineBasicBlock *Other = *MBB.succ_begin() == Taken ? *std::next(MBB.succ_begin()) : *MBB.succ_begin();
  if (Other == Taken || !MBB.isSuccessor(Taken))
    return false;
  switch (Bcc.getOperand(0).getImm()) {
  case MC6809CC::EQ:
    ZeroSucc = Taken;
    break;
  case MC6809CC::NE:
    ZeroSucc = Other;
    break;
  default:
    return false;
  }
  // The instruction whose Z the branch reads.
  const MachineInstr *Producer = nullptr;
  for (auto It = MachineBasicBlock::const_reverse_iterator(Term); It != MBB.rend(); ++It)
    if (It->modifiesRegister(MC6809::Z, &TRI)) {
      Producer = &*It;
      break;
    }
  if (!Producer)
    return false;
  Fact.Value = 0;
  bool WithNumber = false;
  switch (Producer->getOpcode()) {
  case MC6809::CMPAi8:
  case MC6809::TSTAa:
    Fact.Reg = MC6809::AA;
    break;
  case MC6809::CMPBi8:
  case MC6809::TSTBa:
    Fact.Reg = MC6809::AB;
    break;
  case MC6809::CMPEi8:
  case MC6809::TSTEa:
    Fact.Reg = MC6809::AE;
    break;
  case MC6809::CMPFi8:
  case MC6809::TSTFa:
    Fact.Reg = MC6809::AF;
    break;
  case MC6809::CMPDi16:
  case MC6809::TSTDa:
    Fact.Reg = MC6809::AD;
    break;
  case MC6809::CMPWi16:
  case MC6809::TSTWa:
    Fact.Reg = MC6809::AW;
    break;
  case MC6809::CMPXi16:
    Fact.Reg = MC6809::IX;
    break;
  case MC6809::CMPYi16:
    Fact.Reg = MC6809::IY;
    break;
  case MC6809::CMPUi16:
    Fact.Reg = MC6809::SU;
    break;
  default: {
    auto LS = MC6809InstrInfo::getIdxLoadStore(Producer->getOpcode());
    if (!LS)
      LS = MC6809InstrInfo::getDirLoadStore(Producer->getOpcode());
    if (!LS)
      return false;
    Fact.Reg = LS->Value;
    break;
  }
  }
  // A compare is with the number it names; a test, a load and a store set
  // Z for zero.
  if (Producer->getNumExplicitOperands() == 1 && Producer->getOperand(0).isImm() && Producer->isCompare())
    WithNumber = true;
  else if (Producer->isCompare() && Producer->getNumExplicitOperands() != 0)
    return false;
  if (WithNumber)
    Fact.Value = uint32_t(Producer->getOperand(0).getImm());
  for (auto It = std::next(Producer->getIterator()); It != Term; ++It)
    if (It->modifiesRegister(Fact.Reg, &TRI))
      return false;
  return true;
}

// The load MI of followed register I is going, so the value reaches MI's
// place from wherever it was last written, on every path. Up to those
// writes, clear the kills and dead flags that end the register's life
// early, and make it live into each block it now crosses.
static void extendKnownRegLiveness(MachineInstr &MI, unsigned I, const TargetRegisterInfo &TRI) {
  MCPhysReg R = knownRegTable(TRI).Regs[I];
  SmallPtrSet<MachineBasicBlock *, 8> Seen;
  SmallVector<std::pair<MachineBasicBlock *, MachineBasicBlock::reverse_iterator>, 8> Work;
  Work.push_back({MI.getParent(), std::next(MI.getReverseIterator())});
  while (!Work.empty()) {
    auto [MBB, It] = Work.pop_back_val();
    bool Written = false;
    for (; It != MBB->rend() && !Written; ++It) {
      for (MachineOperand &MO : It->operands()) {
        if (!MO.isReg() || !MO.getReg().isPhysical() || !TRI.regsOverlap(MO.getReg(), R))
          continue;
        if (MO.isUse())
          MO.setIsKill(false);
        else
          MO.setIsDead(false);
      }
      Written = knownRegsWritten(*It, TRI) & (uint64_t(1) << I);
    }
    if (Written)
      continue;
    bool LiveIn = false;
    for (MCSuperRegIterator SR(R, &TRI, /*IncludeSelf=*/true); SR.isValid(); ++SR)
      LiveIn |= MBB->isLiveIn(*SR);
    if (!LiveIn)
      MBB->addLiveIn(R);
    for (MachineBasicBlock *P : MBB->predecessors())
      if (Seen.insert(P).second)
        Work.push_back({P, P->rbegin()});
  }
}

// The followed registers that make up Holder, which a load MI fills. None
// if Holder is not made up of them, or if MI is marked as defining a
// register that is not part of Holder: with MI gone that one would reach its
// later uses from before MI, and nothing here follows it there.
static SmallVector<unsigned, 2> holderParts(const MachineInstr &MI, Register Holder, const TargetRegisterInfo &TRI) {
  const KnownRegTable &Table = knownRegTable(TRI);
  SmallVector<unsigned, 2> Parts;
  unsigned Bytes = 0;
  for (unsigned I = 0; I < NumRealKnown; ++I)
    if (TRI.isSubRegisterEq(Holder, Table.Regs[I])) {
      Parts.push_back(I);
      Bytes += MC6809InstrInfo::getValueRegBytes(Table.Regs[I]);
    }
  if (Bytes != unsigned(MC6809InstrInfo::getValueRegBytes(Holder)))
    return {};
  auto IsFlag = [](Register R) { return R == MC6809::NZ || R == MC6809::N || R == MC6809::Z || R == MC6809::V || R == MC6809::C; };
  for (const MachineOperand &MO : MI.all_defs())
    if (MO.getReg().isPhysical() && !IsFlag(MO.getReg()) && !TRI.isSubRegisterEq(Holder, MO.getReg()))
      return {};
  return Parts;
}

// The load MI of Holder is going because Holder has held the value since an
// earlier block. Make Holder live from wherever it was last written to MI,
// on every path. False, with nothing done, if that cannot be followed.
static bool extendHolderLiveness(MachineInstr &MI, Register Holder, const TargetRegisterInfo &TRI) {
  SmallVector<unsigned, 2> Parts = holderParts(MI, Holder, TRI);
  for (unsigned I : Parts)
    extendKnownRegLiveness(MI, I, TRI);
  return !Parts.empty();
}

// Which registers hold which direct-page registers where each block starts,
// whichever way it is reached, and the loads that makes redundant:
//     ldd <__rs3 ; cmpd #1024 ; beq L        ldd <__rs3 ; cmpd #1024 ; beq L
//     ldd <__rs3 ; cmpd <__rs0 ; bhs M   ->  cmpd <__rs0 ; bhs M
// A value kept in a direct-page register is loaded where each of its uses
// needs it in a machine register, a block at a time. What a block starts
// with is what all of its predecessors end with.
//
// A block that starts with such a load, where only some of its predecessors
// end holding the value, is the head of a loop whose own end has just
// stored it:
//     L: ldd <__rs0 ; bne B ; ...             ldd <__rs0
//     B: ... ; addd #-1 ; std <__rs0     ->   L: bne B ; ...
//        (falls into L)                       B: ... ; addd #-1 ; std <__rs0
// The load moves to the end of each predecessor that lacks the value, if
// the block is all that follows it: every path then makes the load once at
// most, where it made it once exactly, and the ones through the holders do
// not make it. The flags the load set may be read, as they are here. They
// then come from whatever set them last in each predecessor, which has to
// be a load or a store of this register and this value, and they are live
// into the block.
bool MC6809LateOptimization::elideLoadsHeldOnEntry(MachineFunction &MF) const {
  const auto &TRI = *MF.getSubtarget().getRegisterInfo();
  if (!MF.getRegInfo().tracksLiveness())
    return false;

  // What is held at the end of each block reached so far. A block not yet
  // reached constrains nothing, so what a loop starts with is tried against
  // its back edge and gives way only if the loop changes it.
  using HeldSlots = SmallVector<HeldSlot, 4>;
  DenseMap<const MachineBasicBlock *, HeldSlots> Out;
  ReversePostOrderTraversal<MachineFunction *> RPOT(&MF);
  auto InOf = [&](const MachineBasicBlock &MBB) {
    HeldSlots In;
    // Nothing is known where control arrives from outside.
    if (&MBB == &MF.front() || MBB.isEHPad() || MBB.hasAddressTaken())
      return In;
    bool Any = false;
    for (const MachineBasicBlock *P : MBB.predecessors()) {
      auto It = Out.find(P);
      if (It == Out.end())
        continue;
      if (Any)
        erase_if(In, [&](const HeldSlot &H) { return !is_contained(It->second, H); });
      else
        In = It->second;
      Any = true;
    }
    return In;
  };
  auto EndOf = [&](MachineBasicBlock &MBB) {
    MC6809ValueTracker T(MF, TRI);
    for (const HeldSlot &H : InOf(MBB))
      T.setHeld(H.Slot, H.Reg);
    for (MachineInstr &MI : MBB)
      stepHeldSlots(T, MI);
    HeldSlots End;
    for (auto &E : T.entries())
      if (E.second.Reg.isValid() && E.second.IsImaginary && E.first.Offset == 0)
        End.push_back({MCPhysReg(E.first.Base.id()), MCPhysReg(E.second.Reg.id())});
    sort(End, [](const HeldSlot &A, const HeldSlot &B) { return A.Slot < B.Slot; });
    return End;
  };
  bool AnyHeld = false;
  for (bool Again = true; Again;) {
    Again = false;
    for (MachineBasicBlock *MBB : RPOT) {
      HeldSlots End = EndOf(*MBB);
      AnyHeld |= !End.empty();
      auto [It, New] = Out.try_emplace(MBB, End);
      if (New || It->second != End) {
        It->second = End;
        Again = true;
      }
    }
    if (!AnyHeld)
      return false;
  }

  auto WritesFlags = [&](const MachineInstr &I) { return I.modifiesRegister(MC6809::N, &TRI) || I.modifiesRegister(MC6809::Z, &TRI) || I.modifiesRegister(MC6809::V, &TRI) || I.modifiesRegister(MC6809::NZ, &TRI); };
  bool OptForSize = MF.getFunction().hasOptSize();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  bool Is6309 = MF.getSubtarget<MC6809Subtarget>().has6309();
  auto Transferable = [&](Register R) { return R == MC6809::AD || R == MC6809::IX || R == MC6809::IY || R == MC6809::SU || (Is6309 && R == MC6809::AW); };

  // No part of Slot is live where MBB starts, were Load not in it.
  auto SlotDeadWithout = [&](MachineBasicBlock &MBB, const MachineInstr &Load, Register Slot) {
    LivePhysRegs Live(TRI);
    Live.addLiveOuts(MBB);
    for (const MachineInstr &I : reverse(MBB))
      if (!I.isDebugInstr() && &I != &Load)
        Live.stepBackward(I);
    for (MCRegAliasIterator AI(Slot, &TRI, /*IncludeSelf=*/true); AI.isValid(); ++AI)
      if (Live.contains(*AI))
        return false;
    return true;
  };
  // The register whose store is the last thing in P to touch Slot, if that
  // register still has the value where P ends, the store's flags are read
  // by nothing, and a transfer from it to To could stand ahead of what ends
  // P; none otherwise.
  auto FeedingRegister = [&](MachineBasicBlock &P, Register Slot, Register To) {
    for (auto T = P.getFirstTerminator(); T != P.end(); ++T)
      if (T->readsRegister(To, &TRI) || T->modifiesRegister(To, &TRI))
        return Register();
    for (MachineInstr &I : reverse(P)) {
      if (I.isDebugInstr())
        continue;
      Register L, Stored, At;
      directPageAccess(I, L, Stored, At);
      if (Stored && At == Slot) {
        bool FlagsDead = flagDeadAfter(P, I, MC6809::N, TRI) && flagDeadAfter(P, I, MC6809::Z, TRI) && flagDeadAfter(P, I, MC6809::V, TRI);
        return FlagsDead && Stored != To && Transferable(Stored) && is_contained(Out.lookup(&P), HeldSlot{MCPhysReg(Slot.id()), MCPhysReg(Stored.id())}) ? Stored : Register();
      }
      if (I.isCall() || I.isInlineAsm() || I.readsRegister(Slot, &TRI) || I.modifiesRegister(Slot, &TRI))
        break;
    }
    return Register();
  };

  // A load in MBB, moved to the predecessors that lack its value: the load
  // MBB starts with, or one that might as well come first. Nothing ahead of
  // such a load reads or writes its register, writes the direct-page
  // register, or reads flags the load would now set ahead of it, and the
  // load's own flags are not read (`lda <__rs0lo ; ldx <__rs0 ; leax 1,x`,
  // where the end of the loop has just stored X).
  auto MoveLoad = [&](MachineBasicBlock &MBB, MachineInstr &MI, bool First) {
    Register LoadReg, StoreReg, Slot;
    directPageAccess(MI, LoadReg, StoreReg, Slot);
    if (!LoadReg || holderParts(MI, LoadReg, TRI).empty())
      return false;
    bool FlagsRead = !flagDeadAfter(MBB, MI, MC6809::N, TRI) || !flagDeadAfter(MBB, MI, MC6809::Z, TRI) || !flagDeadAfter(MBB, MI, MC6809::V, TRI);
    if (!First) {
      if (FlagsRead)
        return false;
      for (const MachineInstr &Ahead : MBB) {
        if (&Ahead == &MI)
          break;
        if (Ahead.isDebugInstr())
          continue;
        if (Ahead.isCall() || Ahead.isInlineAsm() || Ahead.readsRegister(LoadReg, &TRI) || Ahead.modifiesRegister(LoadReg, &TRI) || Ahead.modifiesRegister(Slot, &TRI) || Ahead.readsRegister(MC6809::N, &TRI) || Ahead.readsRegister(MC6809::Z, &TRI) || Ahead.readsRegister(MC6809::V, &TRI))
          return false;
      }
    }
    HeldSlot Want{MCPhysReg(Slot.id()), MCPhysReg(LoadReg.id())};
    SmallVector<MachineBasicBlock *, 4> Holders, Lacking;
    for (MachineBasicBlock *P : MBB.predecessors()) {
      auto It = Out.find(P);
      if (It == Out.end())
        return false;
      (is_contained(It->second, Want) ? Holders : Lacking).push_back(P);
    }
    // A predecessor that lacks the value in this register may have it in
    // another, from a store into the direct-page register that nothing
    // after it reads. If the direct-page register is wanted for nothing
    // once the load is gone, a transfer between the two registers takes
    // the store's place there, and that way in costs nothing:
    //     P: ... std <__rs0                P: ... tfr d,x
    //     B: ldx <__rs0 ; puls y,pc   ->   B: puls y,pc
    // A transfer sets no flags, so the load's must be unread.
    struct Feed {
      MachineBasicBlock *P;
      Register From;
    };
    SmallVector<Feed, 4> Feeds;
    if (!FlagsRead && Transferable(LoadReg) && SlotDeadWithout(MBB, MI, Slot))
      erase_if(Lacking, [&](MachineBasicBlock *P) {
        Register From = P != &MBB && P->succ_size() == 1 ? FeedingRegister(*P, Slot, LoadReg) : Register();
        if (From)
          Feeds.push_back({P, From});
        return From.isValid();
      });
    // With every predecessor a holder and the flags unread, the load goes
    // with the others, below.
    if ((Holders.empty() && Feeds.empty()) || (Lacking.empty() && Feeds.empty() && !FlagsRead))
      return false;
    // One load in, one out, where space matters; otherwise no more put in
    // than there are ways round them.
    if (Lacking.size() > 1 && (OptForSize || Lacking.size() > Holders.size() + Feeds.size()))
      return false;
    for (MachineBasicBlock *P : Lacking) {
      if (P == &MBB || P->succ_size() != 1)
        return false;
      // What ends it neither reads what the load writes nor writes what it
      // reads.
      for (auto T = P->getFirstTerminator(); T != P->end(); ++T)
        if (T->readsRegister(LoadReg, &TRI) || T->modifiesRegister(LoadReg, &TRI) || T->modifiesRegister(Slot, &TRI) || T->readsRegister(MC6809::N, &TRI) || T->readsRegister(MC6809::Z, &TRI) || T->readsRegister(MC6809::V, &TRI) || T->isCall())
          return false;
    }
    // The flags, from each holder: what set them last is an access of this
    // value in this register, which left them as the load would.
    SmallVector<MachineInstr *, 4> FlagSetters;
    if (FlagsRead)
      for (MachineBasicBlock *P : Holders) {
        MachineInstr *Setter = nullptr;
        for (MachineInstr &I : reverse(*P))
          if (!I.isDebugInstr() && WritesFlags(I)) {
            Setter = &I;
            break;
          }
        if (!Setter || Setter == &MI)
          return false;
        Register L, S, At;
        directPageAccess(*Setter, L, S, At);
        if (At != Slot || (L != LoadReg && S != LoadReg))
          return false;
        FlagSetters.push_back(Setter);
      }

    for (MachineBasicBlock *P : Lacking) {
      MachineInstr *Copy = MF.CloneMachineInstr(&MI);
      P->insert(P->getFirstTerminator(), Copy);
      for (MachineOperand &MO : Copy->operands())
        if (MO.isReg()) {
          if (MO.isUse())
            MO.setIsKill(false);
          else
            MO.setIsDead(false);
        }
      Out[P] = EndOf(*P);
    }
    for (MachineInstr *Setter : FlagSetters)
      for (Register F : {MC6809::N, MC6809::Z, MC6809::V, MC6809::NZ})
        Setter->clearRegisterDeads(F);
    if (FlagsRead)
      for (MCPhysReg F : {MC6809::N, MC6809::Z, MC6809::V})
        if (!MBB.isLiveIn(F) && !(F != MC6809::V && MBB.isLiveIn(MC6809::NZ)))
          MBB.addLiveIn(F);
    for (const Feed &F : Feeds) {
      MachineInstr *Transfer = BuildMI(*F.P, F.P->getFirstTerminator(), MI.getDebugLoc(), TII.get(MC6809::TFRp)).addDef(LoadReg).addUse(F.From);
      MC6809ValueTracker::clearKillsToPriorDef(*Transfer, F.From, TRI);
    }
    extendHolderLiveness(MI, LoadReg, TRI);
    MI.eraseFromParent();
    if (!Feeds.empty()) {
      // The direct-page register is dead into the block now, which is what
      // makes the stores that fed it dead, and those of a predecessor that
      // had the value in the load's own register as well.
      for (MCRegAliasIterator AI(Slot, &TRI, /*IncludeSelf=*/true); AI.isValid(); ++AI)
        MBB.removeLiveIn(*AI);
      for (MachineBasicBlock *P : MBB.predecessors()) {
        elideDeadDPStore(*P);
        Out[P] = EndOf(*P);
      }
      Out[&MBB] = EndOf(MBB);
    }
    NumDPLoadsMovedToPredecessors += Lacking.size();
    NumDPLoadsFedByPredecessors += Feeds.size();
    if (Lacking.empty() && Feeds.empty())
      ++NumDPReloadsHeldOnEntry;
    return true;
  };
  auto MoveFirstLoad = [&](MachineBasicBlock &MBB) {
    if (&MBB == &MF.front() || MBB.isEHPad() || MBB.hasAddressTaken())
      return false;
    bool First = true;
    for (MachineInstr &MI : MBB) {
      if (MI.isDebugInstr())
        continue;
      if (MI.isTerminator())
        break;
      if (MoveLoad(MBB, MI, First))
        return true;
      First = false;
    }
    return false;
  };

  // A load removed leaves what its block ends with as it was, and one moved
  // to a predecessor changes what only that predecessor ends with, so what
  // was worked out above holds throughout.
  bool Changed = false;
  for (MachineBasicBlock *MBB : RPOT) {
    Changed |= MoveFirstLoad(*MBB);
    HeldSlots In = InOf(*MBB);
    if (!In.empty())
      Changed |= elideRedundantLoad(*MBB, In);
  }
  return Changed;
}

// The load or store of index register To that addresses what Opc, a load
// or store of D in the direct page or at an offset from a register, does;
// 0 if Opc is not one, or To has no such form.
static unsigned sameAccessOf(unsigned Opc, Register To, bool IsStore) {
  if (auto Dir = MC6809InstrInfo::getDirLoadStore(Opc))
    return Dir->Value == MC6809::AD && Dir->IsStore == IsStore ? MC6809InstrInfo::getDirLoadStoreOpcode(To, IsStore) : 0;
  auto Idx = MC6809InstrInfo::getIdxLoadStore(Opc);
  if (!Idx || Idx->Value != MC6809::AD || Idx->IsStore != IsStore)
    return 0;
  unsigned Wide = MC6809InstrInfo::getIdxLoadStoreOpcode(To, IsStore, 0x4000);
  return Wide ? MC6809InstrInfo::getIdxSibling(Wide, *MC6809InstrInfo::getIdxForm(Opc)) : 0;
}

// The load of index register To that fetches what Opc, a load of D, does:
// a number, or what sameAccessOf knows.
static unsigned sameLoadOf(unsigned Opc, Register To) {
  if (Opc != MC6809::LDDi16)
    return sameAccessOf(Opc, To, /*IsStore=*/false);
  switch (To.id()) {
  case MC6809::IX:
    return MC6809::LDXi16;
  case MC6809::IY:
    return MC6809::LDYi16;
  case MC6809::SU:
    return MC6809::LDUi16;
  default:
    return 0;
  }
}

// Neither byte of D is read after From before it is written again, or
// before the function returns. Reads are taken from the operands, which
// name every register read; writes from knownRegsWritten, which does not
// take a pair's definition on a byte operation for a write of the other
// byte. The end of a block that goes on is taken as a read, unless the
// caller trusts the successors' live-in lists to say.
static bool accumulatorDeadAfter(const MachineBasicBlock &MBB, MachineBasicBlock::const_iterator From, const TargetRegisterInfo &TRI, bool TrustLiveOuts) {
  bool NeedA = true, NeedB = true;
  for (auto It = std::next(From); It != MBB.end(); ++It) {
    if (It->isDebugInstr())
      continue;
    if ((NeedA && It->readsRegister(MC6809::AA, &TRI)) || (NeedB && It->readsRegister(MC6809::AB, &TRI)))
      return false;
    // `abx` reads B without an operand to say so, and what an inline
    // sequence or a trap reads is not known.
    if (It->getOpcode() == MC6809::ABXx || It->isInlineAsm() || It->getOpcode() == MC6809::SWIx || It->getOpcode() == MC6809::SWI2x || It->getOpcode() == MC6809::SWI3x || It->getOpcode() == MC6809::OS9x)
      return false;
    uint64_t Written = knownRegsWritten(*It, TRI);
    NeedA &= !(Written & (uint64_t(1) << KA));
    NeedB &= !(Written & (uint64_t(1) << KB));
    if ((!NeedA && !NeedB) || It->isReturn())
      return true;
  }
  if (MBB.succ_empty())
    return true;
  if (!TrustLiveOuts)
    return false;
  LivePhysRegs LiveOut(TRI);
  LiveOut.addLiveOuts(MBB);
  return !(NeedA && LiveOut.contains(MC6809::AA)) && !(NeedB && LiveOut.contains(MC6809::AB));
}

// Load put a word from memory into D and First moved it to an index
// register. A pointer kept in memory, with one index register to go round,
// is fetched once and lent to that register for each instruction that uses
// it, and D is only where it waits between them. Where everything that reads
// D after First, up to where D is dead, is another such move, each of those
// is done without D:
//   - the register still has the word, stepped by a known amount or not at
//     all since it was last given it: stepped back, or nothing
//         ldd -2,y ; tfr d,x ; leax 2,x ; stx -2,y ; tfr d,x
//      -> ldd -2,y ; tfr d,x ; leax 2,x ; stx -2,y ; leax -2,x
//   - otherwise the word is loaded again, where it is still in memory as it
//     was: nothing since the load has written a register its address is
//     made from (for a direct-page register, the register itself) or stored
//     anywhere but into the direct page, where no word addressed through a
//     register is
//         ldd -5,y ; tfr d,x ; ldx 4,x ; stx <__rs2 ; tfr d,x
//      -> ldd -5,y ; tfr d,x ; ldx 4,x ; stx <__rs2 ; ldx -5,y
// That leaves D dead after First, for the caller to make that pair a load of
// the index register as well. A step sets Z and a load N, Z and V where a
// transfer sets nothing, so those must be dead after each move replaced.
// Nothing is changed unless every one of them can be.
static bool reloadLaterTransfers(MachineBasicBlock &MBB, MachineInstr &Load, MachineInstr &First, const TargetInstrInfo &TII, const TargetRegisterInfo &TRI) {
  SmallVector<Register, 2> AddressRegs;
  for (const MachineOperand &MO : Load.operands())
    if (MO.isReg() && MO.isUse() && MO.getReg())
      AddressRegs.push_back(MO.getReg());
  auto InAddress = [&](Register R) { return any_of(AddressRegs, [&](Register A) { return TRI.regsOverlap(A, R); }); };
  Register Index = First.getOperand(0).getReg();
  if (InAddress(Index))
    return false;
  // What is to be done at one later move: Opc, a load of its register, or
  // with no Opc a step back by Step (nothing for a Step of zero).
  struct Move {
    MachineInstr *Transfer;
    unsigned Opc;
    int Step;
  };
  SmallVector<Move, 2> Later;
  // Index is the word plus Step; the word is still where Load found it.
  bool Stepped = true, Intact = true, Dead = false;
  int Step = 0;
  for (auto It = std::next(First.getIterator()); It != MBB.end() && !Dead; ++It) {
    if (It->isDebugInstr())
      continue;
    if (It->getOpcode() == MC6809::TFRp && It->getOperand(1).getReg() == MC6809::AD) {
      Register To = It->getOperand(0).getReg();
      bool StepBack = To == Index && Stepped && isInt<5>(-Step);
      unsigned Opc = !StepBack && Intact && !InAddress(To) && (To == MC6809::IX || To == MC6809::IY || To == MC6809::SU) ? sameAccessOf(Load.getOpcode(), To, /*IsStore=*/false) : 0;
      if (!StepBack && !Opc)
        return false;
      if (!StepBack || Step)
        for (Register F : {MC6809::Z, MC6809::N, MC6809::V})
          if ((F == MC6809::Z || !StepBack) && !flagDeadAfter(MBB, *It, F, TRI))
            return false;
      Later.push_back({&*It, Opc, Step});
      if (To == Index) {
        Stepped = true;
        Step = 0;
      }
      Dead = accumulatorDeadAfter(MBB, MachineBasicBlock::const_iterator(It), TRI, /*TrustLiveOuts=*/true);
      continue;
    }
    if (It->readsRegister(MC6809::AA, &TRI) || It->readsRegister(MC6809::AB, &TRI) || (knownRegsWritten(*It, TRI) & (uint64_t(1) << KA | uint64_t(1) << KB)))
      return false;
    if (It->isCall() || It->isInlineAsm() || It->isTerminator() || It->getOpcode() == MC6809::ABXx || It->getOpcode() == MC6809::SWIx || It->getOpcode() == MC6809::SWI2x || It->getOpcode() == MC6809::SWI3x || It->getOpcode() == MC6809::OS9x)
      return false;
    int K;
    if (leaSelfStep(*It, K) == Index)
      Step += K;
    else if (It->modifiesRegister(Index, &TRI))
      Stepped = false;
    if (It->mayStore() && !MC6809InstrInfo::getDirLoadStore(It->getOpcode()))
      Intact = false;
    for (Register A : AddressRegs)
      if (It->modifiesRegister(A, &TRI))
        Intact = false;
  }
  if (!Dead)
    return false;
  for (const Move &M : Later) {
    if (M.Opc) {
      // The address is read again here: nothing from the load on may say
      // it is finished with before this.
      for (auto It = Load.getIterator(), E = M.Transfer->getIterator(); It != E; ++It)
        for (Register A : AddressRegs)
          It->clearRegisterKills(A, &TRI);
      buildSameAccess(MBB, *M.Transfer, Load, M.Opc, TII, TRI);
    } else if (M.Step) {
      unsigned Lea = Index == MC6809::IX ? MC6809::LEAXi_o5 : Index == MC6809::IY ? MC6809::LEAYi_o5 : MC6809::LEAUi_o5;
      BuildMI(MBB, *M.Transfer, M.Transfer->getDebugLoc(), TII.get(Lea)).addImm(-M.Step).addReg(Index);
    }
    // The register is read again here, or is simply still in use,
    // whatever read it last.
    if (!M.Opc)
      for (auto It = std::next(First.getIterator()), E = M.Transfer->getIterator(); It != E; ++It)
        It->clearRegisterKills(Index, &TRI);
    M.Transfer->eraseFromParent();
    ++NumLaterTransfersReloaded;
  }
  return true;
}

// A call, or a jump in tail position, through an entry of a table chosen at
// run time reads the entry itself:
//     ldx d,x ; jsr ,x    ->   jsr [d,x]
//     ldx d,x ; jmp ,x    ->   jmp [d,x]
// (the 6809 has an indirect form of every accumulator offset). The entry
// was read into X only to be the target, so X must be read by nothing else
// before the call, and the base and the accumulator must reach the call as
// the read found them: nothing between writes them (an epilogue that
// restores the base stops it). The entry is now read later than it was, so
// nothing between may store to memory either, but into the direct page,
// which is the compiler's own and which no pointer leads to. The read set
// N, Z and V, which the call does not; they must be dead.
bool MC6809LateOptimization::jumpThroughTableEntry(MachineBasicBlock &MBB) const {
  struct Form {
    unsigned Load, Call, Jump;
    Register Acc;
  };
  static const Form Forms[] = {
      {MC6809::LDXi_oD, MC6809::JSRi_oDI, MC6809::JMPi_oDI, MC6809::AD}, {MC6809::LDXi_oA, MC6809::JSRi_oAI, MC6809::JMPi_oAI, MC6809::AA},
      {MC6809::LDXi_oB, MC6809::JSRi_oBI, MC6809::JMPi_oBI, MC6809::AB}, {MC6809::LDXi_oW, MC6809::JSRi_oWI, MC6809::JMPi_oWI, MC6809::AW},
      {MC6809::LDXi_oE, MC6809::JSRi_oEI, MC6809::JMPi_oEI, MC6809::AE}, {MC6809::LDXi_oF, MC6809::JSRi_oFI, MC6809::JMPi_oFI, MC6809::AF},
  };
  const TargetRegisterInfo &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  bool Changed = false;
  for (auto Next = MBB.begin(); Next != MBB.end();) {
    MachineInstr &Load = *Next++;
    const Form *F = find_if(Forms, [&](const Form &C) { return C.Load == Load.getOpcode(); });
    if (F == std::end(Forms) || !Load.getOperand(0).isReg())
      continue;
    Register Base = Load.getOperand(0).getReg();
    MachineInstr *Target = nullptr;
    for (auto It = std::next(Load.getIterator()); It != MBB.end(); ++It) {
      if (It->isDebugInstr())
        continue;
      if ((It->getOpcode() == MC6809::JSRi_o0 && It->getOperand(0).isReg() && It->getOperand(0).getReg() == MC6809::IX) || It->getOpcode() == MC6809::TailJumpX) {
        Target = &*It;
        break;
      }
      if (It->readsRegister(MC6809::IX, &TRI) || It->modifiesRegister(MC6809::IX, &TRI) || It->modifiesRegister(Base, &TRI) || It->modifiesRegister(F->Acc, &TRI) || It->isCall() || It->isInlineAsm())
        break;
      if (It->mayStore() && !MC6809InstrInfo::getDirLoadStore(It->getOpcode()))
        break;
    }
    if (!Target || any_of(std::initializer_list<Register>{MC6809::N, MC6809::Z, MC6809::V}, [&](Register R) { return !flagDeadAfter(MBB, Load, R, TRI); }))
      continue;
    MachineInstrBuilder New;
    if (Target->getOpcode() == MC6809::TailJumpX) {
      New = BuildMI(MBB, *Target, Target->getDebugLoc(), TII.get(MC6809::TailJumpAtIndexed)).addImm(F->Jump).addReg(Base);
      for (const MachineOperand &MO : Target->operands())
        if (!(MO.isReg() && MO.isImplicit() && MO.isUse() && MO.getReg() == MC6809::IX))
          New.add(MO);
    } else {
      New = BuildMI(MBB, *Target, Target->getDebugLoc(), TII.get(F->Call)).addReg(Base);
      for (const MachineOperand &MO : drop_begin(Target->operands()))
        if (!(MO.isReg() && MO.isImplicit() && MO.isUse() && MO.getReg() == MC6809::IX))
          New.add(MO);
    }
    if (!New->hasRegisterImplicitUseOperand(F->Acc))
      New.addReg(F->Acc, RegState::Implicit);
    New->setFlags(Target->getFlags());
    New.cloneMemRefs(Load);
    // The read is now at the call: the base and the accumulator live to it.
    for (auto It = Load.getIterator(), E = Target->getIterator(); It != E; ++It) {
      It->clearRegisterKills(Base, &TRI);
      It->clearRegisterKills(F->Acc, &TRI);
    }
    Target->eraseFromParent();
    Load.eraseFromParent();
    Next = std::next(New->getIterator());
    ++NumTableJumps;
    Changed = true;
  }
  return Changed;
}

bool MC6809LateOptimization::elideKnownConstants(MachineFunction &MF) const {
  if (!EnableKnownConstants)
    return false;
  const auto &TRI = *MF.getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MF.getSubtarget().getInstrInfo();
  const KnownRegTable &Table = knownRegTable(TRI);

  // What is known at the end of each block reached so far. A block not yet
  // reached constrains nothing, so a loop's start value is tried against
  // its back edge and gives way only if the loop changes it.
  DenseMap<const MachineBasicBlock *, KnownConstants> Out;
  ReversePostOrderTraversal<MachineFunction *> RPOT(&MF);
  // What each block's closing branch says on one of its edges.
  DenseMap<const MachineBasicBlock *, std::pair<const MachineBasicBlock *, ConstantLoad>> EdgeFacts;
  auto NoteEdgeFact = [&](const MachineBasicBlock &MBB) {
    const MachineBasicBlock *ZeroSucc = nullptr;
    ConstantLoad Fact;
    EdgeFacts.erase(&MBB);
    if (branchEqualityFact(MBB, TRI, ZeroSucc, Fact))
      EdgeFacts[&MBB] = {ZeroSucc, Fact};
  };
  for (const MachineBasicBlock &MBB : MF)
    NoteEdgeFact(MBB);
  auto InOf = [&](const MachineBasicBlock &MBB) {
    KnownConstants In;
    // Nothing is known where control arrives from outside.
    if (&MBB == &MF.front() || MBB.isEHPad() || MBB.hasAddressTaken())
      return In;
    bool Any = false;
    for (const MachineBasicBlock *P : MBB.predecessors()) {
      auto It = Out.find(P);
      if (It == Out.end())
        continue;
      KnownConstants FromP = It->second;
      if (auto F = EdgeFacts.find(P); F != EdgeFacts.end() && F->second.first == &MBB) {
        SmallVector<KnownPiece, 4> Pieces;
        knownPiecesOf(F->second.second.Reg, F->second.second.Value, Pieces);
        for (const KnownPiece &Piece : Pieces)
          FromP.Val[Piece.first] = Piece.second;
      }
      if (Any)
        In.meet(FromP);
      else
        In = FromP;
      Any = true;
    }
    return In;
  };
  for (bool Again = true; Again;) {
    Again = false;
    for (MachineBasicBlock *MBB : RPOT) {
      KnownConstants K = InOf(*MBB);
      for (const MachineInstr &MI : *MBB)
        stepKnownConstants(MI, K, TRI);
      auto [It, New] = Out.try_emplace(MBB, K);
      if (New || It->second != K) {
        It->second = K;
        Again = true;
      }
    }
  }

  // Loads first, over the whole function, and then the clears and stores:
  // a store that leaves a register as it was is worth removing only if
  // something still reads the register after it, and a load that became a
  // load of a number no longer does.
  bool Changed = false;
  for (bool StoresTurn : {false, true}) {
    for (MachineBasicBlock *MBB : RPOT) {
      KnownConstants K = InOf(*MBB);
      // The flags MI sets are not read: N, Z and V, and C when MI or its
      // replacement changes it.
      auto FlagsDead = [&](MachineInstr &MI, bool AndC) {
        for (Register F : {MC6809::N, MC6809::Z, MC6809::V, MC6809::C})
          if ((F != MC6809::C || AndC) && !flagDeadAfter(*MBB, MI, F, TRI))
            return false;
        return true;
      };
      // Put Byte into A or B ahead of MI, which goes: by a clear where the
      // carry may be reset, a byte shorter than a load of zero, else by a
      // load. As other byte operations do, it says the pair is whole after.
      auto LoadByteInstead = [&](MachineInstr &MI, bool IntoB, uint16_t Byte, bool MayClear) {
        bool Clear = Byte == 0 && MayClear;
        unsigned Opc = Clear ? (IntoB ? MC6809::CLRBa : MC6809::CLRAa) : (IntoB ? MC6809::LDBi8 : MC6809::LDAi8);
        auto New = BuildMI(*MBB, MI, MI.getDebugLoc(), TII.get(Opc));
        if (!Clear)
          New.addImm(Byte);
        New.addReg(MC6809::AD, RegState::ImplicitDefine);
        stepKnownConstants(MI, K, TRI);
        MI.eraseFromParent();
        Changed = true;
      };
      for (MachineInstr &MI : make_early_inc_range(*MBB)) {
        // A clear or a store that leaves a direct-page register as it is, or
        // a load from one of what the register already holds.
        SmallVector<KnownPiece, 4> DP;
        DirectPageEffect Effect = directPageEffect(MI, K, TRI, DP);
        unsigned DPHeld = count_if(DP, [&](const KnownPiece &Piece) { return K.Val[Piece.first] == Piece.second; });
        bool IsLoad = Effect == DirectPageEffect::Load;
        if (Effect != DirectPageEffect::None && IsLoad != StoresTurn && DPHeld == DP.size() && FlagsDead(MI, MI.modifiesRegister(MC6809::C, &TRI)) &&
            // An unread store is left to the dead-store pass, which removes
            // it without calling the register live back to the last write.
            (IsLoad || any_of(DP, [&](const KnownPiece &Piece) { return !flagDeadAfter(*MBB, MI, Table.Regs[Piece.first], TRI); }))) {
          for (const KnownPiece &Piece : DP)
            extendKnownRegLiveness(MI, Piece.first, TRI);
          MI.eraseFromParent();
          ++NumConstantStoresElided;
          Changed = true;
          continue;
        }
        if (StoresTurn) {
          stepKnownConstants(MI, K, TRI);
          continue;
        }
        // A load from a direct-page register whose bytes are known is a load
        // of a number: of the byte, for A or B, which sets the flags as the
        // load from memory did; of the byte that is not already there, for
        // D, whose flags must then be unread. (A 16-bit load of a number is a
        // byte longer than one from the direct page, so the rest are left.)
        if (Effect == DirectPageEffect::Load) {
          Register Into = MC6809InstrInfo::getDirLoadStore(MI.getOpcode())->Value;
          bool CDead = flagDeadAfter(*MBB, MI, MC6809::C, TRI);
          if (Into == MC6809::AA || Into == MC6809::AB) {
            LoadByteInstead(MI, Into == MC6809::AB, DP[0].second, CDead);
            ++NumDirectPageLoadsOfConstants;
            continue;
          }
          if (Into == MC6809::AD && DPHeld == 1 && FlagsDead(MI, false)) {
            bool HaveA = K.Val[KA] == DP[0].second;
            extendKnownRegLiveness(MI, HaveA ? KA : KB, TRI);
            LoadByteInstead(MI, HaveA, HaveA ? DP[1].second : DP[0].second, CDead);
            ++NumDirectPageLoadsOfConstants;
            continue;
          }
        }
        auto L = constantLoadOf(MI);
        if (!L) {
          // `ldd #k ; tfr d,x` with D wanted for nothing else is `ldx #k`
          // (a result worked out in D whose constant case is loaded there
          // and moved). The flags are the same: both loads set N and Z from
          // the 16-bit number, clear V and leave C.
          MachineBasicBlock::iterator At(MI);
          if (MI.getOpcode() == MC6809::TFRp && MI.getOperand(1).getReg() == MC6809::AD && At != MBB->begin()) {
            unsigned Opc = 0;
            switch (MI.getOperand(0).getReg().id()) {
            case MC6809::IX:
              Opc = MC6809::LDXi16;
              break;
            case MC6809::IY:
              Opc = MC6809::LDYi16;
              break;
            case MC6809::SU:
              Opc = MC6809::LDUi16;
              break;
            default:
              break;
            }
            auto Prev = prev_nodbg(At, MBB->begin());
            auto PL = constantLoadOf(*Prev);
            if (Opc && PL && Prev->getOpcode() == MC6809::LDDi16 && accumulatorDeadAfter(*MBB, At, TRI, /*TrustLiveOuts=*/true)) {
              BuildMI(*MBB, MI, MI.getDebugLoc(), TII.get(Opc)).addImm(PL->Value & 0xffff);
              stepKnownConstants(MI, K, TRI);
              K.Val[KA].reset();
              K.Val[KB].reset();
              Prev->eraseFromParent();
              MI.eraseFromParent();
              ++NumConstantTransfersFolded;
              Changed = true;
              continue;
            }
            // `tfr w,d ; tfr d,x` with D wanted for nothing else is
            // `tfr w,x`: the low word of a long in Q on its way to an index
            // register. A transfer sets no flags.
            if (Opc && Prev->getOpcode() == MC6809::TFRp && Prev->getOperand(0).getReg() == MC6809::AD) {
              const MachineOperand &From = Prev->getOperand(1);
              const Register Src = From.getReg();
              if ((Src == MC6809::AW || MC6809::INDEX16RegClass.contains(Src)) && Src != MI.getOperand(0).getReg() && accumulatorDeadAfter(*MBB, At, TRI, /*TrustLiveOuts=*/true)) {
                MI.getOperand(1).setReg(Src);
                MI.getOperand(1).setIsKill(From.isKill());
                Prev->eraseFromParent();
                // D is as it was before the pair, which is not recorded.
                K.Val[KA].reset();
                K.Val[KB].reset();
                stepKnownConstants(MI, K, TRI);
                ++NumTransfersThroughDFolded;
                Changed = true;
                continue;
              }
            }
          }
          // A transfer to a register that already has the number the other
          // one has moves nothing, and a transfer sets no flags. (After the
          // folds above: where D was loaded only to be moved, they take the
          // load of D away with the transfer.)
          if (MI.getOpcode() == MC6809::TFRp && MI.getOperand(0).isReg() && MI.getOperand(1).isReg()) {
            Register Dst = MI.getOperand(0).getReg(), Src = MI.getOperand(1).getReg();
            std::optional<uint32_t> Has = knownValueOf(Dst, K);
            if (Has && knownRegBits(Dst) == knownRegBits(Src) && Has == knownValueOf(Src, K)) {
              SmallVector<KnownPiece, 4> Kept;
              knownPiecesOf(Dst, *Has, Kept);
              for (const KnownPiece &Piece : Kept)
                extendKnownRegLiveness(MI, Piece.first, TRI);
              MI.eraseFromParent();
              ++NumConstantTransfersElided;
              Changed = true;
              continue;
            }
          }
          // `ldd 2,y ; tfr d,x` with D wanted for nothing else is `ldx 2,y`,
          // and `tfr x,d ; std 2,y` is `stx 2,y`: a word on its way between
          // memory and an index register that was given D to live in. The
          // flags are the same, set from the word by the load or the store.
          if (At != MBB->begin()) {
            auto Prev = prev_nodbg(At, MBB->begin());
            MachineInstr *Access = nullptr;
            Register Index;
            bool IsStore = false;
            if (MI.getOpcode() == MC6809::TFRp && MI.getOperand(1).getReg() == MC6809::AD) {
              Access = &*Prev;
              Index = MI.getOperand(0).getReg();
            } else if (Prev->getOpcode() == MC6809::TFRp && Prev->getOperand(0).getReg() == MC6809::AD) {
              Access = &MI;
              Index = Prev->getOperand(1).getReg();
              IsStore = true;
            }
            unsigned Opc = Access && (Index == MC6809::IX || Index == MC6809::IY || Index == MC6809::SU) ? sameAccessOf(Access->getOpcode(), Index, IsStore) : 0;
            // The word may be moved again further on, `ldd 2,y ; tfr d,x ;
            // ... ; tfr d,x`: each later move is then a load too, and D is
            // not wanted here either.
            if (Opc && !IsStore)
              Changed |= reloadLaterTransfers(*MBB, *Access, MI, TII, TRI);
            if (Opc && accumulatorDeadAfter(*MBB, At, TRI, /*TrustLiveOuts=*/true)) {
              MachineInstr *Direct = buildSameAccess(*MBB, MI, *Access, Opc, TII, TRI);
              // D is as it was before the pair, which is not recorded.
              K.Val[KA].reset();
              K.Val[KB].reset();
              stepKnownConstants(*Direct, K, TRI);
              Prev->eraseFromParent();
              MI.eraseFromParent();
              ++NumTransfersThroughDFolded;
              Changed = true;
              continue;
            }
          }
          stepKnownConstants(MI, K, TRI);
          continue;
        }
        SmallVector<KnownPiece, 4> P;
        knownPiecesOf(L->Reg, L->Value, P);
        unsigned Held = 0;
        for (const KnownPiece &Piece : P)
          Held += K.Val[Piece.first] == Piece.second;
        bool SetsC = MI.modifiesRegister(MC6809::C, &TRI);
        if (Held == P.size() && FlagsDead(MI, SetsC)) {
          for (const KnownPiece &Piece : P)
            extendKnownRegLiveness(MI, Piece.first, TRI);
          MI.eraseFromParent();
          ++NumConstantReloadsElided;
          Changed = true;
          continue;
        }
        // D with one byte already right: load the other.
        if (L->Reg == MC6809::AD && Held == 1) {
          bool HaveA = K.Val[KA] == P[0].second;
          uint16_t Byte = HaveA ? P[1].second : P[0].second;
          bool MayClear = SetsC || flagDeadAfter(*MBB, MI, MC6809::C, TRI);
          // `clrd` is no longer than a byte load.
          if (((Byte == 0 && MayClear) || MI.getOpcode() == MC6809::LDDi16) && FlagsDead(MI, SetsC)) {
            extendKnownRegLiveness(MI, HaveA ? KA : KB, TRI);
            LoadByteInstead(MI, HaveA, Byte, MayClear);
            ++NumConstantLoadsNarrowed;
            continue;
          }
        }
        stepKnownConstants(MI, K, TRI);
      }
      // What the block ends with now, for the blocks still to come. A fold
      // that took a value's way through D out of the end of the block, on
      // the successors' word that they do not read D, has left D without
      // the value, and the closing branch may no longer speak of D either.
      // (A block already done that went by D's value at the end of this
      // one made D live into itself, and that is what stops such a fold.)
      Out[MBB] = K;
      NoteEdgeFact(*MBB);
    }
  }
  return Changed;
}

//     overwrites the computed address, so dropping the LEA's advance is
//     unobservable — unconditionally safe.
//   * dst != base (the base survives the load): folding drops the base's new
//     value, so it is valid ONLY if that base register is dead after the load.
//     The counter-example is a walking pointer (`leax -2,x ; ldy ,x` advancing X
//     for the next iteration) — there X is live and must NOT fold.
// Requires adjacency (load immediately follows the LEA): the load redefines
// N/Z/V, so the LEA's dropped Z def is dead and needs no preservation.
bool MC6809LateOptimization::foldLEAIntoLoad(MachineBasicBlock &MBB) const {
  const auto &TRI = *MBB.getParent()->getSubtarget().getRegisterInfo();
  const TargetInstrInfo &TII = *MBB.getParent()->getSubtarget().getInstrInfo();
  bool Changed = false;
  for (auto It = MBB.begin(); It != MBB.end();) {
    MachineInstr &Lea = *It++;
    IdxSuf Suf = leaIdxSuffix(Lea.getOpcode());
    if (Suf == IdxSuf::None)
      continue;

    // The index register the LEA computes (X or Y) — its single INDEX16 def.
    Register IndexReg;
    for (const MachineOperand &MO : Lea.operands())
      if (MO.isReg() && MO.isDef() && MC6809::INDEX16RegClass.contains(MO.getReg())) {
        IndexReg = MO.getReg();
        break;
      }
    if (!IndexReg)
      continue;

    // Consumer: the immediately-following (non-debug) zero-offset load whose
    // base is the LEA's output (it dereferences the computed address).
    auto NextIt = std::next(Lea.getIterator());
    while (NextIt != MBB.end() && NextIt->isDebugInstr())
      ++NextIt;
    if (NextIt == MBB.end())
      continue;
    MachineInstr &Load = *NextIt;
    Register ValueReg = loadO0ValueReg(Load.getOpcode());
    // A store through the stepped register is the same thing with the value
    // read instead of written. The stored register may not be the stepped
    // one: `leau 4,u ; stu ,u` stores the new U, `stu 4,u` the old.
    Register StoredReg = ValueReg ? Register() : storeO0ValueReg(Load.getOpcode());
    if (StoredReg && StoredReg == IndexReg)
      continue;
    if ((!ValueReg && !StoredReg) || Load.getNumOperands() == 0 || !Load.getOperand(0).isReg() || Load.getOperand(0).getReg() != IndexReg)
      continue;

    // Safety. dst == base is always safe. dst != base requires the base (the
    // LEA's output) to be dead after the load: a `killed` flag on the load's
    // base use, or a definite dead liveness result.
    if (ValueReg != IndexReg) {
      bool BaseDead = Load.getOperand(0).isKill() || MBB.computeRegisterLiveness(&TRI, IndexReg, std::next(MachineBasicBlock::iterator(Load))) == MachineBasicBlock::LQR_Dead;
      if (!BaseDead)
        continue;
    }

    unsigned FoldedOpc = ValueReg ? indexedLoadOpcode(ValueReg, Suf) : indexedStoreOpcode(StoredReg, Suf);
    if (!FoldedOpc)
      continue;

    // Build the folded load: copy the LEA's explicit operands verbatim — they
    // are exactly the load's addressing operands for the same suffix
    // ((offset imm,) base). The base is the LEA's INPUT base (e.g. U in
    // `leax 4,u`), not the index register. The value-reg def, N/Z/V defs, and
    // any accumulator-offset implicit use come from the new opcode's descriptor.
    MachineInstrBuilder MIB = BuildMI(MBB, Load, Load.getDebugLoc(), TII.get(FoldedOpc));
    for (const MachineOperand &MO : Lea.explicit_operands())
      MIB.add(MO);
    MIB.cloneMemRefs(Load);

    Lea.eraseFromParent();
    Load.eraseFromParent();
    It = std::next(MIB->getIterator());
    ++NumLEAIntoLoad;
    Changed = true;
  }
  return Changed;
}

char MC6809LateOptimization::ID = 0;

INITIALIZE_PASS(MC6809LateOptimization, DEBUG_TYPE, "MC6809 Late Optimizations", false, false)

MachineFunctionPass *llvm::createMC6809LateOptimizationPass() { return new MC6809LateOptimization; }
