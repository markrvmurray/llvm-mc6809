//===-- MC6809PostIncExitUses.cpp - Exit uses through the stepped pointer -===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// A pointer that walks through memory in a loop -- `while (*p) p++` -- is one
// index register with its step folded into the access (`ldb ,x+`) as long as
// the pointer's only uses inside the loop are that access and the step. When
// the value before the step is also wanted after the loop (`p - start` in
// strlen), the pre-step pointer stays live across the access, which costs a
// copy per iteration and unfuses the step. Those outside uses are rewritten
// to read the stepped pointer minus the step, computed once where they are.
//
// Before that, a phi's constant input is given a block of its own on the
// edge it comes along, where loading it at the end of the block it comes
// from would cost something: every iteration of a loop the phi is outside,
// or a register that the block's branch is still reading.
//
//===----------------------------------------------------------------------===//

#include "MC6809.h"
#include "llvm/ADT/SmallPtrSet.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/GlobalISel/Utils.h"
#include "llvm/CodeGen/MachineDominators.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineLoopInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/InitializePasses.h"
#include "llvm/Support/Debug.h"

#define DEBUG_TYPE "mc6809-postinc-exit-uses"

using namespace llvm;

static cl::opt<bool> EnablePostIncExitUses("mc6809-enable-postinc-exit-uses", cl::init(true), cl::Hidden,
                                           cl::desc("Rewrite uses outside a loop of a stepped pointer's pre-step "
                                                    "value to the stepped value minus the step"));

namespace {

class MC6809PostIncExitUses : public MachineFunctionPass {
public:
  static char ID;
  MC6809PostIncExitUses() : MachineFunctionPass(ID) { initializeMC6809PostIncExitUsesPass(*PassRegistry::getPassRegistry()); }
  bool runOnMachineFunction(MachineFunction &MF) override;
  StringRef getPassName() const override { return "MC6809 loop exit uses through the stepped pointer"; }
  void getAnalysisUsage(AnalysisUsage &AU) const override {
    AU.addRequired<MachineDominatorTreeWrapperPass>();
    AU.addRequired<MachineLoopInfoWrapperPass>();
    MachineFunctionPass::getAnalysisUsage(AU);
  }
};

} // namespace

char MC6809PostIncExitUses::ID = 0;

INITIALIZE_PASS_BEGIN(MC6809PostIncExitUses, DEBUG_TYPE, "MC6809 loop exit uses through the stepped pointer", false, false)
INITIALIZE_PASS_DEPENDENCY(MachineDominatorTreeWrapperPass)
INITIALIZE_PASS_DEPENDENCY(MachineLoopInfoWrapperPass)
INITIALIZE_PASS_END(MC6809PostIncExitUses, DEBUG_TYPE, "MC6809 loop exit uses through the stepped pointer", false, false)

MachineFunctionPass *llvm::createMC6809PostIncExitUsesPass() { return new MC6809PostIncExitUses(); }

// Put a new block on the edge MBB -> Succ (generic MIR: the branch is a
// G_BR). Succ's phis are rewired to the new block.
// Only a block whose terminators are plain G_BR / G_BRCOND can have an
// edge split this way (a jump table names its targets in the table).
static bool hasSimpleTerminators(const MachineBasicBlock &MBB) {
  for (const MachineInstr &MI : MBB.terminators())
    if (MI.getOpcode() != TargetOpcode::G_BR && MI.getOpcode() != TargetOpcode::G_BRCOND)
      return false;
  return true;
}

static MachineBasicBlock *splitEdge(MachineBasicBlock &MBB, MachineBasicBlock &Succ) {
  MachineFunction &MF = *MBB.getParent();
  if (!hasSimpleTerminators(MBB))
    return nullptr;
  if (MBB.empty() || std::prev(MBB.end())->getOpcode() != TargetOpcode::G_BR) {
    // The block falls through to its layout successor: make that explicit
    // first, so that the new block can be laid out right after this one
    // whichever edge it splits (the fall-through one or a G_BRCOND target).
    auto LI = std::next(MBB.getIterator());
    if (LI != MF.end() && MBB.isSuccessor(&*LI)) {
      MachineIRBuilder MIB(MBB, MBB.end());
      MIB.buildBr(*LI);
    }
  }
  MachineBasicBlock *Split = MF.CreateMachineBasicBlock(MBB.getBasicBlock());
  MachineIRBuilder MIB(*Split, Split->begin());
  MIB.buildBr(Succ);
  Split->addSuccessor(&Succ);
  MF.insert(std::next(MBB.getIterator()), Split);
  MBB.ReplaceUsesOfBlockWith(&Succ, Split);
  Succ.replacePhiUsesWith(&MBB, Split);
  return Split;
}

// Something that is loaded where it is wanted, at no cost to anything else.
static bool isConstantLike(const MachineInstr *Def) {
  if (!Def)
    return false;
  switch (Def->getOpcode()) {
  case TargetOpcode::G_CONSTANT:
  case TargetOpcode::G_FCONSTANT:
  case TargetOpcode::G_GLOBAL_VALUE:
  case TargetOpcode::G_FRAME_INDEX:
    return true;
  default:
    return false;
  }
}

static cl::opt<bool> EnableSinkExitPhiConstants("mc6809-enable-sink-exit-phi-constants", cl::init(true), cl::Hidden,
                                                cl::desc("Materialise a constant that only feeds a phi across a loop's "
                                                         "exit edge on that edge instead of inside the loop"));

static cl::opt<bool> EnableSinkContendedPhiConstants("mc6809-enable-sink-contended-phi-constants", cl::init(true), cl::Hidden,
                                                     cl::desc("Materialise a constant that feeds a phi on the edge it comes "
                                                              "along when it wants the register the branch's compare reads"));

// The physical register V was copied from, looking through conversions that
// keep it in the same register (an argument, or a call's result).
static Register copiedFromPhysReg(Register V, const MachineRegisterInfo &MRI) {
  for (unsigned Depth = 0; Depth < 6; ++Depth) {
    const MachineInstr *Def = MRI.getVRegDef(V);
    if (!Def)
      return Register();
    switch (Def->getOpcode()) {
    case TargetOpcode::COPY:
    case TargetOpcode::G_FREEZE:
    case TargetOpcode::G_TRUNC:
    case TargetOpcode::G_ZEXT:
    case TargetOpcode::G_SEXT:
    case TargetOpcode::G_ANYEXT:
    case TargetOpcode::G_ASSERT_ZEXT:
    case TargetOpcode::G_ASSERT_SEXT:
    case TargetOpcode::G_ASSERT_ALIGN:
    case TargetOpcode::G_PTRTOINT:
    case TargetOpcode::G_INTTOPTR:
    case TargetOpcode::G_BITCAST:
      V = Def->getOperand(1).getReg();
      if (V.isPhysical())
        return V;
      break;
    default:
      return Register();
    }
  }
  return Register();
}

// The physical registers V is copied to, directly or through a phi or a
// conversion (a return value, a call's argument).
static void copiedToPhysRegs(Register V, const MachineRegisterInfo &MRI, SmallVectorImpl<Register> &Out, unsigned Depth = 0) {
  for (const MachineInstr &U : MRI.use_nodbg_instructions(V)) {
    switch (U.getOpcode()) {
    case TargetOpcode::COPY:
    case TargetOpcode::G_PHI:
    case TargetOpcode::PHI:
    case TargetOpcode::G_TRUNC:
    case TargetOpcode::G_ZEXT:
    case TargetOpcode::G_SEXT:
    case TargetOpcode::G_ANYEXT:
    case TargetOpcode::G_PTRTOINT:
    case TargetOpcode::G_INTTOPTR:
    case TargetOpcode::G_BITCAST: {
      Register D = U.getOperand(0).getReg();
      if (D.isPhysical())
        Out.push_back(D);
      else if (Depth < 3)
        copiedToPhysRegs(D, MRI, Out, Depth + 1);
      break;
    }
    default:
      break;
    }
  }
}

// V is wanted after a call that follows its definition: there is a call on
// a path from the definition to one of its uses. Such a value cannot stay
// in a register a call clobbers, wherever its constant rivals are put.
static bool liveAcrossCall(Register V, const MachineRegisterInfo &MRI) {
  const MachineInstr *Def = MRI.getVRegDef(V);
  if (!Def)
    return true;
  const MachineBasicBlock *DefB = Def->getParent();
  auto CallIn = [](MachineBasicBlock::const_iterator I, MachineBasicBlock::const_iterator E) {
    for (; I != E; ++I)
      if (I->isCall())
        return true;
    return false;
  };
  for (const MachineOperand &UseMO : MRI.use_nodbg_operands(V)) {
    const MachineInstr &U = *UseMO.getParent();
    // A phi reads its input at the end of the block it comes from.
    const MachineBasicBlock *UB = U.getParent();
    MachineBasicBlock::const_iterator UEnd = U.getIterator();
    if (U.isPHI()) {
      UB = U.getOperand(UseMO.getOperandNo() + 1).getMBB();
      UEnd = UB->end();
    }
    if (UB == DefB) {
      if (CallIn(std::next(Def->getIterator()), UEnd))
        return true;
      continue;
    }
    if (CallIn(UB->begin(), UEnd) || CallIn(std::next(Def->getIterator()), DefB->end()))
      return true;
    SmallPtrSet<const MachineBasicBlock *, 16> Seen;
    SmallVector<const MachineBasicBlock *, 16> Work(UB->pred_begin(), UB->pred_end());
    while (!Work.empty()) {
      const MachineBasicBlock *B = Work.pop_back_val();
      if (B == DefB || B == UB || !Seen.insert(B).second)
        continue;
      if (CallIn(B->begin(), B->end()))
        return true;
      Work.append(B->pred_begin(), B->pred_end());
    }
  }
  return false;
}

// V can be computed in an index register: a constant, something loaded,
// something that arrived in one of the registers To, a pointer stepped by a
// constant, or a phi of such. Anything else -- an extension, a logical
// operation, an add of two values -- is made in the accumulator, and takes
// a phi it feeds there with it.
static bool madeInIndexRegister(Register V, ArrayRef<Register> To, const MachineRegisterInfo &MRI, unsigned Depth = 0) {
  const TargetRegisterInfo &TRI = *MRI.getTargetRegisterInfo();
  const MachineInstr *Def = MRI.getVRegDef(V);
  if (!Def || Depth > 4)
    return false;
  switch (Def->getOpcode()) {
  case TargetOpcode::G_CONSTANT:
  case TargetOpcode::G_GLOBAL_VALUE:
  case TargetOpcode::G_FRAME_INDEX:
  case TargetOpcode::G_LOAD:
    return true;
  case TargetOpcode::COPY:
  case TargetOpcode::G_FREEZE:
  case TargetOpcode::G_PTRTOINT:
  case TargetOpcode::G_INTTOPTR:
  case TargetOpcode::G_ASSERT_ALIGN: {
    Register S = Def->getOperand(1).getReg();
    if (S.isPhysical())
      return any_of(To, [&](Register R) { return TRI.regsOverlap(S, R); });
    return madeInIndexRegister(S, To, MRI, Depth + 1);
  }
  case TargetOpcode::G_PTR_ADD:
  case TargetOpcode::G_ADD: {
    const MachineInstr *Off = MRI.getVRegDef(Def->getOperand(2).getReg());
    return Off && Off->getOpcode() == TargetOpcode::G_CONSTANT && madeInIndexRegister(Def->getOperand(1).getReg(), To, MRI, Depth + 1);
  }
  case TargetOpcode::G_PHI:
  case TargetOpcode::PHI:
    for (unsigned I = 1; I < Def->getNumOperands(); I += 2)
      if (Def->getOperand(I).getReg() != Def->getOperand(0).getReg() && !madeInIndexRegister(Def->getOperand(I).getReg(), To, MRI, Depth + 1))
        return false;
    return true;
  default:
    return false;
  }
}

// The tested value, or what it was converted from, is live across a call:
// it has to leave the register it arrived in whatever else happens.
static bool testedValueOutlivesCall(Register V, const MachineRegisterInfo &MRI) {
  while (V.isVirtual()) {
    if (liveAcrossCall(V, MRI))
      return true;
    const MachineInstr *Def = MRI.getVRegDef(V);
    if (!Def || Def->getNumOperands() < 2 || !Def->getOperand(1).isReg())
      break;
    V = Def->getOperand(1).getReg();
  }
  return false;
}

// The branch that ends PB compares a value that arrived in a physical
// register which the phi's value is on its way to, and will be in from the
// start: `if (p == NULL) return 0;` tests the argument in the register the
// result goes back in, and so does a test of a call's result ahead of a
// constant return. Only for a 16-bit value all of whose inputs an index
// register can take: one that is put together in the accumulator and
// transferred at the end does not meet the compare's register at all.
static bool phiConstantContendsWithCompare(const MachineInstr &Phi, const MachineBasicBlock &PB, const MachineRegisterInfo &MRI) {
  const TargetRegisterInfo &TRI = *MRI.getTargetRegisterInfo();
  if (MRI.getType(Phi.getOperand(0).getReg()).getSizeInBits() != 16)
    return false;
  SmallVector<Register, 4> To;
  copiedToPhysRegs(Phi.getOperand(0).getReg(), MRI, To);
  if (To.empty() || !madeInIndexRegister(Phi.getOperand(0).getReg(), To, MRI))
    return false;
  for (const MachineInstr &Term : PB.terminators()) {
    if (Term.getOpcode() != TargetOpcode::G_BRCOND)
      continue;
    const MachineInstr *Cmp = MRI.getVRegDef(Term.getOperand(0).getReg());
    while (Cmp && (Cmp->getOpcode() == TargetOpcode::G_TRUNC || Cmp->getOpcode() == TargetOpcode::COPY) && Cmp->getOperand(1).getReg().isVirtual())
      Cmp = MRI.getVRegDef(Cmp->getOperand(1).getReg());
    if (!Cmp || Cmp->getOpcode() != TargetOpcode::G_ICMP)
      continue;
    for (unsigned I : {2u, 3u}) {
      Register Tested = Cmp->getOperand(I).getReg();
      Register From = copiedFromPhysReg(Tested, MRI);
      if (From && any_of(To, [&](Register R) { return TRI.regsOverlap(From, R); }) && !testedValueOutlivesCall(Tested, MRI))
        return true;
    }
  }
  return false;
}

// A phi's constant input is fed by a copy at the end of the block it comes
// from. Two cases where that is the wrong place, and the constant gets a
// block of its own on the edge instead:
//
//  - The block is inside a loop and the phi outside it (`return NULL` after
//    a search loop, say). The copy would run every iteration, in a register
//    the loop could use (an index register for a pointer result, which is
//    exactly what a search loop's counter would want).
//
//  - The block ends in a branch on a value that sits in the register the
//    constant is headed for: `if (fd == -1) return 0;`, or a test of what a
//    call returned ahead of `return NULL`. The copy comes before the
//    compare, so one of the two has to move -- the tested value to another
//    register, often a callee-saved one that then has to be saved. On the
//    edge the constant is loaded after the compare has read the value.
static bool sinkConstantPhiInputs(MachineFunction &MF, const MachineLoopInfo &MLI) {
  if (!EnableSinkExitPhiConstants && !EnableSinkContendedPhiConstants)
    return false;
  MachineRegisterInfo &MRI = MF.getRegInfo();
  bool Changed = false;
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &Phi : make_early_inc_range(MBB.phis())) {
      // One contended input is enough to keep the phi out of the register
      // it wants, so if there is one, every constant that comes from a
      // branching block goes onto its edge.
      bool Contended = false;
      if (EnableSinkContendedPhiConstants)
        for (unsigned I = 1; I < Phi.getNumOperands() && !Contended; I += 2)
          Contended = isConstantLike(MRI.getVRegDef(Phi.getOperand(I).getReg())) && Phi.getOperand(I + 1).getMBB()->succ_size() >= 2 && phiConstantContendsWithCompare(Phi, *Phi.getOperand(I + 1).getMBB(), MRI);
      for (unsigned I = 1; I < Phi.getNumOperands(); I += 2) {
        Register V = Phi.getOperand(I).getReg();
        MachineBasicBlock *PB = Phi.getOperand(I + 1).getMBB();
        if (PB->succ_size() < 2)
          continue;
        // Wherever the constant is defined now, the localizer will bring it
        // next to its use -- the end of the block the phi takes it from.
        MachineInstr *Def = MRI.getVRegDef(V);
        if (!isConstantLike(Def))
          continue;
        MachineLoop *L = MLI.getLoopFor(PB);
        bool LeavesLoop = EnableSinkExitPhiConstants && L && !L->contains(&MBB);
        if (!LeavesLoop && !Contended)
          continue;
        MachineBasicBlock *NB = splitEdge(*PB, MBB);
        if (!NB)
          continue;
        // The split rewired this phi's incoming block to NB; a fresh copy of
        // the constant there feeds it (the original keeps its other uses).
        MachineInstr *Clone = MF.CloneMachineInstr(Def);
        Register NV = MRI.cloneVirtualRegister(V);
        Clone->getOperand(0).setReg(NV);
        NB->insert(NB->begin(), Clone);
        Phi.getOperand(I).setReg(NV);
        Changed = true;
      }
    }
  }
  return Changed;
}

bool MC6809PostIncExitUses::runOnMachineFunction(MachineFunction &MF) {
  if (!EnablePostIncExitUses)
    return false;
  MachineRegisterInfo &MRI = MF.getRegInfo();
  auto &MDT = getAnalysis<MachineDominatorTreeWrapperPass>().getDomTree();
  auto &MLI = getAnalysis<MachineLoopInfoWrapperPass>().getLI();
  bool Changed = sinkConstantPhiInputs(MF, MLI);
  if (Changed) {
    // New blocks on edges: the dominator tree and loop structure below
    // must know them.
    MDT.recalculate(MF);
    MLI.releaseMemory();
    MLI.analyze(MDT);
  }

  for (MachineLoop *L : MLI.getLoopsInPreorder()) {
    MachineBasicBlock *Header = L->getHeader();
    for (MachineInstr &Phi : Header->phis()) {
      Register P = Phi.getOperand(0).getReg();
      if (!MRI.getType(P).isPointer())
        continue;
      // The step: a G_PTR_ADD of P by a small constant, inside the loop,
      // feeding the phi back; the access: a load or store through P at
      // offset 0 of the step's size, in the step's block. Nothing else in
      // the loop may read P (or the fusion could not happen anyway) but an
      // address at a constant offset from it, which is looked at below.
      MachineInstr *Step = nullptr, *Access = nullptr;
      int64_t C = 0;
      bool Other = false;
      SmallVector<MachineOperand *, 4> Outside;
      SmallVector<std::pair<MachineInstr *, int64_t>, 2> Offsets;
      auto FeedsBack = [&](Register R) {
        for (unsigned I = 1; I < Phi.getNumOperands(); I += 2)
          if (Phi.getOperand(I).getReg() == R && L->contains(Phi.getOperand(I + 1).getMBB()))
            return true;
        return false;
      };
      for (MachineOperand &Use : MRI.use_nodbg_operands(P)) {
        MachineInstr &U = *Use.getParent();
        if (!L->contains(U.getParent())) {
          Outside.push_back(&Use);
          continue;
        }
        if (&U == &Phi) {
          Other = true; // a self loop of one block? leave it
          break;
        }
        if (U.getOpcode() == TargetOpcode::G_PTR_ADD && U.getOperand(1).getReg() == P) {
          auto K = getIConstantVRegValWithLookThrough(U.getOperand(2).getReg(), MRI);
          const bool Back = FeedsBack(U.getOperand(0).getReg());
          if (K && Back && !Step && (K->Value.abs() == 1 || K->Value.abs() == 2)) {
            Step = &U;
            C = K->Value.getSExtValue();
            continue;
          }
          if (K && !Back) {
            Offsets.emplace_back(&U, K->Value.getSExtValue());
            continue;
          }
        }
        if ((U.getOpcode() == TargetOpcode::G_LOAD || U.getOpcode() == TargetOpcode::G_STORE) && !Access && U.getOperand(1).getReg() == P) {
          Access = &U;
          continue;
        }
        Other = true;
        break;
      }
      if (Other || !Step || !Access)
        continue;
      if (Access->memoperands_empty() || !(*Access->memoperands_begin())->getSize().hasValue())
        continue;
      // The access must be the step's size and (a post-step access is
      // `*p++`, a pre-step one `*--p`) sit on the right side of the step.
      unsigned Size = (*Access->memoperands_begin())->getSize().getValue();
      if (int64_t(Size) != std::abs(C))
        continue;
      Register Stepped = Step->getOperand(0).getReg();
      // What else reads P at an offset must be an address read after the
      // access, which the stepped pointer serves as well (see below).
      bool AddressesAfter = C > 0 || Offsets.empty();
      for (const auto &[Add, K] : Offsets)
        for (MachineOperand &Use : MRI.use_nodbg_operands(Add->getOperand(0).getReg())) {
          MachineInstr &U = *Use.getParent();
          const bool Address = (U.getOpcode() == TargetOpcode::G_LOAD || U.getOpcode() == TargetOpcode::G_STORE) && Use.getOperandNo() == 1;
          AddressesAfter &= Address && &U != Access && MDT.dominates(Access, &U);
        }
      if (!AddressesAfter)
        continue;
      // A debug value that names a pointer ahead of where the pointer is now
      // made has nothing to name.
      auto DropDebugUsesAhead = [&](Register R, const MachineInstr &Def) {
        for (MachineInstr &Dbg : make_early_inc_range(MRI.use_instructions(R)))
          if (Dbg.isDebugValue() && !MDT.dominates(&Def, &Dbg))
            Dbg.setDebugValueUndef();
      };
      // A forward step that sits ahead of the access because something reads
      // through the stepped pointer first:
      //
      //     for (; (p[0] = p[1]) != 0; p++) ;
      //     ; %q = G_PTR_ADD %p, 2 ; %v = G_LOAD %q ; G_STORE %v, %p
      //
      // That read is `2,p` from the pointer as it stands, and with it written
      // so the step can come down to the access and be folded into it
      // (`ldd 2,x ; std ,x++`). Left where it is, the stepped pointer and
      // the one the access goes through are two registers, and a copy from
      // the one to the other each time round. Only where every reader of
      // the stepped pointer ahead of the access is the address of a load or
      // a store: anything else would want it in a register all the same.
      if (C > 0 && Step->getParent() == Access->getParent() && MDT.dominates(Step, Access)) {
        SmallVector<MachineOperand *, 4> Early;
        bool Addresses = true;
        for (MachineOperand &Use : MRI.use_nodbg_operands(Stepped)) {
          MachineInstr &U = *Use.getParent();
          if (U.getParent() != Access->getParent() || U.isPHI() || !MDT.dominates(&U, Access))
            continue;
          if ((U.getOpcode() == TargetOpcode::G_LOAD || U.getOpcode() == TargetOpcode::G_STORE) && Use.getOperandNo() == 1)
            Early.push_back(&Use);
          else
            Addresses = false;
        }
        if (Addresses && !Early.empty()) {
          MachineIRBuilder B(*Step);
          LLT PtrTy = MRI.getType(P);
          auto Off = B.buildConstant(LLT::scalar(PtrTy.getSizeInBits()), C);
          Register Ahead = B.buildPtrAdd(PtrTy, P, Off).getReg(0);
          for (MachineOperand *Use : Early)
            Use->setReg(Ahead);
          Step->moveBefore(&*std::next(Access->getIterator()));
          DropDebugUsesAhead(Stepped, *Step);
          Changed = true;
        }
      }
      // A forward step that sits after the access -- in a later block (past
      // the loop's exit test, say) or further down the same one -- is pure
      // arithmetic on a value the access already has: bring it right up to
      // the access, where the selector can fold it in. Only a step the
      // access dominates can move; its result keeps dominating its uses. (A
      // step already before the access is fused as it stands.)
      bool StepAfterInBlock = false;
      if (Step->getParent() == Access->getParent())
        for (auto It = std::next(Access->getIterator()); It != Access->getParent()->end(); ++It)
          if (&*It == Step) {
            StepAfterInBlock = true;
            break;
          }
      // Not worth it for a load whose one consumer will read the memory
      // itself (a compare selected as CompareBranch_*_Mem, a 16-bit
      // arithmetic op that folds the load): the load never becomes a
      // fused access, and a step ahead of the consumer only keeps both
      // the old and the new pointer live across it. (A compare-and-branch
      // gets its walking form after allocation instead.)
      auto ConsumerFoldsLoad = [&](const MachineInstr &Ld) {
        if (Ld.getOpcode() != TargetOpcode::G_LOAD || !MRI.hasOneNonDBGUse(Ld.getOperand(0).getReg()))
          return false;
        const MachineInstr &U = *MRI.use_instr_nodbg_begin(Ld.getOperand(0).getReg());
        switch (U.getOpcode()) {
        case TargetOpcode::G_ICMP: {
          // A test against zero is the load's own flags (`ldb ,x+ ; bne`);
          // a compare against anything else reads the memory itself.
          Register Other = U.getOperand(2).getReg() == Ld.getOperand(0).getReg() ? U.getOperand(3).getReg() : U.getOperand(2).getReg();
          auto K = getIConstantVRegValWithLookThrough(Other, MRI);
          return !(K && K->Value.isZero());
        }
        case TargetOpcode::G_ADD:
        case TargetOpcode::G_SUB:
        case TargetOpcode::G_AND:
        case TargetOpcode::G_OR:
        case TargetOpcode::G_XOR:
        case TargetOpcode::G_UADDO:
        case TargetOpcode::G_UADDE:
        case TargetOpcode::G_USUBO:
        case TargetOpcode::G_USUBE:
          return MRI.getType(Ld.getOperand(0).getReg()) == LLT::scalar(16);
        default:
          return false;
        }
      };
      if (C > 0 && (Step->getParent() != Access->getParent() || (StepAfterInBlock && std::next(Access->getIterator()) != Step->getIterator()))) {
        if (!MDT.dominates(Access, Step) || ConsumerFoldsLoad(*Access))
          continue;
        MachineIRBuilder B(*Access->getParent(), std::next(Access->getIterator()));
        B.setDebugLoc(Step->getDebugLoc());
        LLT PtrTy = MRI.getType(P);
        auto Off = B.buildConstant(LLT::scalar(PtrTy.getSizeInBits()), C);
        Register NewStepped = B.buildPtrAdd(PtrTy, P, Off).getReg(0);
        MRI.replaceRegWith(Stepped, NewStepped);
        Step->eraseFromParent();
        Step = MRI.getVRegDef(NewStepped);
        Stepped = NewStepped;
        Changed = true;
      }
      // The pointer read at an offset after the access through it:
      //
      //     ; %v = G_LOAD %p ; %a = G_PTR_ADD %p, -2 ; G_STORE %v, %a
      //     ; %q = G_PTR_ADD %p, 2
      //
      // keeps the pointer as it was past the access, so the step cannot be
      // folded into it (`ldy ,x ; sty -2,x ; leax 2,x`). Read from the
      // stepped pointer, a step less far, it lets the pointer die at the
      // access (`ldy ,x++ ; sty -4,x`).
      if (!Offsets.empty()) {
        // The step right after the access, with at most its constant
        // between.
        auto Next = std::next(Access->getIterator());
        while (Next != Access->getParent()->end() && (Next->isDebugInstr() || Next->getOpcode() == TargetOpcode::G_CONSTANT))
          ++Next;
        if (Next != Step->getIterator())
          continue;
        LLT PtrTy = MRI.getType(P);
        for (const auto &[Add, K] : Offsets) {
          MachineIRBuilder B(*Step->getParent(), std::next(Step->getIterator()));
          B.setDebugLoc(Add->getDebugLoc());
          auto Off = B.buildConstant(LLT::scalar(PtrTy.getSizeInBits()), K - C);
          auto Moved = B.buildPtrAdd(PtrTy, Stepped, Off);
          const Register Old = Add->getOperand(0).getReg();
          DropDebugUsesAhead(Old, *Moved);
          MRI.replaceRegWith(Old, Moved.getReg(0));
          Add->eraseFromParent();
        }
        Changed = true;
      }
      if (Access->getParent() != Step->getParent())
        continue;
      bool AccessFirst = false;
      for (auto It = Access->getIterator(); It != Access->getParent()->end(); ++It)
        if (&*It == Step) {
          AccessFirst = true;
          break;
        }
      if (AccessFirst != (C > 0))
        continue;
      if (Outside.empty())
        continue;
      // Every outside use must be dominated by the step: a plain
      // instruction directly, a phi through the in-loop predecessor its
      // incoming value comes from (the rewritten value is computed on that
      // exit edge, in a block of its own so the loop does not pay for it).
      bool AllDominated = true;
      for (MachineOperand *Use : Outside) {
        MachineInstr &U = *Use->getParent();
        if (U.isPHI()) {
          // The value is needed at the end of the incoming block: fine if
          // that block is outside the loop and the step dominates it, or
          // an exit edge that can take a block of its own.
          unsigned Idx = Use->getOperandNo();
          MachineBasicBlock *PB = U.getOperand(Idx + 1).getMBB();
          if (!MDT.dominates(Step->getParent(), PB) || (L->contains(PB) && (PB->succ_size() < 2 || !hasSimpleTerminators(*PB)))) {
            AllDominated = false;
            break;
          }
        } else if (!MDT.dominates(Step, &U)) {
          AllDominated = false;
          break;
        }
      }
      if (!AllDominated)
        continue;

      // Rewrite: one `stepped - C` per using block, at its first non-phi;
      // for a phi, in a new block on the exit edge.
      LLT PtrTy = MRI.getType(P);
      LLT OffTy = LLT::scalar(PtrTy.getSizeInBits());
      DenseMap<MachineBasicBlock *, Register> PerBlock;
      auto Materialise = [&](MachineBasicBlock &UB, MachineBasicBlock::iterator At, const DebugLoc &DL) {
        Register &R = PerBlock[&UB];
        if (!R) {
          MachineIRBuilder B(UB, At);
          B.setDebugLoc(DL);
          auto Off = B.buildConstant(OffTy, -C);
          R = B.buildPtrAdd(PtrTy, Stepped, Off).getReg(0);
        }
        return R;
      };
      for (MachineOperand *Use : Outside) {
        MachineInstr &U = *Use->getParent();
        if (U.isPHI()) {
          unsigned Idx = Use->getOperandNo();
          MachineBasicBlock *PB = U.getOperand(Idx + 1).getMBB();
          if (!L->contains(PB)) {
            Use->setReg(Materialise(*PB, PB->getFirstTerminator(), U.getDebugLoc()));
            continue;
          }
          MachineBasicBlock *NB = splitEdge(*PB, *U.getParent());
          // The split rewired the phi's incoming block to NB.
          Use->setReg(Materialise(*NB, NB->begin(), U.getDebugLoc()));
          continue;
        }
        MachineBasicBlock *UB = U.getParent();
        Use->setReg(Materialise(*UB, UB->getFirstNonPHI(), U.getDebugLoc()));
      }
      LLVM_DEBUG(dbgs() << "Rewrote outside uses of " << Phi << "  through the stepped " << *Step);
      Changed = true;
    }
  }
  return Changed;
}
