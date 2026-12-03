//===-- MC6809DirectPageAlloc.cpp - MC6809 Direct Page Allocation ---------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
///
/// \file
/// This file defines the MC6809 direct page allocation pass.
///
//===----------------------------------------------------------------------===//

#include "MC6809DirectPageAlloc.h"

#include "MC6809.h"
#include "MC6809CallGraphUtils.h"
#include "MC6809MachineFunctionInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/MapVector.h"
#include "llvm/ADT/PostOrderIterator.h"
#include "llvm/ADT/SCCIterator.h"
#include "llvm/ADT/SetVector.h"
#include "llvm/Analysis/BasicAliasAnalysis.h"
#include "llvm/Analysis/BlockFrequencyInfo.h"
#include "llvm/Analysis/CallGraph.h"
#include "llvm/Analysis/DominanceFrontier.h"
#include "llvm/Analysis/GlobalsModRef.h"
#include "llvm/Analysis/IVUsers.h"
#include "llvm/Analysis/LoopInfo.h"
#include "llvm/Analysis/MemoryDependenceAnalysis.h"
#include "llvm/Analysis/ScalarEvolution.h"
#include "llvm/Analysis/ScalarEvolutionAliasAnalysis.h"
#include "llvm/CodeGen/LazyMachineBlockFrequencyInfo.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineBlockFrequencyInfo.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineModuleInfo.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetSubtargetInfo.h"
#include "llvm/IR/Dominators.h"
#include "llvm/IR/GlobalVariable.h"
#include "llvm/IR/Module.h"
#include "llvm/Support/BlockFrequency.h"
#include "llvm/Support/Casting.h"
#include <algorithm>
#include <memory>
#include <utility>

#define DEBUG_TYPE "mc6809-direct-page-alloc"

using namespace llvm;

namespace {

cl::opt<uint64_t> DPAvail("dp-avail",
                          cl::desc("Number of bytes of direct page available for "
                                   "the compiler in the current TU"),
                          cl::value_desc("bytes"));

// A global variable that could live in the direct page.
//
// Only globals are candidates. The pass this came from also offered a
// function's stack slots, to be kept in fixed direct-page bytes. That is the
// static stack's work here (MC6809StaticStackAlloc): it has the proof that a
// function cannot be active twice, without which a fixed slot is wrong, and
// the code that addresses the slots, and it can place them in the direct page
// itself.
struct Candidate {
  GlobalVariable *GV;
  size_t Size;

  // The number of DP locations tentatively assigned to this candidate. When
  // this reaches Size, the assignment is final.
  unsigned AssignedSize = 0;
};

struct LocalCandidate {
  Candidate *Cand;
  // Benefit relative to local function entry.
  float Benefit;
};

struct EntryCandidate {
  LocalCandidate *LC;
  float Benefit;
};

} // namespace

#ifndef NDEBUG
static raw_ostream &operator<<(raw_ostream &OS, const Candidate &C) {
  OS << "Global " << *C.GV << ", Size " << C.Size;
  if (C.AssignedSize) {
    if (C.AssignedSize == C.Size)
      OS << ", Assigned";
    else
      OS << ", Partially assigned " << C.AssignedSize;
  }
  return OS;
}

static raw_ostream &operator<<(raw_ostream &OS, const LocalCandidate &EC) {
  OS << *EC.Cand << ", Benefit " << EC.Benefit;
  return OS;
}

static raw_ostream &operator<<(raw_ostream &OS, const EntryCandidate &EC) {
  OS << *EC.LC << ", Global benefit " << EC.Benefit;
  return OS;
}
#endif

namespace {

// A strongly connected component in the call graph. These SCCs themselves form
// a DAG used throughout this algorithm.
struct SCC {
  SmallVector<Function *> Funcs;
  SmallVector<SCC *> Callees;
  SmallVector<LocalCandidate> Candidates;
};

// A view of the SCC graph rooted at an externally callable node. Since we can't
// generally reason about the relative frequencies of calls from outside the TU,
// instead DP's are assigned equally to EntryGraphs round-robin.
struct EntryGraph {
  SCC *Entry;

  // Candidates scored for this entry point, ordered best first.
  std::vector<EntryCandidate> Candidates = {};

  bool IsINR = false;

  size_t NextCand = 0;
};

struct SCCGraph {
  std::vector<SCC> SCCs;
  DenseMap<const Function *, SCC *> FunctionSCCs;
  // Corresponds to the external calling sentinel call graph node.
  SCC *ExternalCallingSCC;
  std::vector<std::unique_ptr<Candidate>> Candidates;
  // Bytes of direct page given out so far.
  size_t GlobalDPSize = 0;
};

} // namespace

template <> struct llvm::GraphTraits<EntryGraph> {
  using NodeRef = SCC *;
  using ChildIteratorType = SmallVector<SCC *>::iterator;

  static NodeRef getEntryNode(const EntryGraph &EG) { return EG.Entry; }
  static ChildIteratorType child_begin(NodeRef N) { return N->Callees.begin(); }
  static ChildIteratorType child_end(NodeRef N) { return N->Callees.end(); }
};

namespace {

class MC6809DirectPageAlloc : public ModulePass {
public:
  static char ID;

  MC6809DirectPageAlloc() : ModulePass(ID) { llvm::initializeMC6809DirectPageAllocPass(*PassRegistry::getPassRegistry()); }

  bool runOnModule(Module &M) override;
  void getAnalysisUsage(AnalysisUsage &AU) const override;

private:
  MachineModuleInfo *MMI;
  unsigned ModuleDPAvail;
  SCCGraph buildSCCGraph(Module &M);

  void collectCandidates(MachineFunction &MF, std::vector<std::unique_ptr<Candidate>> &Candidates, SmallVectorImpl<LocalCandidate> &LocalCandidates, DenseMap<GlobalVariable *, Candidate *> &GVCandidates);

  std::vector<EntryGraph> buildEntryGraphs(Module &M, SCCGraph &SCCGraph);
  bool assignDPs(SCCGraph &SCCGraph, std::vector<EntryGraph>::iterator Begin, std::vector<EntryGraph>::iterator End);
  bool assignDP(SCCGraph &SCCGraph, EntryGraph &EG);
};
} // namespace

void MC6809DirectPageAlloc::getAnalysisUsage(AnalysisUsage &AU) const {
  AU.setPreservesCFG();
  AU.addRequired<MachineModuleInfoWrapperPass>();
  AU.addPreserved<MachineModuleInfoWrapperPass>();
  AU.addRequired<BlockFrequencyInfoWrapperPass>();
  AU.addRequired<CallGraphWrapperPass>();

  AU.addPreserved<BasicAAWrapperPass>();
  AU.addPreserved<DominanceFrontierWrapperPass>();
  AU.addPreserved<DominatorTreeWrapperPass>();
  AU.addPreserved<AAResultsWrapperPass>();
  AU.addPreserved<GlobalsAAWrapperPass>();
  AU.addPreserved<IVUsersWrapperPass>();
  AU.addPreserved<LoopInfoWrapperPass>();
  AU.addPreserved<MemoryDependenceWrapperPass>();
  AU.addPreserved<ScalarEvolutionWrapperPass>();
  AU.addPreserved<SCEVAAWrapperPass>();
}

static float getFreq(const BlockFrequencyInfo &BFI, MachineBasicBlock &MBB);

bool MC6809DirectPageAlloc::runOnModule(Module &M) {
  if (!DPAvail)
    return false;

  // Bug #296 Phase 5: the prior `DPAvail <= 256 - 32` assertion
  // reserved 32 bytes of DP for "imaginary registers" — but the
  // imaginary-reg DP-symbol emission path is currently disabled
  // (see MC6809AsmPrinter.cpp:220-225, "Direct page pseudo-registers
  // (__rc0..__rc31) are not currently used by the GlobalISel
  // backend").  Imaginary regs are fully allocated to real physregs
  // upstream of AsmPrinter and never reach the lowering that would
  // emit DP-relative symbols.  The reservation was defensive dead
  // code; dropping it recovers ~32 bytes of DP for user
  // `__attribute__((directpage))` storage.  If the underlying
  // invariant ever breaks, the resulting failure is loud (the
  // MCSymbolELF::setOther assertion the AsmPrinter comment cites,
  // not this assert).

  ModuleDPAvail = DPAvail;
  for (GlobalVariable &GV : M.globals()) {
    StringRef SecName = GV.getSection();
    if (MC6809::isDirectPageSectionName(SecName) || GV.getAddressSpace() == MC6809::AS_DirectPage) {
      size_t Size = (GV.getParent()->getDataLayout().getTypeSizeInBits(GV.getValueType()) + 7) / 8;
      if (Size >= ModuleDPAvail)
        return false;
      ModuleDPAvail -= Size;
    }
  }

  MMI = &getAnalysis<MachineModuleInfoWrapperPass>().getMMI();

  LLVM_DEBUG(dbgs() << "*******************************************************"
                       "*************************\n");
  LLVM_DEBUG(dbgs() << "** MC6809 Direct Page Allocation\n");
  LLVM_DEBUG(dbgs() << "*******************************************************"
                       "*************************\n");

  SCCGraph SCCGraph = buildSCCGraph(M);

  std::vector<EntryGraph> EntryGraphs = buildEntryGraphs(M, SCCGraph);

  // Interrupt-norecurse functions get absolute priority, since they're almost
  // always time-sensitive.
  const auto RegularEGBegin = partition(EntryGraphs, [](EntryGraph &EG) { return !EG.IsINR; });

  // Assign DP locations to entry graphs round-robin until no candidates remain.
  LLVM_DEBUG(dbgs() << "Assigning DP to candidates:\n");
  while (assignDPs(SCCGraph, EntryGraphs.begin(), RegularEGBegin))
    ;
  while (assignDPs(SCCGraph, RegularEGBegin, EntryGraphs.end()))
    ;

  LLVM_DEBUG(dbgs() << "Enacting assignments:\n");

  bool Changed = false;
  for (std::unique_ptr<Candidate> &Cand : SCCGraph.Candidates) {
    if (Cand->AssignedSize < Cand->Size)
      continue;
    Changed = true;
    // The dance here with Tmp avoids an infinite recursion in
    // replaceAllUsesWith().
    auto *Tmp = new GlobalVariable(M, Cand->GV->getValueType(), Cand->GV->isConstant(), Cand->GV->getLinkage(), Cand->GV->getInitializer());
    Cand->GV->replaceAllUsesWith(Tmp);
    Cand->GV->mutateType(PointerType::get(M.getContext(), MC6809::AS_DirectPage));
    Tmp->replaceAllUsesWith(ConstantExpr::getAddrSpaceCast(Cand->GV, PointerType::get(M.getContext(), 0)));
    Tmp->eraseFromParent();
    LLVM_DEBUG(dbgs() << "  " << *Cand->GV << '\n');
  }

  return Changed;
}

// Contract the call graph into its strongly-connect components, then build a
// SCC DAG out of the results.
SCCGraph MC6809DirectPageAlloc::buildSCCGraph(Module &M) {
  auto &CG = getAnalysis<CallGraphWrapperPass>().getCallGraph();

  mc6809::addLibcallEdges(CG, *MMI);
  mc6809::addExternalEdges(CG);
  LLVM_DEBUG(CG.dump());

  std::vector<SCC> SCCs;
  // In insertion order, not pointer order: the callee order decides the order
  // the frequencies are summed in, and so the placement for identical input.
  std::vector<SmallSetVector<const CallGraphNode *, 4>> SCCCallees;
  DenseMap<const CallGraphNode *, size_t> SCCIdx;
  std::vector<std::unique_ptr<Candidate>> Candidates;
  DenseMap<GlobalVariable *, Candidate *> GVCandidates;
  for (auto I = scc_begin(&CG), E = scc_end(&CG); I != E; ++I) {
    SCCs.emplace_back();
    SCC &SCC = SCCs.back();
    SCCCallees.emplace_back();
    for (const CallGraphNode *N : *I) {
      SCCIdx[N] = SCCs.size() - 1;
      auto &Callees = SCCCallees.back();
      for (const auto &KV : *N)
        Callees.insert(KV.second);

      Function *F = N->getFunction();
      if (F)
        SCC.Funcs.push_back(F);
    }
    for (Function *F : SCC.Funcs) {
      MachineFunction *MF = MMI->getMachineFunction(*F);
      if (!MF)
        continue;
      collectCandidates(*MF, Candidates, SCC.Candidates, GVCandidates);
    }
  }
  for (const auto &KV : enumerate(SCCCallees)) {
    SmallVector<SCC *> &Callees = SCCs[KV.index()].Callees;
    for (const CallGraphNode *Callee : KV.value()) {
      size_t CalleeSCCIdx = SCCIdx[Callee];
      if (CalleeSCCIdx != KV.index())
        Callees.push_back(&SCCs[CalleeSCCIdx]);
    }
  }
  DenseMap<const Function *, SCC *> FunctionSCCs;

  SCC *ExternalCallingSCC = &SCCs[SCCIdx[CG.getExternalCallingNode()]];
  for (SCC &Component : SCCs)
    for (const Function *F : Component.Funcs)
      FunctionSCCs[F] = &Component;

  LLVM_DEBUG({
    dbgs() << "Candidates:\n";
    for (SCC &Component : SCCs)
      for (const LocalCandidate &LC : Component.Candidates)
        dbgs() << "  " << LC << '\n';
    dbgs() << '\n';
  });

  return {std::move(SCCs), std::move(FunctionSCCs), ExternalCallingSCC, std::move(Candidates)};
}

// For each SCC, find all of the local options for DP allocation and score
// them relative to the function's entry frequency.
void MC6809DirectPageAlloc::collectCandidates(MachineFunction &MF, std::vector<std::unique_ptr<Candidate>> &Candidates, SmallVectorImpl<LocalCandidate> &LocalCandidates, DenseMap<GlobalVariable *, Candidate *> &GVCandidates) {
  auto &BFI = getAnalysis<BlockFrequencyInfoWrapperPass>(MF.getFunction()).getBFI();

  // In insertion order, not pointer order: candidates of equal benefit keep
  // the order they are collected in, which decides who gets the last bytes.
  MapVector<GlobalVariable *, float> GlobalBenefit;
  for (MachineBasicBlock &MBB : MF) {
    for (MachineInstr &MI : MBB) {
      for (const MachineOperand &MO : MI.operands()) {
        if (MI.mayLoadOrStore() && MO.isGlobal()) {
          const GlobalValue *GVal = MO.getGlobal();
          const GlobalObject *GO = GVal->getAliaseeObject();
          if (!GO)
            continue;
          const auto *GV = dyn_cast<GlobalVariable>(GO);
          if (!GV || GV->isDeclaration() || GV->getAlign().valueOrOne() != 1 || GV->hasSection() || GV->hasImplicitSection() || GV->getAddressSpace() == MC6809::AS_DirectPage)
            continue;

          // Generally moving an absolute reference to the direct page saves one
          // cycle and one byte.
          GlobalBenefit[const_cast<GlobalVariable *>(GV)] += 2 * getFreq(BFI, MBB);
        }
      }
    }
  }

  for (const auto &KV : GlobalBenefit) {
    GlobalVariable *GV = KV.first;
    auto It = GVCandidates.find(GV);
    if (It == GVCandidates.end()) {
      size_t Size = (GV->getParent()->getDataLayout().getTypeSizeInBits(GV->getValueType()) + 7) / 8;
      if (!Size)
        continue;
      Candidates.push_back(std::make_unique<Candidate>(Candidate{GV, Size}));
      It = GVCandidates.try_emplace(GV, Candidates.back().get()).first;
    }
    assert(It != GVCandidates.end());
    Candidate *Cand = It->second;
    float Benefit = KV.second;
    Benefit /= Cand->Size;
    LocalCandidates.push_back(LocalCandidate{Cand, Benefit});
  }

}

static bool isUndef(const Constant *C) {
  if (isa<UndefValue>(C))
    return true;
  if (!isa<ConstantAggregate>(C))
    return false;
  for (const auto *Operand : C->operand_values()) {
    if (!isUndef(cast<Constant>(Operand)))
      return false;
  }
  return true;
}

static bool isSuitableForNoInit(const GlobalVariable *GV) {
  const Constant *C = GV->getInitializer();

  // Must have an undef initializer.
  if (!isUndef(C))
    return false;

  // If the global has an explicit section specified, don't put it in BSS.
  if (GV->hasSection())
    return false;

  // Otherwise, put it in NoInit!
  return true;
}

// For each globally-callable entry point, trace the SCCs transitively callable
// from that entry, and assign each their relative frequency to the entry point.
// From these frequences, an ordered set of candidates is derived for each entry
// point.
std::vector<EntryGraph> MC6809DirectPageAlloc::buildEntryGraphs(Module &M, SCCGraph &SCCGraph) {
  std::vector<EntryGraph> EntryGraphs;
  for (SCC *Entry : SCCGraph.ExternalCallingSCC->Callees) {
    EntryGraphs.push_back(EntryGraph{Entry});
    EntryGraphs.back().IsINR = any_of(Entry->Funcs, [](Function *F) { return F->hasFnAttribute("interrupt-norecurse"); });
  }
  for (EntryGraph &EG : EntryGraphs) {
    LLVM_DEBUG({
      dbgs() << "Entry SCC\n";
      for (const Function *F : EG.Entry->Funcs)
        dbgs() << "  " << F->getName() << "\n";
      dbgs() << '\n';
    });

    DenseMap<const SCC *, float> EntryFreqs;
    EntryFreqs[EG.Entry] = 1;

    // Callers are traversed before callees.
    for (SCC *Component : ReversePostOrderTraversal<EntryGraph>(EG)) {
      // Keep track of the original entry frequency of the SCC. Recursive calls
      // within the SCC should increase the entry frequency, but this shouldn't
      // compound, so they're scaled to the original entry frequency, not the
      // increased one.
      float OldEntryFreq = EntryFreqs[Component];

      // This is the current entry frequency of the SCC, based on SCC callers
      // and recursive calls seen so far.
      float EntryFreq = OldEntryFreq;
      LLVM_DEBUG(dbgs() << "  SCC " << EntryFreq << "\n");

      // Find all calls within the SCC and propagate entry frequencies across
      // the edges.
      // In insertion order, so the entry frequencies are summed in the same
      // order every run.
      MapVector<const Function *, float> CalleeFreqs;
      for (Function *F : Component->Funcs) {
        LLVM_DEBUG(dbgs() << "    " << F->getName() << "\n");
        MachineFunction *MF = MMI->getMachineFunction(*F);
        if (!MF)
          continue;

        auto &BFI = getAnalysis<BlockFrequencyInfoWrapperPass>(*F).getBFI();
        for (MachineBasicBlock &MBB : *MF) {
          for (const MachineInstr &MI : MBB) {
            if (!MI.isCall())
              continue;
            for (const MachineOperand &MO : MI.operands()) {
              const Function *Callee = nullptr;
              if (MO.isGlobal())
                Callee = dyn_cast<Function>(MO.getGlobal());
              else if (MO.isSymbol())
                Callee = mc6809::getSymbolFunction(M, MO.getSymbolName());
              if (!Callee)
                continue;
              float Freq = getFreq(BFI, MBB);
              if (is_contained(Component->Funcs, Callee)) {
                LLVM_DEBUG(dbgs() << "      Recursively calls " << Callee->getName() << " " << Freq << '\n');
                // Recursive calls are another way to enter the given SCC, so
                // increase the Entry frequency. Don't compound the increases
                // though; it's not worth risking overflowing the entry counts,
                // especially since possible recursion paths may be accidental.
                EntryFreq += OldEntryFreq * Freq;
                LLVM_DEBUG(dbgs() << "    SCC freq += " << OldEntryFreq * Freq << '\n');
              }
              // Defer handling normal calls until after the loop; the final
              // entry frequency won't be known until afterwards.
              LLVM_DEBUG(dbgs() << "      Calls " << Callee->getName() << ' ' << Freq << '\n');
              CalleeFreqs[Callee] += Freq;
            }
          }
        }
      }
      // Now that recursion has been handled, the final entry frequency is known
      // for the component.

      // Apply the final entry frequency to the candidates.
      for (LocalCandidate &LC : Component->Candidates) {
        EntryCandidate EC{&LC, EntryFreq * LC.Benefit};
        if (LC.Cand->GV->hasInitializer() && !isSuitableForNoInit(LC.Cand->GV)) {
          // Pessimistically assume that initializing the global variable costs
          // takes a LDA #imm, STA zp, and that the entry function is only
          // called once.
          if (EC.Benefit < 9) {
            LLVM_DEBUG(dbgs() << "GV not worth initializing to DP; skipping: " << EC << '\n');
            continue;
          }
        }

        EG.Candidates.push_back(EC);
      }

      // Apply the final entry frequency to each outgoing call from the SCC and
      // propagate the resulting entry frequencies to callee SCCs.
      for (const auto &KV : CalleeFreqs) {
        float Freq = EntryFreq * KV.second;
        LLVM_DEBUG(dbgs() << "    " << KV.first->getName() << " += " << Freq << '\n');
        EntryFreqs[SCCGraph.FunctionSCCs[KV.first]] += Freq;
      }
    }

    stable_sort(EG.Candidates, [](const EntryCandidate &A, const EntryCandidate &B) { return A.Benefit > B.Benefit; });
    LLVM_DEBUG({
      dbgs() << "\n  Candidates:\n";
      for (EntryCandidate &Cand : EG.Candidates)
        dbgs() << "    " << Cand << '\n';
      dbgs() << '\n';
    });
  }
  return EntryGraphs;
}

bool MC6809DirectPageAlloc::assignDPs(SCCGraph &SCCGraph, std::vector<EntryGraph>::iterator Begin, std::vector<EntryGraph>::iterator End) {
  bool AssignedAny = false;
  for (auto I = Begin; I != End; ++I)
    AssignedAny |= assignDP(SCCGraph, *I);
  return AssignedAny;
}

bool MC6809DirectPageAlloc::assignDP(SCCGraph &SCCGraph, EntryGraph &EG) {
  // Advance to first unassigned candidate.
  for (;; ++EG.NextCand) {
    if (EG.NextCand == EG.Candidates.size())
      return false;
    EntryCandidate &EC = EG.Candidates[EG.NextCand];
    Candidate &Cand = *EC.LC->Cand;
    // Another entry path may have already assigned the candidate.
    if (Cand.AssignedSize == Cand.Size)
      continue;
    // If the candidate is too big to fit, no reason to start allocating bytes
    // to it.
    if (!Cand.AssignedSize && SCCGraph.GlobalDPSize + Cand.Size > ModuleDPAvail)
      continue;
    break;
  }
  EntryCandidate &EC = EG.Candidates[EG.NextCand];
  Candidate &Cand = *EC.LC->Cand;

  ++Cand.AssignedSize;

  LLVM_DEBUG(dbgs() << "Entry " << EG.Entry->Funcs.front()->getName() << ", " << Cand << '\n';);

  if (SCCGraph.GlobalDPSize + Cand.AssignedSize > ModuleDPAvail) {
    LLVM_DEBUG(dbgs() << "No longer fits; unassigning.\n");
    size_t NumToReassign = Cand.AssignedSize;
    Cand.AssignedSize = 0;
    bool AssignedAny = false;
    for (size_t I = 0; I < NumToReassign; ++I)
      AssignedAny |= assignDP(SCCGraph, EG);
    return AssignedAny;
  }

  if (Cand.AssignedSize == Cand.Size)
    SCCGraph.GlobalDPSize += Cand.Size;
  return true;
}

// We can't use machine block frequency due to a pass scheduling SNAFU, so
// approximate with the IR block frequencies.
static float getFreq(const BlockFrequencyInfo &BFI, MachineBasicBlock &MBB) {
  if (!MBB.getBasicBlock())
    return 1;
  return (float)BFI.getBlockFreq(MBB.getBasicBlock()).getFrequency() / (float)BFI.getEntryFreq().getFrequency();
}

char MC6809DirectPageAlloc::ID = 0;

INITIALIZE_PASS(MC6809DirectPageAlloc, DEBUG_TYPE, "Allocate direct page", false, false)

ModulePass *llvm::createMC6809DirectPageAllocPass() { return new MC6809DirectPageAlloc(); }
