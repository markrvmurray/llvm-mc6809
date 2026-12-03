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
/// A program that has direct-page bytes to spare can say so (-dp-avail, from
/// the driver's -mlto-dp), and this pass spends them on the global variables
/// that gain most: an access in direct mode is two bytes and four cycles,
/// against three and five extended, more than that PC-relative, and more
/// again through the data pointer on OS-9.
///
/// It runs on the IR, before instruction selection, and does one thing to a
/// variable it chooses: moves it to the direct-page address space, which is
/// what __attribute__((directpage)) does. Everything after that is the path
/// such a variable already takes: its section, its initialisation at start-up
/// and its addressing on each target.
///
/// A variable is only taken if that path serves all of its uses well; see
/// isEligible. The bytes are shared out between the program's entry points
/// by how often, on a static estimate, each one's code reaches each variable.
///
//===----------------------------------------------------------------------===//

#include "MC6809DirectPageAlloc.h"

#include "MC6809.h"
#include "MC6809CallGraphUtils.h"
#include "MC6809Subtarget.h"
#include "MC6809TargetMachine.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/ADT/MapVector.h"
#include "llvm/ADT/PostOrderIterator.h"
#include "llvm/ADT/SCCIterator.h"
#include "llvm/ADT/SetVector.h"
#include "llvm/Analysis/BlockFrequencyInfo.h"
#include "llvm/Analysis/CallGraph.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/IR/GlobalVariable.h"
#include "llvm/IR/Instructions.h"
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
                                   "the compiler to place global variables in"),
                          cl::value_desc("bytes"));

// A global variable that could live in the direct page.
//
// Only globals are candidates. The llvm-mos pass this grew from also offered
// a function's stack slots, to be kept in fixed direct-page bytes. That is
// the static stack's work here (MC6809StaticStackAlloc): it has the proof
// that a function cannot be active twice, without which a fixed slot is
// wrong, and the code that addresses the slots, and it can place them in the
// direct page itself.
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
  const MC6809TargetMachine *TM = nullptr;
  unsigned ModuleDPAvail = 0;
  DenseMap<const GlobalVariable *, bool> Eligibility;

  bool isEligible(const GlobalVariable &GV);
  bool computeEligibility(const GlobalVariable &GV) const;
  SCCGraph buildSCCGraph(Module &M);

  void collectCandidates(Function &F, std::vector<std::unique_ptr<Candidate>> &Candidates, SmallVectorImpl<LocalCandidate> &LocalCandidates, DenseMap<GlobalVariable *, Candidate *> &GVCandidates);

  std::vector<EntryGraph> buildEntryGraphs(Module &M, SCCGraph &SCCGraph);
  bool assignDPs(SCCGraph &SCCGraph, std::vector<EntryGraph>::iterator Begin, std::vector<EntryGraph>::iterator End);
  bool assignDP(SCCGraph &SCCGraph, EntryGraph &EG);
};
} // namespace

void MC6809DirectPageAlloc::getAnalysisUsage(AnalysisUsage &AU) const {
  AU.setPreservesCFG();
  AU.addRequired<TargetPassConfig>();
  AU.addRequired<BlockFrequencyInfoWrapperPass>();
  AU.addRequired<CallGraphWrapperPass>();
}

static float getFreq(const BlockFrequencyInfo &BFI, const BasicBlock &BB);

// Whether the direct page would serve every use of GV well.
//
// The variable must be this module's alone to move: defined here, with local
// linkage, so that nothing outside can hold its address or expect it
// elsewhere. Under LTO that is most of a program's variables; in a single
// translation unit it is the static ones, which is the rule the directpage
// attribute has. It must be writable data, in no section of its author's
// choosing.
//
// And it must be one the code generator reaches in direct mode: read and
// written whole, as a byte, a word or a pointer, or as 32 bits where every
// function touching it is compiled for the 6309, which has the instructions.
// Anything else -- an address taken or passed, an element or a field at an
// offset, half of a 32-bit value on the 6809 -- has its address built at run
// time from the direct page's base, and is better left where it is.
bool MC6809DirectPageAlloc::computeEligibility(const GlobalVariable &GV) const {
  if (GV.isDeclaration() || !GV.hasLocalLinkage() || GV.isConstant() || GV.isThreadLocal())
    return false;
  if (GV.hasSection() || GV.hasImplicitSection() || GV.getAddressSpace() != 0 || GV.getAlign().valueOrOne() != 1)
    return false;

  Type *Ty = GV.getValueType();
  bool Needs6309 = false;
  if (Ty->isIntegerTy(32))
    Needs6309 = true;
  else if (!Ty->isIntegerTy(8) && !Ty->isIntegerTy(16) && !(Ty->isPointerTy() && Ty->getPointerAddressSpace() == 0))
    return false;

  if (GV.use_empty())
    return false;
  for (const Use &U : GV.uses()) {
    const Instruction *I;
    if (const auto *LI = dyn_cast<LoadInst>(U.getUser())) {
      if (LI->getType() != Ty || LI->isAtomic())
        return false;
      I = LI;
    } else if (const auto *SI = dyn_cast<StoreInst>(U.getUser())) {
      if (U.getOperandNo() != StoreInst::getPointerOperandIndex() || SI->getValueOperand()->getType() != Ty || SI->isAtomic())
        return false;
      I = SI;
    } else {
      return false;
    }
    if (Needs6309 && !TM->getSubtarget<MC6809Subtarget>(*I->getFunction()).has6309())
      return false;
  }
  return true;
}

bool MC6809DirectPageAlloc::isEligible(const GlobalVariable &GV) {
  auto It = Eligibility.find(&GV);
  if (It == Eligibility.end())
    It = Eligibility.try_emplace(&GV, computeEligibility(GV)).first;
  return It->second;
}

// Move GV to the direct-page address space, with its loads and stores. They
// are its only uses (isEligible), so nothing is left holding the old pointer.
static void moveToDirectPage(GlobalVariable &GV) {
  Module &M = *GV.getParent();
  SmallVector<Instruction *, 8> Users;
  for (User *U : GV.users())
    Users.push_back(cast<Instruction>(U));

  // The uses cannot simply be pointed at GV in its new type: each one is
  // linked into GV's use list, and that list has to stay consistent while the
  // type changes. So they are parked on a stand-in first.
  auto *StandIn = new GlobalVariable(M, GV.getValueType(), /*isConstant=*/false, GlobalValue::ExternalLinkage, /*Initializer=*/nullptr);
  GV.replaceAllUsesWith(StandIn);
  GV.mutateType(PointerType::get(M.getContext(), MC6809::AS_DirectPage));
  for (Instruction *I : Users)
    I->replaceUsesOfWith(StandIn, &GV);
  StandIn->eraseFromParent();
}

bool MC6809DirectPageAlloc::runOnModule(Module &M) {
  if (!DPAvail)
    return false;

  TM = &getAnalysis<TargetPassConfig>().getTM<MC6809TargetMachine>();
  Eligibility.clear();

  // What the program has already put in the direct page comes out of the
  // bytes on offer.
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
    moveToDirectPage(*Cand->GV);
    LLVM_DEBUG(dbgs() << "  " << *Cand->GV << '\n');
  }

  return Changed;
}

// Contract the call graph into its strongly-connect components, then build a
// SCC DAG out of the results.
SCCGraph MC6809DirectPageAlloc::buildSCCGraph(Module &M) {
  auto &CG = getAnalysis<CallGraphWrapperPass>().getCallGraph();

  // Calls the code generator will add (library routines for arithmetic) are
  // not in the IR and so not in this graph. They touch no variable of the
  // program's, so the estimate loses nothing by it.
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
    for (Function *F : SCC.Funcs)
      if (!F->isDeclaration())
        collectCandidates(*F, Candidates, SCC.Candidates, GVCandidates);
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

// Find the variables this function could have in the direct page, and score
// each by how often the function reaches it, relative to its own entry.
//
// Every access counts the same: what direct mode saves over the mode it
// replaces differs between targets, but not between one variable and another
// on the same target, and it is always something. The score is per byte, so
// that a byte and a word reached equally often rank by what they cost.
void MC6809DirectPageAlloc::collectCandidates(Function &F, std::vector<std::unique_ptr<Candidate>> &Candidates, SmallVectorImpl<LocalCandidate> &LocalCandidates, DenseMap<GlobalVariable *, Candidate *> &GVCandidates) {
  auto &BFI = getAnalysis<BlockFrequencyInfoWrapperPass>(F).getBFI();

  // In insertion order, not pointer order: candidates of equal benefit keep
  // the order they are collected in, which decides who gets the last bytes.
  MapVector<GlobalVariable *, float> GlobalBenefit;
  for (BasicBlock &BB : F) {
    for (Instruction &I : BB) {
      Value *Ptr;
      if (auto *LI = dyn_cast<LoadInst>(&I))
        Ptr = LI->getPointerOperand();
      else if (auto *SI = dyn_cast<StoreInst>(&I))
        Ptr = SI->getPointerOperand();
      else
        continue;
      auto *GV = dyn_cast<GlobalVariable>(Ptr);
      if (GV && isEligible(*GV))
        GlobalBenefit[GV] += getFreq(BFI, BB);
    }
  }

  for (const auto &KV : GlobalBenefit) {
    GlobalVariable *GV = KV.first;
    auto It = GVCandidates.find(GV);
    if (It == GVCandidates.end()) {
      size_t Size = F.getDataLayout().getTypeStoreSize(GV->getValueType());
      Candidates.push_back(std::make_unique<Candidate>(Candidate{GV, Size}));
      It = GVCandidates.try_emplace(GV, Candidates.back().get()).first;
    }
    Candidate *Cand = It->second;
    LocalCandidates.push_back(LocalCandidate{Cand, KV.second / Cand->Size});
  }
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
        if (F->isDeclaration())
          continue;

        auto &BFI = getAnalysis<BlockFrequencyInfoWrapperPass>(*F).getBFI();
        for (BasicBlock &BB : *F) {
          for (const Instruction &I : BB) {
            // A call through a pointer goes by way of the graph's external
            // node, which every entry point already hangs from.
            const auto *CB = dyn_cast<CallBase>(&I);
            const Function *Callee = CB ? CB->getCalledFunction() : nullptr;
            if (!Callee || Callee->isIntrinsic())
            continue;
            float Freq = getFreq(BFI, BB);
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
      // Now that recursion has been handled, the final entry frequency is known
      // for the component.

      // Apply the final entry frequency to the candidates.
      for (LocalCandidate &LC : Component->Candidates) {
        EG.Candidates.push_back(EntryCandidate{&LC, EntryFreq * LC.Benefit});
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

// How often a block runs for each time its function is entered: a static
// estimate from the shape of the code.
static float getFreq(const BlockFrequencyInfo &BFI, const BasicBlock &BB) {
  return (float)BFI.getBlockFreq(&BB).getFrequency() / (float)BFI.getEntryFreq().getFrequency();
}

char MC6809DirectPageAlloc::ID = 0;

INITIALIZE_PASS(MC6809DirectPageAlloc, DEBUG_TYPE, "Allocate direct page", false, false)

ModulePass *llvm::createMC6809DirectPageAllocPass() { return new MC6809DirectPageAlloc(); }
