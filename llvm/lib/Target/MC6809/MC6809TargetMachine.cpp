//===-- MC6809TargetMachine.cpp - Define TargetMachine for MC6809 ---------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the MC6809 specific subclass of TargetMachine.
//
//===----------------------------------------------------------------------===//

#include "MC6809TargetMachine.h"

#include "llvm/CodeGen/CodeGenTargetMachineImpl.h"
#include "llvm/CodeGen/GlobalISel/CSEInfo.h"
#include "llvm/CodeGen/GlobalISel/IRTranslator.h"
#include "llvm/CodeGen/GlobalISel/InstructionSelect.h"
#include "llvm/CodeGen/GlobalISel/Legalizer.h"
#include "llvm/CodeGen/GlobalISel/Localizer.h"
#include "llvm/CodeGen/GlobalISel/RegBankSelect.h"
#include "llvm/CodeGen/MachineBlockFrequencyInfo.h"
#include "llvm/CodeGen/Passes.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/IR/LegacyPassManager.h"
#include "llvm/IR/Module.h"
#include "llvm/InitializePasses.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/Passes/PassBuilder.h"
#include "llvm/Support/CodeGen.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Transforms/InstCombine/InstCombine.h"
#include "llvm/Transforms/Scalar/IndVarSimplify.h"
#include "llvm/Transforms/Utils.h"

#include "GISel/MC6809Combiner.h"
#include "MC6809.h"
#include "MC6809AlignedLocals.h"
#include "MC6809CallFrameHoist.h"
#include "MC6809CopyOpt.h"
#include "MC6809DirectPageAlloc.h"
#include "MC6809ExpandPseudos.h"
#include "MC6809FinalLowering.h"
#include "MC6809IncDecPhi.h"
#include "MC6809IndexIV.h"
#include "MC6809InsertCopies.h"
#include "MC6809Internalize.h"
#include "MC6809LateOptimization.h"
#include "MC6809LowerSelect.h"
#include "MC6809MachineFunctionInfo.h"
#include "MC6809MachineScheduler.h"
#include "MC6809NonReentrant.h"
#include "MC6809PostRAScavenging.h"
#include "MC6809PostRASpillOpt.h"
#include "MC6809PreCGPFreeze.h"
#include "MC6809SanitiseDebugInfo.h"
#include "MC6809ShiftRotateChain.h"
#include "MC6809StaticStackAlloc.h"
#include "MC6809TargetObjectFile.h"
#include "MC6809TargetTransformInfo.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

using namespace llvm;

cl::opt<bool> llvm::MC6809InlineCostByWidth("mc6809-inline-cost-by-width", cl::init(true), cl::Hidden, cl::desc("Charge the inliner for an instruction by the 16-bit words it works on, and for one that becomes a library call as a call"));
cl::opt<bool> llvm::MC6809LSRCostModel("mc6809-lsr-cost-model", cl::init(true), cl::Hidden, cl::desc("Weigh the loop strength reducer's solutions for the 6809's four 16-bit registers and its lack of a register-plus-word address"));
cl::opt<bool> llvm::MC6809LSRFormulaRegsFirst("mc6809-lsr-formula-regs-first", cl::init(true), cl::Hidden, cl::desc("Weigh a loop strength reduction formula rated alone as though the loop's registers were all in use"));

static cl::opt<bool> EnableIndexIV("mc6809-enable-index-iv", cl::init(true), cl::Hidden,
                                   cl::desc("Run the 8-bit index induction-variable rewrite in the IR "
                                            "loop pipeline"));

extern "C" LLVM_EXTERNAL_VISIBILITY void LLVMInitializeMC6809Target() {
  // Register the target.
  RegisterTargetMachine<MC6809TargetMachine> X(getTheMC6809Target());

  PassRegistry &PR = *PassRegistry::getPassRegistry();
  initializeGlobalISel(PR);
  initializeMC6809CombinerPass(PR);
  initializeMC6809CopyOptPass(PR);
  initializeMC6809DirectPageByteOperandsPass(PR);
  initializeMC6809SpillFlagsPass(PR);
  initializeMC6809BranchConditionValuesPass(PR);
  initializeMC6809CompareAfterStepPass(PR);
  initializeMC6809StepAfterAccessPass(PR);
  initializeMC6809CarryMasksPass(PR);
  initializeMC6809SplitLogicalBranchesPass(PR);
  initializeMC6809NarrowLogicPass(PR);
  initializeMC6809IndexToAccumulatorPass(PR);
  initializeMC6809FinalLoweringPass(PR);
  initializeMC6809CallFrameHoistPass(PR);
  initializeMC6809IncDecPhiPass(PR);
  initializeMC6809InsertCopiesPass(PR);
  initializeMC6809InternalizePass(PR);
  initializeMC6809LateOptimizationPass(PR);
  initializeMC6809LowerSelectPass(PR);
  initializeMC6809NonReentrantPass(PR);
  initializeMC6809PhantomCarryGuardPass(PR);
  initializeMC6809PostRAScavengingPass(PR);
  initializeMC6809ExpandPseudosPass(PR);
  initializeMC6809PostRASpillOptPass(PR);
  initializeMC6809PreCGPFreezePass(PR);
  initializeMC6809AlignedLocalsPass(PR);
  initializeMC6809SanitiseDebugInfoPass(PR);
  initializeMC6809ShiftRotateChainPass(PR);
  initializeMC6809DirectPageAllocPass(PR);
  initializeMC6809StaticStackAllocPass(PR);
  initializeMC6809FoldLongBranchPass(PR);
  initializeMC6809IndexCopyPass(PR);
  initializeMC6809StackCFIPass(PR);
  initializeMC6809FoldAddSub16Pass(PR);
  initializeMC6809FoldLoadIntoConsumerPass(PR);
  initializeMC6809PostIncExitUsesPass(PR);
  initializeMC6809SinkCarryProducersPass(PR);
  initializeMC6809FoldCallThroughMemPass(PR);
  initializeMC6809SinkCallArgsPass(PR);
  initializeMC6809AccumulatorHintsPass(PR);
  initializeMC6809FoldBankCrossPass(PR);
  initializeMC6809OneIndexRegisterPass(PR);
}

// MC6809 is big-endian (Motorola byte order).
// Address space 1 is the direct page ($0000-$00FF): 8-bit pointers,
// since the high byte is implicit in the DP register. Bug #178 user
// `__attribute__((directpage))` globals live here.
/// Processes a CPU name.
static StringRef getCPU(StringRef CPU) { return (CPU.empty() || CPU == "generic") ? "mc6809" : CPU; }

static Reloc::Model getEffectiveRelocModel(std::optional<Reloc::Model> RM) { return RM ? *RM : Reloc::Static; }

MC6809TargetMachine::MC6809TargetMachine(const Target &T, const Triple &TT, StringRef CPU, StringRef FS, const TargetOptions &Options, std::optional<Reloc::Model> RM, std::optional<CodeModel::Model> CM, CodeGenOptLevel OL, bool JIT)
    : CodeGenTargetMachineImpl(T, TT, getCPU(CPU), FS, Options, getEffectiveRelocModel(RM), getEffectiveCodeModel(CM, CodeModel::Small), OL), SubTarget(TT, getCPU(CPU).str(), FS.str(), *this) {
  this->TLOF = std::make_unique<MC6809TargetObjectFile>();

  initAsmInfo();

  setGlobalISel(true);
  // Prevents fallback to SelectionDAG by allowing direct aborts.
  setGlobalISelAbort(GlobalISelAbortMode::Enable);
}

const MC6809Subtarget *MC6809TargetMachine::getSubtargetImpl(const Function &F) const {
  Attribute CPUAttr = F.getFnAttribute("target-cpu");
  Attribute FSAttr = F.getFnAttribute("target-features");

  auto CPU = CPUAttr.isValid() ? CPUAttr.getValueAsString().str() : TargetCPU;
  auto FS = FSAttr.isValid() ? FSAttr.getValueAsString().str() : TargetFS;

  auto &I = SubtargetMap[CPU + FS];
  if (!I) {
    I = std::make_unique<MC6809Subtarget>(TargetTriple, CPU, FS, *this);
  }
  return I.get();
}

TargetTransformInfo MC6809TargetMachine::getTargetTransformInfo(const Function &F) const { return TargetTransformInfo(std::make_unique<MC6809TTIImpl>(this, F)); }

void MC6809TargetMachine::registerPassBuilderCallbacks(PassBuilder &PB) {
  PB.registerPipelineParsingCallback([](StringRef Name, LoopPassManager &PM, ArrayRef<PassBuilder::PipelineElement>) {
    if (Name == "mc6809-indexiv") {
      // Rewrite pointer arithmetic in loops to use 8-bit IV offsets.
      PM.addPass(MC6809IndexIV());
      return true;
    }
    return false;
  });

  PB.registerPipelineParsingCallback([](StringRef Name, ModulePassManager &PM, ArrayRef<PassBuilder::PipelineElement>) {
    if (Name == "mc6809-nonreentrant") {
      PM.addPass(MC6809NonReentrantPass());
      return true;
    }
    return false;
  });

  PB.registerFullLinkTimeOptimizationLastEPCallback([](ModulePassManager &MPM, OptimizationLevel Level) { MPM.addPass(MC6809NonReentrantPass()); });

  PB.registerLateLoopOptimizationsEPCallback([](LoopPassManager &PM, OptimizationLevel Level) {
    if (Level != OptimizationLevel::O0 && EnableIndexIV) {
      PM.addPass(MC6809IndexIV());

      // New induction variables may have been added.
      PM.addPass(IndVarSimplifyPass());
    }
  });
}

StringRef MC6809TargetMachine::getSectionPrefix(const GlobalObject *GO) const { return GO->getAddressSpace() == MC6809::AS_DirectPage ? ".dp" : ""; }

MachineFunctionInfo *MC6809TargetMachine::createMachineFunctionInfo(BumpPtrAllocator &Allocator, const Function &F, const TargetSubtargetInfo *STI) const {

  return MC6809FunctionInfo::create<MC6809FunctionInfo>(Allocator, F, static_cast<const MC6809Subtarget *>(STI));
}

//===----------------------------------------------------------------------===//
// Pass Pipeline Configuration
//===----------------------------------------------------------------------===//

namespace {
/// MC6809 Code Generator Pass Configuration Options.
class MC6809PassConfig : public TargetPassConfig {
public:
  MC6809PassConfig(MC6809TargetMachine &TM, PassManagerBase &PM) : TargetPassConfig(TM, PM) {
    // Every post-RA pseudo is expanded bottom-up (see MC6809ExpandPseudos),
    // including where the standard pipeline expands them.
    substitutePass(&ExpandPostRAPseudosID, &MC6809ExpandPseudosID);
  }

  MC6809TargetMachine &getMC6809TargetMachine() const { return getTM<MC6809TargetMachine>(); }

  void addIRPasses() override;
  bool addPreISel() override;
  bool addIRTranslator() override;
  void addPreLegalizeMachineIR() override;
  bool addLegalizeMachineIR() override;
  void addPreRegBankSelect() override;
  bool addRegBankSelect() override;
  void addPreGlobalInstructionSelect() override;
  bool addGlobalInstructionSelect() override;

  // Register pressure is too high around calls to work without detailed
  // scheduling.
  bool alwaysRequiresMachineScheduler() const override { return true; }

  void addMachineSSAOptimization() override;

  // Register pressure is too high to work without optimized register
  // allocation.
  void addPreRegAlloc() override;
  void addFastRegAlloc() override { addOptimizedRegAlloc(); }
  void addOptimizedRegAlloc() override;
  void addPostRewrite() override;

  void addPostRegAlloc() override;
  void addMachineLateOptimization() override;
  void addPreSched2() override;
  void addPreEmitPass() override;
  void addPreEmitPass2() override;

  std::unique_ptr<CSEConfigBase> getCSEConfig() const override;
};
} // namespace

TargetPassConfig *MC6809TargetMachine::createPassConfig(PassManagerBase &PM) { return new MC6809PassConfig(*this, PM); }

void MC6809PassConfig::addIRPasses() {
  // At every level: the frame is never realigned, so this is the only thing
  // that gives a local declared with an alignment the address it asked for.
  addPass(createMC6809AlignedLocalsPass());

  if (getOptLevel() != CodeGenOptLevel::None) {
    addPass(createMC6809NonReentrantPass());
    // Before anything looks at how a global is addressed: a variable given
    // the direct page here is selected for direct mode like one declared so.
    addPass(createMC6809DirectPageAllocPass());
  }

  // Bug #214 / Bug #217: LSR was previously force-disabled here
  // (commit d357062e38a9, bug #209 Os-lto leg) to dodge a byte-pair
  // miscompile in `sub i16 0, %iv` paired with `add i16 %base, %iv`.
  // The real fix retired the workaround:
  //
  //   * Bug #214 made the AccReg-clobber explicit on byte-arithmetic
  //     _Reg pseudos via TableGen Defs.
  //   * Bug #217 routed dst through ABc (B-half only) so the
  //     Defs declaration shrinks to `Defs += AB` — regalloc commits
  //     to B-half pre-RA, sees precise per-half pressure, and can
  //     absorb the clobber without the union-claim that broke
  //     non-LTO opt levels.
  //
  // Before the loop strength reducer chooses how a loop's count is stepped
  // and tested.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809SplitLogicalBranchesPass());

  // LSR runs at all opt levels.
  TargetPassConfig::addIRPasses();
  // Clean up after LSR in particular.
  if (getOptLevel() != CodeGenOptLevel::None) {
    addPass(createInstructionCombiningPass());
    // InstCombine rewrites a pointer stepped after its access as one stepped
    // before it, undoing what the loop strength reducer has just arranged.
    addPass(createMC6809StepAfterAccessPass());
    // And compares a count as it was before its step, which then wants the
    // count before and the count after in a register each.
    addPass(createMC6809CompareAfterStepPass());
    // Before CodeGenPrepare sinks a tested condition to its later uses.
    addPass(createMC6809BranchConditionValuesPass());
    // After every InstCombine: a select on an unsigned compare made a mask
    // from the carry, before CodeGenPrepare makes it a branch.
    addPass(createMC6809CarryMasksPass());
  }
  // Pre-freeze icmps that have multiple select users so CodeGenPrepare's
  // per-select freeze expansion does not introduce independent poison
  // resolutions (bug #136). Must be the last IR-level MC6809 pass so it
  // runs immediately before addCodeGenPrepare().
  addPass(createMC6809PreCGPFreezePass());
}

bool MC6809PassConfig::addPreISel() {
  // Logic on byte-sized values in bytes. After CodeGenPrepare and every
  // InstCombine: there an OR with a byte from a compare (`res |= -(a < b)`)
  // would become a select, which this target makes a branch.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809NarrowLogicPass());
  return false;
}

bool MC6809PassConfig::addIRTranslator() {
  addPass(new IRTranslatorLegacy(getOptLevel()));
  return false;
}

void MC6809PassConfig::addPreLegalizeMachineIR() {
  if (getOptLevel() != CodeGenOptLevel::None) {
    addPass(createMC6809Combiner());
    addPass(createMC6809IncDecPhiPass());
    addPass(createMC6809ShiftRotateChainPass());
  }
}

bool MC6809PassConfig::addLegalizeMachineIR() {
  // Nothing the legalizer may turn into a library call can be left inside
  // another call's argument setup.
  addPass(createMC6809CallFrameHoistPass());
  addPass(new LegalizerLegacy());
  addPass(createMC6809InternalizePass());
  return false;
}

void MC6809PassConfig::addPreRegBankSelect() {
  if (getOptLevel() != CodeGenOptLevel::None) {
    addPass(createMC6809Combiner());
    addPass(createMC6809PostIncExitUsesPass());
  }
  addPass(createMC6809LowerSelectPass());
}

bool MC6809PassConfig::addRegBankSelect() {
  addPass(new RegBankSelectLegacy());
  return false;
}

void MC6809PassConfig::addPreGlobalInstructionSelect() {
  // This pass helps reduce the live ranges of constants to within a basic
  // block, which can greatly improve machine scheduling, as they can now be
  // moved around to keep register pressure low.
  addPass(new LocalizerLegacy());
  // After the localizer, which may put constants between: a branch on an
  // add's carry tests C directly only with nothing between them.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809SinkCarryProducersPass());
}

bool MC6809PassConfig::addGlobalInstructionSelect() {
  addPass(new InstructionSelectLegacy());
  // Post-ISel cleanup (physreg pinning for the i32 test pseudos). Must run
  // before RA at all opt levels — see MC6809InsertCopies.cpp.
  addPass(createMC6809InsertCopiesPass());
  // Bug #156: drop dangling DBG_VALUE register operands (vregs with no
  // producer, e.g. clang's widened-i32 debug refs for i16 rsize_t locals).
  // Otherwise LiveVariables asserts at CodeGen/LiveVariables.cpp:159. Must
  // run before LiveVariables (which is scheduled in addOptimizedRegAlloc).
  addPass(createMC6809SanitiseDebugInfoPass());
  return false;
}

void MC6809PassConfig::addMachineSSAOptimization() {
  TargetPassConfig::addMachineSSAOptimization();
  // Bug #360: refold byte-decomposed i16 add/sub of an immediate back into
  // native ADDD/SUBD. Runs on selected SSA MIR (only at -O1+), after the
  // generic SSA opts and before register allocation.
  addPass(createMC6809FoldAddSub16Pass());
  // Fold a single-use load into the arithmetic, bitwise or compare pseudo
  // that consumes it (`addd sym` / `addb n,x` instead of load + register op),
  // exchanging the sources of a commutative op when the load feeds the tied
  // one. After the byte-chain refold so a recovered ADDD gets its memory
  // operand too.
  addPass(createMC6809FoldLoadIntoConsumerPass());
  // Fold an invariant function-pointer load into the indirect call that uses it
  // (jsr [n,r]), freeing the index register the pointer would otherwise occupy
  // across the call. Runs on selected SSA MIR before register allocation.
  addPass(createMC6809FoldCallThroughMemPass());
  // Fold an INDEX->ACCUM copy into the store/compare that consumes it, keeping
  // the value in an index register (stx/cmpx) instead of transferring it to D.
  addPass(createMC6809FoldBankCrossPass());
  // Compute each call's register arguments after its stack arguments are
  // stored, so the two do not compete for the accumulators.
  addPass(createMC6809SinkCallArgsPass());
  // Last: record which 16-bit values want D, once the passes above have
  // settled which instructions work on them.
  addPass(createMC6809AccumulatorHintsPass());
}

void MC6809PassConfig::addPreRegAlloc() {
  // Last before register allocation, at every level: where a function has
  // one index register, no instruction is left wanting two.
  addPass(createMC6809OneIndexRegisterPass());
}

void MC6809PassConfig::addOptimizedRegAlloc() {
  if (getOptLevel() != CodeGenOptLevel::None) {
    // Run the coalescer twice to coalesce RMW patterns revealed by the first
    // coalesce.
    insertPass(&llvm::TwoAddressInstructionPassID, &llvm::RegisterCoalescerID);

    // Re-run Live Intervals after coalescing to renumber the contained values.
    // This can allow constant rematerialization after aggressive coalescing.
    insertPass(&llvm::MachineSchedulerID, &llvm::LiveIntervalsID);
  }
  TargetPassConfig::addOptimizedRegAlloc();
}

void MC6809PassConfig::addPostRewrite() {
  // First of all, at every level: until this has run, a spill or reload
  // says nothing of the flags it sets.
  addPass(createMC6809SpillFlagsPass());
}

void MC6809PassConfig::addPostRegAlloc() {
  // Before the prologue is made, so that a U this moves to D is not saved.
  if (getOptLevel() != CodeGenOptLevel::None) {
    // A spilled byte of a direct-page register read where it is, so that
    // its slot is gone before the frame is laid out.
    addPass(createMC6809DirectPageByteOperandsPass());
    addPass(createMC6809IndexToAccumulatorPass());
  }
}

void MC6809PassConfig::addMachineLateOptimization() {
  TargetPassConfig::addMachineLateOptimization();
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809CopyOptPass());
}

void MC6809PassConfig::addPreSched2() {
  addPass(createMC6809PostRAScavengingPass());
  // Lower control flow pseudos.
  addPass(&FinalizeISelID);
  // Lower pseudos produced by control flow pseudos (bottom-up, as the
  // standard expansion slot is; see the constructor).
  addPass(createMC6809ExpandPseudosPass());
  addPass(createMC6809PostRAScavengingPass());

  // Eliminate redundant spill loads/stores from post-RA expansion.
  //
  // Pipeline-ordering note (bug #165 phase B1): if/when a post-RA
  // MachineScheduler is enabled here (deferred Phase D — see plan), it
  // MUST be added AFTER this SpillOpt pass, not before. SpillOpt is a
  // linear-scan slot-tracker (MC6809PostRASpillOpt.cpp:241-369) that
  // walks each MBB once and deletes redundant load/store pairs whose
  // slots can be proven equivalent — its analysis is invariant to
  // scheduler-induced reordering of *unrelated* loads/stores within the
  // block, but a scheduler running BEFORE it can interleave new
  // load/store pairs that defeat its slot-equivalence detection. Run
  // SpillOpt first (smaller / safer instruction stream), then schedule.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809PostRASpillOptPass());
}

void MC6809PassConfig::addPreEmitPass() {
  // Bug #387: resolve static-stack frame accesses to real globals. Runs after
  // PEI/ExpandPostRAPseudos have emitted the TI_STATIC_STACK target indices,
  // and before FinalLowering/BranchRelaxation see the final operands. A no-op
  // unless the "static-stack" feature marked some function's frame static.
  // NOT gated on opt level: the frame marking in PEI runs at -O0 too (the
  // "nonreentrant" attribute can come straight from the IR), and any emitted
  // target index MUST be resolved or MCInstLower faults on it.
  addPass(createMC6809StaticStackAllocPass());

  // MC6809FinalLowering (bug #149) MUST run BEFORE BranchRelaxation.
  // Several of its classes (Class 1 offset-relax, Class 4 dup-store,
  // Class 5 store-reload, Class 6 branch-over-branch, Class 7 LEA-
  // pointer-spill) DELETE or SHRINK MachineInstrs. If BranchRelaxation
  // runs first, its block-size accounting (via getInstSizeInBytes) is
  // computed against the pre-shrink layout; downstream shrinks then
  // make the actual emit positions differ from BranchRelaxation's
  // bookkeeping by the size of every elided MI.
  addPass(createMC6809FinalLoweringPass());

  // MC6809LateOptimization (simplifyAndZero, redundant compare-zero
  // elision) runs HERE — after FinalLowering, before BranchRelaxation — not
  // in addPreSched2. The compare-zero elision (Bug #360) drops a redundant
  // CMP/TST #0 by letting the conditional branch read the producer's flags
  // directly; that is only sound on the FINAL instruction stream. Run earlier
  // (before FinalLowering), the elision removes the CMP and FinalLowering's
  // store-reload / LEA-pointer-spill classes then delete the very load whose
  // flags the branch now depends on (e.g. strrchr's `ldy slot; cmpy #0; bne`
  // null-check reload), leaving the branch reading an adjacent LEAX's
  // hardware Z — a miscompile (Bug #360 follow-up). (LEAX's Z-clobber is now
  // modelled in the MIR — Bug #365 — but this ordering is still required:
  // FinalLowering deletes the reload the branch depends on regardless.)
  // Post-FinalLowering the producer immediately before the CMP is final, so
  // the guards reflect reality. Must precede BranchRelaxation so block-size
  // accounting sees the elided/tail-jumped instructions.
  addPass(createMC6809LateOptimizationPass());

  // Bug #357: TFRp is now an isCopyInstr copy (MC6809InstrInfo::isCopyInstrImpl).
  // Run MachineCopyPropagation HERE — after FinalLowering has materialised every
  // TFRp (the two earlier machine-cp runs precede COPY->TFR expansion and never
  // see a TFR), after LateOptimization's #360 compare-zero elision (which needs
  // producer->branch adjacency a surviving TFR would already have blocked), and
  // before BranchRelaxation so block-size accounting sees the removed copies.
  // UseCopyInstr=true makes it consult the target hook. TFR sets no flags, so
  // this never touches the phantom-carry chain.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMachineCopyPropagationPass(/*UseCopyInstr=*/true));

  // With the copies that are left settled, the ones between index registers
  // are made the quicker way on the 6809. Same size, so anywhere before the
  // branches are measured.
  if (getOptLevel() != CodeGenOptLevel::None)
    addPass(createMC6809IndexCopyPass());

  addPass(&BranchRelaxationPassID);
  // Fold the `b!cc ; lbra` pairs relaxation left into the long conditional
  // branches the 6809 has, and shrink long branches that reach.
  addPass(createMC6809FoldLongBranchPass());
  // Encoding-overflow safety nets that historically lived in a dedicated
  // post-pass (MC6809NoShortBranches, retired in commit 2bf4696c62d7) have
  // moved into MC6809AsmBackend::applyFixup — PCRel8 (was bug #58), Rel8
  // (was bug #122 _o8 truncation) and Rel5 (was bug #122 _o5 truncation)
  // all get range-checked there at MC fixup time.

  // Bug #302 follow-up: PHANTOM_CARRY invariant guard.  Runs last so it
  // sees the MIR every preceding pass produces.  Aborts with a clear
  // diagnostic if any PHANTOM_CARRY physreg leaks to an explicit operand,
  // or if any pass inserts a $c-clobbering MI between a carry-chain
  // producer and its consumer.  See MC6809PhantomCarryGuard.cpp.
  addPass(createMC6809PhantomCarryGuardPass());
}

void MC6809PassConfig::addPreEmitPass2() {
  // Last of all, once no pass will create, move or merge another instruction:
  // note how S moves in the body of a function whose CFA is S-relative, then
  // let CFIInstrInserter restate the CFA wherever the layout puts a block
  // after one that left it otherwise (after a return, say).  Both add only
  // CFI, which emits no code.
  addPass(createMC6809StackCFIPass());
  addPass(createCFIInstrInserterLegacy());
}

ScheduleDAGInstrs *MC6809TargetMachine::createMachineScheduler(MachineSchedContext *C) const {
  auto *DAG = new ScheduleDAGMILive(C, std::make_unique<MC6809SchedStrategy>(C));
  if (auto M = createMC6809CopiesBeforeTestedMutation())
    DAG->addMutation(std::move(M));
  return DAG;
}

namespace {

class MC6809CSEConfigFull : public CSEConfigFull {
public:
  virtual ~MC6809CSEConfigFull() = default;
  virtual bool shouldCSEOpc(unsigned Opc) override;
};
} // namespace

bool MC6809CSEConfigFull::shouldCSEOpc(unsigned Opc) {
  switch (Opc) {
  default:
    return CSEConfigFull::shouldCSEOpc(Opc);
  case MC6809::G_LSHRE:
  case MC6809::G_SHLE:
    return true;
  }
}

std::unique_ptr<CSEConfigBase> MC6809PassConfig::getCSEConfig() const {
  if (TM->getOptLevel() == CodeGenOptLevel::None)
    return std::make_unique<CSEConfigConstantOnly>();
  return std::make_unique<MC6809CSEConfigFull>();
}
