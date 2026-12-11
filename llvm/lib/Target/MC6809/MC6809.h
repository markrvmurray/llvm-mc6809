//===-- MC6809.h - Top-level interface for MC6809 representation ------*- C++
//-*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file contains the entry points for global functions defined in the LLVM
// MC6809 back-end.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809_H
#define LLVM_LIB_TARGET_MC6809_MC6809_H

#include "MCTargetDesc/MC6809MCTargetDesc.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/Pass.h"

namespace llvm {

class FunctionPass;
class GlobalVariable;
class MachineFunctionPass;
class InstructionSelector;
class PassRegistry;
class MC6809RegisterBankInfo;
class MC6809Subtarget;
class MC6809TargetMachine;

/// OS-9: does this global live in the per-process data area (reached from
/// U, copied and rebased by the CRT) rather than in the module body (read
/// PC-relatively)? Every writable object does; so does a constant that holds
/// or could hold a pointer -- its type has a pointer in it, or its
/// initialiser needs a relocation -- because a module is placed at run time
/// and the body cannot be patched. Code generation and section selection
/// both use this, so an object's access mode and placement agree.
bool isOS9DataAreaObject(const GlobalVariable *GV);

/// The access mode of a global on OS-9: MO_NO_FLAGS for an object in the
/// body (PC-relative), MO_OS9_DATA or MO_OS9_BSS for one in the data area
/// (U-relative). Agrees with the section selection through
/// isOS9DataAreaObject.
unsigned getOS9GlobalTargetFlags(const GlobalValue *GV);

InstructionSelector *createMC6809InstructionSelector(const MC6809TargetMachine &TM, MC6809Subtarget &, MC6809RegisterBankInfo &);

void initializeMC6809CombinerPass(PassRegistry &);
void initializeMC6809CopyOptPass(PassRegistry &);
void initializeMC6809DirectPageByteOperandsPass(PassRegistry &);
void initializeMC6809BranchConditionValuesPass(PassRegistry &);
void initializeMC6809CompareAfterStepPass(PassRegistry &);
void initializeMC6809StepAfterAccessPass(PassRegistry &);
void initializeMC6809CarryMasksPass(PassRegistry &);
void initializeMC6809SplitLogicalBranchesPass(PassRegistry &);
void initializeMC6809NarrowLogicPass(PassRegistry &);
void initializeMC6809IndexToAccumulatorPass(PassRegistry &);
void initializeMC6809SpillFlagsPass(PassRegistry &);
void initializeMC6809FinalLoweringPass(PassRegistry &);
void initializeMC6809IncDecPhiPass(PassRegistry &);
void initializeMC6809CallFrameHoistPass(PassRegistry &);
void initializeMC6809IndexIVPass(PassRegistry &);
void initializeMC6809InsertCopiesPass(PassRegistry &);
void initializeMC6809InternalizePass(PassRegistry &);
void initializeMC6809LateOptimizationPass(PassRegistry &);
void initializeMC6809LowerSelectPass(PassRegistry &);
void initializeMC6809NonReentrantPass(PassRegistry &);
void initializeMC6809PreCGPFreezePass(PassRegistry &);
void initializeMC6809AlignedLocalsPass(PassRegistry &);
void initializeMC6809PostRAScavengingPass(PassRegistry &);
void initializeMC6809ExpandPseudosPass(PassRegistry &);
void initializeMC6809SanitiseDebugInfoPass(PassRegistry &);
void initializeMC6809ShiftRotateChainPass(PassRegistry &);
void initializeMC6809DirectPageAllocPass(PassRegistry &);
void initializeMC6809PhantomCarryGuardPass(PassRegistry &);
void initializeMC6809FoldAddSub16Pass(PassRegistry &);
void initializeMC6809FoldLoadIntoConsumerPass(PassRegistry &);
void initializeMC6809PostIncExitUsesPass(PassRegistry &);
void initializeMC6809SinkCarryProducersPass(PassRegistry &);
void initializeMC6809FoldCallThroughMemPass(PassRegistry &);
void initializeMC6809SinkCallArgsPass(PassRegistry &);
void initializeMC6809AccumulatorHintsPass(PassRegistry &);
void initializeMC6809FoldBankCrossPass(PassRegistry &);
void initializeMC6809OneIndexRegisterPass(PassRegistry &);
void initializeMC6809StaticStackAllocPass(PassRegistry &);
void initializeMC6809FoldLongBranchPass(PassRegistry &);
void initializeMC6809IndexCopyPass(PassRegistry &);
void initializeMC6809StackCFIPass(PassRegistry &);

FunctionPass *createMC6809PhantomCarryGuardPass();
MachineFunctionPass *createMC6809FoldAddSub16Pass();
MachineFunctionPass *createMC6809IndexToAccumulatorPass();
MachineFunctionPass *createMC6809SpillFlagsPass();
MachineFunctionPass *createMC6809DirectPageByteOperandsPass();
FunctionPass *createMC6809BranchConditionValuesPass();
FunctionPass *createMC6809CompareAfterStepPass();
FunctionPass *createMC6809StepAfterAccessPass();
FunctionPass *createMC6809CarryMasksPass();
FunctionPass *createMC6809SplitLogicalBranchesPass();
FunctionPass *createMC6809NarrowLogicPass();
MachineFunctionPass *createMC6809FoldLoadIntoConsumerPass();
MachineFunctionPass *createMC6809PostIncExitUsesPass();
MachineFunctionPass *createMC6809SinkCarryProducersPass();
MachineFunctionPass *createMC6809FoldCallThroughMemPass();
MachineFunctionPass *createMC6809SinkCallArgsPass();
MachineFunctionPass *createMC6809AccumulatorHintsPass();
MachineFunctionPass *createMC6809FoldBankCrossPass();
MachineFunctionPass *createMC6809OneIndexRegisterPass();
MachineFunctionPass *createMC6809FoldLongBranchPass();
MachineFunctionPass *createMC6809IndexCopyPass();
MachineFunctionPass *createMC6809StackCFIPass();

// Enums corresponding to MC6809 condition codes
namespace MC6809CC {
// The CondCode constants map directly to the 4-bit encoding of the
// condition field for branch instructions.
enum CondCode { // Meaning
  RA,           // 0 Always (unconditional)
  INVALID,
  RN = INVALID, // 1 Never (unconditional)
  HI,           // 2 Unsigned higher
  LS,           // 3 Unsigned lower or same
  CC,           // 4 Carry clear
  HS = CC,      // 4 Unsigned higher or same
  CS,           // 5 Carry set
  LO = CS,      // 5 Unsigned lower
  NE,           // 6 Not equal
  EQ,           // 7 Equal
  VC,           // 8 No overflow
  VS,           // 9 Overflow
  PL,           // 10 Plus, positive or zero
  MI,           // 11 Minus, negative
  GE,           // 12 Greater than or equal
  LT,           // 13 Less than
  GT,           // 14 Greater than
  LE,           // 15 Less than or equal
};

inline static const char *getCCString(CondCode CC) {
  switch (CC) {
  case RA:
    return "ra";
  case RN:
    return "rn";
  case HI:
    return "hi";
  case LS:
    return "ls";
  case HS:
    return "hs";
  case LO:
    return "lo";
  case NE:
    return "ne";
  case EQ:
    return "eq";
  case VC:
    return "vc";
  case VS:
    return "vs";
  case PL:
    return "pl";
  case MI:
    return "mi";
  case GE:
    return "ge";
  case LT:
    return "lt";
  case GT:
    return "gt";
  case LE:
    return "le";
  }
}

inline static CondCode getOppositeCondition(CondCode CC) {
  switch (CC) {
  case EQ:
    return NE;
  case NE:
    return EQ;
  case HS:
    return LO;
  case LO:
    return HS;
  case MI:
    return PL;
  case PL:
    return MI;
  case VS:
    return VC;
  case VC:
    return VS;
  case HI:
    return LS;
  case LS:
    return HI;
  case GE:
    return LT;
  case LT:
    return GE;
  case GT:
    return LE;
  case LE:
    return GT;
  case RA:
    return RN;
  case RN:
    return RA;
  }
}

/// Bug #206: condition codes that don't actually read $c at runtime.
/// Used by the Bbc/Bbc_NoC and LBlbc/LBlbc_NoC variant pickers — the
/// _NoC variants declare a tighter `Uses = [N, Z, V]` so the verifier
/// doesn't false-positive on TST + branch pairs (TST sets N/Z/V and
/// hardware-preserves C; the canonical Bbc/LBlbc declares the union
/// `[N, Z, V, C]` per design).
inline static bool doesNotReadCarry(int64_t CC) {
  switch (CC) {
  case EQ:
  case NE:
  case VC:
  case VS:
  case PL:
  case MI:
  case GE:
  case LT:
  case GT:
  case LE:
  case RA:
  case INVALID: // RN aliases INVALID
    return true;
  default: // HS/CC, LO/CS, HI, LS — these consume C
    return false;
  }
}

/// Bug #271 cat-1 residual: condition codes that consume ONLY $c at
/// runtime. Used by the Bbc/Bbc_OnlyC and LBlbc/LBlbc_OnlyC variant
/// pickers — the _OnlyC variants declare a tighter `Uses = [C]` so
/// the verifier doesn't false-positive on (CarrySetter + Store +
/// branch) sequences where the Store sets $nz/$v as hardware side-
/// effect but the carry-setter has long ago published $c. Pattern
/// from c8rtomb / strftime / xdr at -Og.
inline static bool doesOnlyReadCarry(int64_t CC) {
  switch (CC) {
  case HS:
  case LO: // CC/CS aliases — only C
    return true;
  default:
    return false;
  }
}

/// The arithmetic flags, as a set.
enum Flags : unsigned { FlagC = 1, FlagV = 2, FlagZ = 4, FlagN = 8, FlagsNZV = FlagN | FlagZ | FlagV, FlagsAll = FlagsNZV | FlagC };

/// The flags a condition tests. A branch may list more among its operands
/// than its condition tests (`bmi` lists Z and V beside N), so this, not the
/// operand list, says what the flags must hold for the branch to go the
/// right way.
inline static unsigned flagsTested(int64_t CC) {
  switch (CC) {
  case HI:
  case LS:
    return FlagC | FlagZ;
  case HS:
  case LO:
    return FlagC;
  case NE:
  case EQ:
    return FlagZ;
  case VC:
  case VS:
    return FlagV;
  case PL:
  case MI:
    return FlagN;
  case GE:
  case LT:
    return FlagN | FlagV;
  case GT:
  case LE:
    return FlagN | FlagZ | FlagV;
  default: // RA, RN
    return 0;
  }
}

/// Condition codes that consume only Z at runtime (EQ, NE): a Z-only
/// producer such as LEAX/LEAY is a complete flag source for them.
inline static bool doesOnlyReadZero(int64_t CC) { return CC == EQ || CC == NE; }

/// getSwappedCondition - assume the flags are set by MI(a,b), return
/// the condition code if we modify the instructions such that flags are
/// set by MI(b,a).
inline static MC6809CC::CondCode getSwappedCondition(MC6809CC::CondCode CC) {
  switch (CC) {
  default:
    return MC6809CC::RA;
  case MC6809CC::EQ:
    return MC6809CC::EQ;
  case MC6809CC::NE:
    return MC6809CC::NE;
  case MC6809CC::HS:
    return MC6809CC::LS;
  case MC6809CC::LO:
    return MC6809CC::HI;
  case MC6809CC::HI:
    return MC6809CC::LO;
  case MC6809CC::LS:
    return MC6809CC::HS;
  case MC6809CC::GE:
    return MC6809CC::LE;
  case MC6809CC::LT:
    return MC6809CC::GT;
  case MC6809CC::GT:
    return MC6809CC::LT;
  case MC6809CC::LE:
    return MC6809CC::GE;
  }
}
} // end namespace MC6809CC

// The behind-by-one property of the std::reverse_iterator adaptor applied by
// reverse() does not properly handle instruction erasures. This range construct
// converts the forward iterators to native reverse iterators that are not
// behind-by-one and therefore handle erasures correctly when combined with
// make_early_inc_range().
inline auto mbbReverse(MachineBasicBlock::iterator Begin, MachineBasicBlock::iterator End) { return make_range(MachineBasicBlock::reverse_iterator(End), MachineBasicBlock::reverse_iterator(Begin)); }
template <typename ContainerTy> inline auto mbbReverse(ContainerTy &&C) { return mbbReverse(C.begin(), C.end()); }

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809_H
