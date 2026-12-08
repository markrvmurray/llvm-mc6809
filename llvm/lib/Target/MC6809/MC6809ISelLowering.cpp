//===-- MC6809ISelLowering.cpp - MC6809 DAG Lowering Implementation -------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file defines the interfaces that MC6809 uses to lower LLVM code into a
// selection DAG.
//
//===----------------------------------------------------------------------===//

#include "MC6809ISelLowering.h"
#include "GISel/MC6809CallLowering.h"

#include "llvm/ADT/StringSwitch.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/LivePhysRegs.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/SelectionDAG.h"
#include "llvm/CodeGen/TargetLoweringObjectFileImpl.h"
#include "llvm/IR/DerivedTypes.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/Module.h"
#include "llvm/Support/ErrorHandling.h"

#include "MC6809.h"
#include "MC6809InstrBuilder.h"
#include "MC6809InstrInfo.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MC6809TargetMachine.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

using namespace llvm;

#define DEBUG_TYPE "mc6809-isellowering"

MC6809TargetLowering::MC6809TargetLowering(const MC6809TargetMachine &TM, const MC6809Subtarget &STI) : TargetLowering(TM, STI) {
  // i1 values share the byte allocation pool with i8.  Bit 0 of the
  // byte carries the boolean value (which is also what the hardware
  // sees — AND[A|B] #1, ADCB #0, etc.).
  addRegisterClass(MVT::i1, &MC6809::ACC8RegClass);
  addRegisterClass(MVT::i8, &MC6809::ACC8RegClass);
  addRegisterClass(MVT::i16, &MC6809::ACC16RegClass);
  if (STI.has6309())
    addRegisterClass(MVT::i32, &MC6809::ACC32RegClass);
  computeRegisterProperties(STI.getRegisterInfo());

  // Libcall name overrides (memset -> __memset, divrem names) are now
  // declared in RuntimeLibcalls.td under MC6809SystemLibrary.

  // Used in legalizer (etc.) to refer to the stack pointer.
  setStackPointerRegisterToSaveRestore(MC6809::SS);

  setMaximumJumpTableSize(std::min(256u, getMaximumJumpTableSize()));

  // The indexed post-increment and pre-decrement modes (`,x+` `,x++` `,-x`
  // `,--x`) are what the selector fuses a `p += size` into
  // (tryFusePostModify). Telling the loop strength reducer they are legal
  // makes it express a loop's other uses of the pointer through the
  // advanced value, so a `while (*p) p++` loop keeps one pointer with its
  // step folded into the access. (Instruction selection is GlobalISel;
  // these actions only inform TargetTransformInfo.)
  for (MVT VT : {MVT::i8, MVT::i16}) {
    setIndexedLoadAction(ISD::POST_INC, VT, Legal);
    setIndexedStoreAction(ISD::POST_INC, VT, Legal);
    setIndexedLoadAction(ISD::PRE_DEC, VT, Legal);
    setIndexedStoreAction(ISD::PRE_DEC, VT, Legal);
  }
}

bool MC6809TargetLowering::mayBeEmittedAsTailCall(const CallInst *CI) const { return MC6809CallLowering::shouldCopyReturnFor(*CI); }

MVT MC6809TargetLowering::getRegisterTypeForCallingConv(LLVMContext &Context, CallingConv::ID CC, EVT VT, const ISD::ArgFlagsTy &Flags) const {
  if (Flags.isPointer())
    return Flags.getPointerAddrSpace() == MC6809::AS_DirectPage ? MVT::i8 : MVT::i16;
  return TargetLowering::getRegisterTypeForCallingConv(Context, CC, VT, Flags);
}

unsigned MC6809TargetLowering::getNumRegistersForCallingConv(LLVMContext &Context, CallingConv::ID CC, EVT VT, const ISD::ArgFlagsTy &Flags) const {
  if (Flags.isPointer())
    return 1;
  return TargetLowering::getNumRegistersForCallingConv(Context, CC, VT, Flags);
}

unsigned MC6809TargetLowering::getNumRegistersForInlineAsm(LLVMContext &Context, EVT VT) const {
  if (VT == MVT::i16)
    return 1;
  return TargetLowering::getNumRegistersForInlineAsm(Context, VT);
}

TargetLowering::ConstraintType MC6809TargetLowering::getConstraintType(StringRef Constraint) const {
  if (Constraint.size() == 1) {
    switch (Constraint[0]) {
    default:
      break;
    case 'x':
    case 'y':
    case 'A':
    case 'B':
    case 'c':
    case 'v':
      return C_Register;
    case 'a':
    case 'd':
    case 'q':
      return C_RegisterClass;
    }
  }
  return TargetLowering::getConstraintType(Constraint);
}

std::pair<unsigned, const TargetRegisterClass *> MC6809TargetLowering::getRegForInlineAsmConstraint(const TargetRegisterInfo *TRI, StringRef Constraint, MVT VT) const {
  if (Constraint.size() == 1) {
    switch (Constraint[0]) {
    default:
      break;
    case 'r':
      // gcc6809: 'r' = GENERAL_REGS = G_REGS (D,X,Y,U,S,PC + A,B).
      // Map to the widest allocatable hardware class for the size.
      if (VT == MVT::i16)
        return std::make_pair(0U, &MC6809::INDEX16RegClass);
      return std::make_pair(0U, &MC6809::ACC8RegClass);
    case 'q':
      // gcc6809: 'q' = Q_REGS (A, B — 8-bit byte registers).
      return std::make_pair(0U, &MC6809::ACC8RegClass);
    case 'd':
      // gcc6809: 'd' = D_REGS (D register — 16-bit accumulator).
      return std::make_pair(MC6809::AD, &MC6809::ADcRegClass);
    case 'a':
      // gcc6809: 'a' = A_REGS (X,Y,U,S,PC — 16-bit address registers).
      return std::make_pair(0U, &MC6809::INDEX16RegClass);
    case 'x':
      // gcc6809: 'x' maps to I_REGS. We keep it as X register for
      // compatibility with existing MC6809 inline asm.
      return std::make_pair(MC6809::IX, &MC6809::IXcRegClass);
    case 'y':
      return std::make_pair(MC6809::IY, &MC6809::IYcRegClass);
    case 'A':
      // gcc6809: 'A' = ACC_A_REGS (A register only).
      return std::make_pair(MC6809::AA, &MC6809::AAcRegClass);
    case 'B':
      // gcc6809: 'B' = ACC_B_REGS (B register only).
      return std::make_pair(MC6809::AB, &MC6809::ABcRegClass);
    case 'c':
      // Carry flag (CC.C) — lets inline asm capture/set the carry, e.g. the
      // OS-9 syscall error convention after SWI2.  An output flag is
      // materialised into a byte at its consumer (the G_ZEXT phantom-carry
      // intercept in the selector); an input byte's LSB is materialised back
      // into the flag by copyPhysReg.
      return std::make_pair(MC6809::C, &MC6809::CARRYRegClass);
    case 'v':
      // Overflow flag (CC.V) — the overflow analogue of 'c'.
      return std::make_pair(MC6809::V, &MC6809::OVFLAGRegClass);
    }
  }
  // `{e}` and `{f}` are ambiguous: the 6309 accumulator halves are written
  // `e` and `f`, and the condition-code bits E (entire) and F (FIRQ mask) are
  // *named* E and F, which the generic lookup matches case-insensitively.  It
  // resolved them to the flag bits, so an asm clobbering the accumulator half
  // silently clobbered a flag instead.  clang offers these names for the
  // accumulators, so that is what they mean here.
  if (Constraint == "{e}")
    return std::make_pair(MC6809::AE, &MC6809::AEcRegClass);
  if (Constraint == "{f}")
    return std::make_pair(MC6809::AF, &MC6809::AFcRegClass);

  return TargetLowering::getRegForInlineAsmConstraint(TRI, Constraint, VT);
}

static bool is8BitIndex(Type *Ty) {
  if (!Ty)
    return false;
  return Ty == Type::getInt8Ty(Ty->getContext());
}

bool MC6809TargetLowering::isLegalAddressingMode(const DataLayout &DL, const AddrMode &AM, Type *Ty, unsigned AddrSpace, Instruction *I) const {
  // Legal means one 6809 addressing mode with no separate address
  // computation and no register beyond the ones named:
  //   register + offset        `n,r`      any 16-bit offset
  //   register + byte index    `b,r`      the accumulator-offset mode with a
  //                                       (sign-extended) byte in A or B
  //   symbol + offset          `sym+n`    extended (or direct page)
  // A register plus a 16-bit index is `d,r`: selectable, but it ties up the
  // only 16-bit accumulator and costs four cycles per access, so it is not
  // free -- treating it as legal made the loop strength reducer rewrite
  // `while (*p) p++` as `p[i]` with the counter homed in an imaginary
  // register. A symbol plus a register has no mode at all.
  if (AM.Scale > 1 || AM.Scale < 0 || AM.ScalableOffset)
    return false;

  // Any base + index mode can be selected with direct-page indexed
  // addressing.
  if (AddrSpace == MC6809::AS_DirectPage)
    return true;

  const bool HasIndex = AM.Scale == 1;
  if (HasIndex && AM.HasBaseReg)
    return !AM.BaseGV && !AM.BaseOffs && (is8BitIndex(AM.BaseType) || is8BitIndex(AM.ScaleType));
  if (HasIndex || AM.HasBaseReg)
    return !AM.BaseGV && isInt<16>(AM.BaseOffs);
  return true;
}

bool MC6809TargetLowering::isTruncateFree(Type *SrcTy, Type *DstTy) const {
  if (!SrcTy->isIntegerTy() || !DstTy->isIntegerTy())
    return false;
  return SrcTy->getPrimitiveSizeInBits() > DstTy->getPrimitiveSizeInBits();
}

bool MC6809TargetLowering::isZExtFree(Type *SrcTy, Type *DstTy) const {
  if (!SrcTy->isIntegerTy() || !DstTy->isIntegerTy())
    return false;
  return SrcTy->getPrimitiveSizeInBits() < DstTy->getPrimitiveSizeInBits();
}

static MachineBasicBlock *emitConditionalImm(MachineInstr &MI, MachineBasicBlock *MBB);
static MachineBasicBlock *emitSelectImm(MachineInstr &MI, MachineBasicBlock *MBB);
static MachineBasicBlock *emitLeaOS9Weak(MachineInstr &MI, MachineBasicBlock *MBB);

MachineBasicBlock *MC6809TargetLowering::EmitInstrWithCustomInserter(MachineInstr &MI, MachineBasicBlock *MBB) const {
  switch (MI.getOpcode()) {
  default:
    llvm_unreachable("Bad opcode in EmitInstrWithCustomInserter");
  case MC6809::ConditionalImm:
    return emitConditionalImm(MI, MBB);
  case MC6809::SelectImm:
    return emitSelectImm(MI, MBB);
  case MC6809::Lea_iPtr_OS9Weak:
    return emitLeaOS9Weak(MI, MBB);
  }
}

// Lea_iPtr_OS9Weak: the address of an extern-weak global on OS9.  A module
// is linked at 0 and its data area is addressed from U, so a symbol the
// linker resolved to 0 (undefined) would come out as the module's own base
// or as U -- both non-null -- where the C rule says the address of an
// undefined weak symbol is null.  Nothing real sits at offset 0 of either
// region (the body starts with _start, the data area with the imaginary
// registers), so offset 0 is the "undefined" sentinel and the address is
// built around it:
//
//     Head:  %off = Load_iPtr_Imm #sym          ; link-time offset, 0 if
//            CompareBranch_ptr EQ %off,#0 -> Tail ; undefined -> null
//     Add:   %sum = Lea_iPtr_Sym sym            ; body: sym,pc
//              or   Lea_iPtr_OS9Sym sym         ; data area: sym,u
//     Tail:  %dst = PHI %off(Head), %sum(Add)
static MachineBasicBlock *emitLeaOS9Weak(MachineInstr &MI, MachineBasicBlock *MBB) {
  MachineFunction *F = MBB->getParent();
  MachineRegisterInfo &MRI = F->getRegInfo();
  const TargetInstrInfo &TII = *F->getSubtarget().getInstrInfo();
  const BasicBlock *LLVMBB = MBB->getBasicBlock();
  DebugLoc DL = MI.getDebugLoc();
  Register Dst = MI.getOperand(0).getReg();
  const MachineOperand SymOp = MI.getOperand(1);
  // The data area or the module body, as the target flags say (set by the
  // selector from the same rule the section selection uses).
  const bool InDataArea = SymOp.getTargetFlags() == MC6809::MO_OS9_DATA || SymOp.getTargetFlags() == MC6809::MO_OS9_BSS;

  MachineBasicBlock *HeadMBB = MBB;
  MachineFunction::iterator I = ++MBB->getIterator();
  MachineBasicBlock *TailMBB = HeadMBB->splitAt(MI);
  if (TailMBB == HeadMBB) {
    // MI was the last instruction: make the merge block, steering the
    // successor's phis to it.
    MachineBasicBlock *OrigSucc = &*I;
    TailMBB = F->CreateMachineBasicBlock(LLVMBB);
    F->insert(OrigSucc->getIterator(), TailMBB);
    TailMBB->addSuccessor(OrigSucc);
    HeadMBB->replaceSuccessor(OrigSucc, TailMBB);
    for (MachineInstr &Phi : OrigSucc->phis())
      for (unsigned Idx = 1; Idx < Phi.getNumOperands(); Idx += 2)
        if (Phi.getOperand(Idx + 1).getMBB() == HeadMBB)
          Phi.getOperand(Idx + 1).setMBB(TailMBB);
    BuildMI(*TailMBB, TailMBB->end(), DL, TII.get(MC6809::LongBranchRelative)).addMBB(OrigSucc);
  }
  HeadMBB->removeSuccessor(TailMBB);

  MachineBasicBlock *AddMBB = F->CreateMachineBasicBlock(LLVMBB);
  F->insert(TailMBB->getIterator(), AddMBB);
  for (const auto &LiveIn : TailMBB->liveins())
    AddMBB->addLiveIn(LiveIn);
  HeadMBB->addSuccessor(AddMBB);
  HeadMBB->addSuccessor(TailMBB);
  AddMBB->addSuccessor(TailMBB);

  // Head: the link-time offset, and the test against it.
  Register Off = MRI.createVirtualRegister(&MC6809::INDEX16RegClass);
  BuildMI(*HeadMBB, MI, DL, TII.get(MC6809::Load_iPtr_Imm), Off).add(SymOp);
  BuildMI(*HeadMBB, MI, DL, TII.get(MC6809::CompareBranch_ptr_Imm)).addImm(MC6809CC::EQ).addReg(Off).addImm(0).addMBB(TailMBB);
  // Add: the symbol's run-time address, relative to its region's base.
  Register Sum = MRI.createVirtualRegister(&MC6809::INDEX16RegClass);
  BuildMI(*AddMBB, AddMBB->end(), DL, TII.get(InDataArea ? MC6809::Lea_iPtr_OS9Sym : MC6809::Lea_iPtr_Sym), Sum).add(SymOp);
  // Tail: the result.
  BuildMI(*TailMBB, TailMBB->begin(), DL, TII.get(MC6809::PHI), Dst).addReg(Off).addMBB(HeadMBB).addReg(Sum).addMBB(AddMBB);
  MI.eraseFromParent();
  return TailMBB;
}

// FIXME!! MarkM: Do load Immediate of all sizes, not just i1(=i8).
static MachineBasicBlock *emitConditionalImm(MachineInstr &MI, MachineBasicBlock *MBB) {
  // To "insert" Select* instructions, we actually have to insert the triangle
  // control-flow pattern.  The incoming instructions know the destination reg
  // to set, the flag to branch on, and the true/false values to select between.
  //
  // We produce the following control flow if the flag is neither N nor Z:
  //     HeadMBB
  //     |  \
  //     |  IfFalseMBB
  //     | /
  //    TailMBB
  //
  // If the flag is N or Z, then loading the true value in HeadMBB would clobber
  // the flag before the branch. We instead emit the following:
  //     HeadMBB
  //     |  \
  //     |  IfTrueMBB
  //     |      |
  //    IfFalse |
  //     |     /
  //     |    /
  //     TailMBB
  Register Dst = MI.getOperand(0).getReg();
  int64_t Condition = MI.getOperand(1).getImm();
  Register Flag = MI.getOperand(2).getReg();
  int64_t TrueValue = MI.getOperand(3).getImm();
  int64_t FalseValue = MI.getOperand(4).getImm();

  // On the carry of an unsigned compare, 0/1 and 0/-1 come from the carry
  // itself, with no branch: `ldb #0 ; rolb`, `ldb #1 ; sbcb #0`, `ldb #0 ;
  // sbcb #0`, `ldb #-1 ; adcb #0`. (A loop over secrets, timingsafe_memcmp,
  // must not branch on them.)
  if (Condition == MC6809CC::LO || Condition == MC6809CC::HS) {
    MachineRegisterInfo &MRI = MBB->getParent()->getRegInfo();
    // A boolean only sign-extended (`-(a < b)`, `(a - b) >> 8` of bytes)
    // is the 0/-1 itself; the extension becomes a copy.
    MachineInstr *Sext = nullptr;
    if (MRI.hasOneNonDBGUse(Dst)) {
      MachineInstr &U = *MRI.use_instr_nodbg_begin(Dst);
      if (U.getOpcode() == MC6809::SEX8Implicit && (TrueValue & 0xff) <= 1 && (FalseValue & 0xff) <= 1) {
        Sext = &U;
        TrueValue = -(TrueValue & 1);
        FalseValue = -(FalseValue & 1);
      }
    }
    // The value with the carry set, and with it clear.
    int64_t OnC = (Condition == MC6809CC::LO ? TrueValue : FalseValue) & 0xff;
    int64_t OnNC = (Condition == MC6809CC::LO ? FalseValue : TrueValue) & 0xff;
    int Start = -1, Op = -1;
    if (OnC == 1 && OnNC == 0)
      Start = 0, Op = 0; // ROL
    else if (OnC == 0 && OnNC == 1)
      Start = 1, Op = 1; // SBC #0
    else if (OnC == 0xff && OnNC == 0)
      Start = 0, Op = 1; // SBC #0
    else if (OnC == 0 && OnNC == 0xff)
      Start = 0xff, Op = 2; // ADC #0
    if (Op >= 0) {
      const TargetInstrInfo &TII = *MBB->getParent()->getSubtarget().getInstrInfo();
      Register Byte = MRI.createVirtualRegister(&MC6809::ACC8_ABRegClass);
      BuildMI(*MBB, MI, MI.getDebugLoc(), TII.get(MC6809::CarryAsValue), Byte).addReg(Flag).addImm(Start).addImm(Op);
      BuildMI(*MBB, MI, MI.getDebugLoc(), TII.get(TargetOpcode::COPY), Dst).addReg(Byte);
      if (Sext) {
        // Rewritten in place: FinalizeISel is walking this block.
        Sext->setDesc(TII.get(TargetOpcode::COPY));
        while (Sext->getNumOperands() > 2)
          Sext->removeOperand(Sext->getNumOperands() - 1);
      }
      MI.eraseFromParent();
      return MBB;
    }
  }

  const BasicBlock *LLVMBB = MBB->getBasicBlock();
  MachineFunction::iterator I = ++MBB->getIterator();
  MachineIRBuilder Builder(MI);

  MachineBasicBlock *HeadMBB = MBB;
  MachineFunction *F = MBB->getParent();
  MachineRegisterInfo &MRI = F->getRegInfo();
  unsigned Opcode;
  Register Dst0;
  Register Dst1;
  // i1 vregs live in ACC8 (same pool as MVT::i8); the LDImm lambda
  // routes to Load_i8_Imm via the ACC8RegClass.contains check.
  Opcode = MC6809::Load_i8_Imm;
  Dst0 = MRI.createVirtualRegister(&MC6809::ACC8RegClass);
  Dst1 = MRI.createVirtualRegister(&MC6809::ACC8RegClass);

  // Split out all instructions after MI into a new basic block, updating
  // liveins.
  MachineBasicBlock *TailMBB = HeadMBB->splitAt(MI);

  // If MI is the last instruction, splitAt won't create a new block.
  // Create a merge block and update the successor's PHIs.
  if (TailMBB == HeadMBB) {
    MachineBasicBlock *OrigSucc = &*I;
    TailMBB = F->CreateMachineBasicBlock(LLVMBB);
    F->insert(OrigSucc->getIterator(), TailMBB);
    TailMBB->addSuccessor(OrigSucc);
    HeadMBB->replaceSuccessor(OrigSucc, TailMBB);
    for (MachineInstr &Phi : OrigSucc->phis())
      for (unsigned Idx = 1; Idx < Phi.getNumOperands(); Idx += 2)
        if (Phi.getOperand(Idx + 1).getMBB() == HeadMBB)
          Phi.getOperand(Idx + 1).setMBB(TailMBB);
    Builder.setInsertPt(*TailMBB, TailMBB->end());
    Builder.buildInstr(MC6809::LongBranchRelative).addMBB(OrigSucc);
  }

  HeadMBB->removeSuccessor(TailMBB);

  // Add the false block between HeadMBB and TailMBB
  MachineBasicBlock *IfFalseMBB = F->CreateMachineBasicBlock(LLVMBB);
  F->insert(TailMBB->getIterator(), IfFalseMBB);
  HeadMBB->addSuccessor(IfFalseMBB);
  for (const auto &LiveIn : TailMBB->liveins())
    if (Register(LiveIn.PhysReg) != Dst)
      IfFalseMBB->addLiveIn(LiveIn);
  IfFalseMBB->addSuccessor(TailMBB);

  MachineBasicBlock *IfTrueMBB = F->CreateMachineBasicBlock(LLVMBB);
  F->insert(TailMBB->getIterator(), IfTrueMBB);
  IfTrueMBB->addSuccessor(TailMBB);
  // Add the unconditional branch from IfFalseMBB to TailMBB.
  Builder.setInsertPt(*IfFalseMBB, IfFalseMBB->begin());
  Builder.buildInstr(MC6809::LongBranchRelative).addMBB(TailMBB);
  for (const auto &LiveIn : IfFalseMBB->liveins())
    IfTrueMBB->addLiveIn(LiveIn);
  Builder.setInsertPt(*HeadMBB, MI.getIterator());

  // Bug a5bb42f Option A: route long-branch through the existing fused
  // CompareBranch_*_* / TestBranch_*_* pseudo whenever possible.
  //
  // Without this, we emit a separated `Compare_*_* %ccvreg + ...
  // ConditionalLongBranchRelative %ccvreg` pair. The CCond vreg
  // tracks the dependency at the vreg level, but no physreg-level
  // flag dependency is declared between the two MIs — so a
  // flag-clobbering load (which has implicit-def $nz/$v) can be
  // wedged in between by the regalloc/scheduler. After post-RA
  // expansion the resulting `cmpd / ldd / lbgt` reads stale flags.
  //
  // Symmetric to bug #186 phase 2 which fixed this for the directly-
  // selected fused short-branch path; here we fuse at the lowering
  // emission site so the same atomicity property holds for the
  // i1-materialisation diamond.
  //
  // The fused pseudo is a single MachineInstr until expandFusedCompareBranch
  // runs at postrapseudos — which happens AFTER regalloc and the scheduler.
  // No spill, reload, or scheduling op can wedge inside a single MI.
  // expandFusedCompareBranch already produces `CMP / LBlbc` adjacent
  // (long-branch form), so the only difference vs. the short-branch path
  // is the encoded branch range — exactly what Option A asked for.
  MachineRegisterInfo *MFRMRI = &MRI;
  auto TryEmitFusedCompareBranch = [&]() -> bool {
    if (!Flag.isVirtual())
      return false;
    if (!MFRMRI->hasOneNonDBGUse(Flag))
      return false;
    MachineInstr *Def = MFRMRI->getVRegDef(Flag);
    if (!Def || Def->getParent() != HeadMBB)
      return false;
    unsigned Opc = Def->getOpcode();
    unsigned FusedOpc = 0;
    switch (Opc) {
    case MC6809::Compare_i8_Imm:
      FusedOpc = MC6809::CompareBranch_i8_Imm;
      break;
    case MC6809::Compare_i16_Imm:
      FusedOpc = MC6809::CompareBranch_i16_Imm;
      break;
    case MC6809::Compare_i8_Reg:
      FusedOpc = MC6809::CompareBranch_i8_Reg;
      break;
    case MC6809::Compare_i16_Reg:
      FusedOpc = MC6809::CompareBranch_i16_Reg;
      break;
    case MC6809::Compare_i16_RegIdx:
      FusedOpc = MC6809::CompareBranch_i16_RegIdx;
      break;
    case MC6809::Compare_i8_Mem:
      FusedOpc = MC6809::CompareBranch_i8_Mem;
      break;
    case MC6809::Compare_i16_Mem:
      FusedOpc = MC6809::CompareBranch_i16_Mem;
      break;
    case MC6809::Test_i8_Reg:
      FusedOpc = MC6809::TestBranch_i8_Reg;
      break;
    case MC6809::Test_i16_Reg:
      FusedOpc = MC6809::TestBranch_i16_Reg;
      break;
    case MC6809::Test_i8_Mem:
      FusedOpc = MC6809::TestBranch_i8_Mem;
      break;
    case MC6809::Test_i16_Mem:
      FusedOpc = MC6809::TestBranch_i16_Mem;
      break;
    default:
      return false;
    }
    // Compare/Test pseudo operand layout is:
    //   (outs CCond:$dst), (ins condcode:$cc, ...src/imm/mem/pull...)
    // The fused CompareBranch/TestBranch operand layout is:
    //   (outs), (ins condcode:$cc, ...src/imm/mem/pull..., label:$tgt)
    // So we drop the CCond output, keep all explicit input operands,
    // override the condcode immediate with the consumer's (the
    // ConditionalImm's) Condition, and append the branch target.
    auto FusedMI = Builder.buildInstr(FusedOpc);
    FusedMI.addImm(Condition);
    // Skip operand 0 (CCond def) and operand 1 (the original cc imm).
    for (unsigned I = 2, E = Def->getNumExplicitOperands(); I < E; ++I)
      FusedMI.add(Def->getOperand(I));
    FusedMI.addMBB(IfTrueMBB);
    Def->eraseFromParent();
    return true;
  };

  if (!TryEmitFusedCompareBranch()) {
    // Fallback: emit the separated ConditionalLongBranchRelative.
    // This path remains vulnerable to mid-window flag clobbers, but
    // the only producers that reach it are non-Compare/Test sources
    // (e.g. truly synthesised CCond vregs), where there is no
    // adjacency to preserve.
    Builder.buildInstr(MC6809::ConditionalLongBranchRelative).addImm(Condition).addMBB(IfTrueMBB).addUse(Flag);
  }
  HeadMBB->addSuccessor(IfTrueMBB);

  Builder.setInsertPt(*IfTrueMBB, IfTrueMBB->begin());
  // Load true value.
  Builder.buildInstr(Opcode, {Dst1}, {TrueValue});

  // Insert false load.
  Builder.setInsertPt(*IfFalseMBB, IfFalseMBB->begin());
  Builder.buildInstr(Opcode, {Dst0}, {FalseValue});

  Builder.setInsertPt(*TailMBB, TailMBB->begin());
  Builder.buildInstr(MC6809::PHI).addDef(Dst).addReg(Dst0).addMBB(IfFalseMBB).addReg(Dst1).addMBB(IfTrueMBB);

  MI.eraseFromParent();

  return TailMBB;
}

// FIXME!! MarkM: Do load Immediate of all sizes, not just i8.
static MachineBasicBlock *emitSelectImm(MachineInstr &MI, MachineBasicBlock *MBB) {
  // To "insert" Select* instructions, we actually have to insert the triangle
  // control-flow pattern.  The incoming instructions know the destination reg
  // to set, the flag to branch on, and the true/false values to select between.
  //
  // We produce the following control flow if the flag is neither N nor Z:
  //     HeadMBB
  //     |  \
  //     |  IfFalseMBB
  //     | /
  //    TailMBB
  //
  // If the flag is N or Z, then loading the true value in HeadMBB would clobber
  // the flag before the branch. We instead emit the following:
  //     HeadMBB
  //     |  \
  //     |  IfTrueMBB
  //     |      |
  //    IfFalse |
  //     |     /
  //     |    /
  //     TailMBB
  Register Dst = MI.getOperand(0).getReg();
  Register Flag = MI.getOperand(1).getReg();
  int64_t TrueValue = MI.getOperand(2).getImm();
  int64_t FalseValue = MI.getOperand(3).getImm();

  const BasicBlock *LLVMBB = MBB->getBasicBlock();
  MachineFunction::iterator I = ++MBB->getIterator();
  MachineIRBuilder Builder(MI);

  MachineBasicBlock *HeadMBB = MBB;
  MachineFunction *F = MBB->getParent();

  // Split out all instructions after MI into a new basic block, updating
  // liveins.
  MachineBasicBlock *TailMBB = HeadMBB->splitAt(MI);

  // If MI is the last instruction, splitAt won't insert a new block. In that
  // case, the block must fall through, since there's no branch. Thus the tail
  // MBB is just the next MBB.
  if (TailMBB == HeadMBB)
    TailMBB = &*I;

  HeadMBB->removeSuccessor(TailMBB);

  // Add the false block between HeadMBB and TailMBB
  MachineBasicBlock *IfFalseMBB = F->CreateMachineBasicBlock(LLVMBB);
  F->insert(TailMBB->getIterator(), IfFalseMBB);
  HeadMBB->addSuccessor(IfFalseMBB);
  for (const auto &LiveIn : TailMBB->liveins())
    if (Register(LiveIn.PhysReg) != Dst)
      IfFalseMBB->addLiveIn(LiveIn);
  IfFalseMBB->addSuccessor(TailMBB);

  // Add a true block if necessary to avoid clobbering NZ.
  MachineBasicBlock *IfTrueMBB = nullptr;
  if (Flag == MC6809::N || Flag == MC6809::Z) {
    IfTrueMBB = F->CreateMachineBasicBlock(LLVMBB);
    F->insert(TailMBB->getIterator(), IfTrueMBB);
    IfTrueMBB->addSuccessor(TailMBB);

    // Add the unconditional branch from IfFalseMBB to TailMBB.
    Builder.setInsertPt(*IfFalseMBB, IfFalseMBB->begin());
    Builder.buildInstr(MC6809::LongBranchRelative).addMBB(TailMBB);
    for (const auto &LiveIn : IfFalseMBB->liveins())
      IfTrueMBB->addLiveIn(LiveIn);

    Builder.setInsertPt(*HeadMBB, MI.getIterator());
  }

  // Load_i1_Imm's dst is ACC8 (same as Load_i8_Imm).
  const auto LDImm = [&Builder, &Dst](int64_t Val) {
    assert(MC6809::ACC8RegClass.contains(Dst));
    Builder.buildInstr(MC6809::Load_i8_Imm, {Dst}, {Val});
  };

  if (IfTrueMBB) {
    // Insert branch.
    // FIXME!! MarkM: LongBranch here?
    Builder.buildInstr(MC6809::BranchFlagIs).addMBB(IfTrueMBB).addUse(Flag).addImm(1);
    HeadMBB->addSuccessor(IfTrueMBB);

    Builder.setInsertPt(*IfTrueMBB, IfTrueMBB->begin());
    // Load true value.
    LDImm(TrueValue);
  } else {
    // Load true value.
    LDImm(TrueValue);

    // Insert branch.

    Builder.buildInstr(MC6809::BranchFlagIs).addMBB(TailMBB).addUse(Flag).addImm(1);
    HeadMBB->addSuccessor(TailMBB);
  }

  // Insert false load.
  Builder.setInsertPt(*IfFalseMBB, IfFalseMBB->begin());
  LDImm(FalseValue);

  MI.eraseFromParent();

  return TailMBB;
}
