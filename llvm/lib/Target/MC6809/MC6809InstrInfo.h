//===-- MC6809InstrInfo.h - MC6809 Instruction Information ------------*- C++
//-*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file contains the MC6809 implementation of the TargetInstrInfo class.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809INSTRINFO_H
#define LLVM_LIB_TARGET_MC6809_MC6809INSTRINFO_H

#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/TargetInstrInfo.h"

#include "MC6809RegisterInfo.h"

using namespace llvm;

#define GET_INSTRINFO_HEADER
#include "MC6809.h"
#include "MC6809GenInstrInfo.inc"

namespace llvm {
struct RegPlusOffsetLen {
  Register Reg;
  int OffsetLen;
  bool operator==(const RegPlusOffsetLen &Other) const { return Reg == Other.Reg && OffsetLen == Other.OffsetLen; }
};

template <> struct DenseMapInfo<RegPlusOffsetLen> {
  static inline RegPlusOffsetLen getEmptyKey() { return {((unsigned)(-1)), -1}; }
  static inline RegPlusOffsetLen getTombstoneKey() { return {((unsigned)(-1)) - 1, -2}; }
  static unsigned getHashValue(const RegPlusOffsetLen &V) { return hash_combine(DenseMapInfo<int>::getHashValue(V.Reg), DenseMapInfo<int>::getHashValue(V.OffsetLen)); }
  static bool isEqual(const RegPlusOffsetLen &A, const RegPlusOffsetLen &B) { return A == B; }
};

struct RegPlusReg {
  Register DestReg;
  Register OffsetReg;
  bool operator==(const RegPlusReg &Other) const { return DestReg == Other.DestReg && OffsetReg == Other.OffsetReg; }
};

template <> struct DenseMapInfo<RegPlusReg> {
  static inline RegPlusReg getEmptyKey() { return {((unsigned)(-1)), ((unsigned)(-1))}; }
  static inline RegPlusReg getTombstoneKey() { return {((unsigned)(-1)) - 1, ((unsigned)(-1)) - 1}; }
  static unsigned getHashValue(const RegPlusReg &V) { return hash_combine(DenseMapInfo<int>::getHashValue(V.DestReg), DenseMapInfo<int>::getHashValue(V.OffsetReg)); }
  static bool isEqual(const RegPlusReg &A, const RegPlusReg &B) { return A == B; }
};

namespace MC6809 {
/// The offset form of a constant-offset indexed instruction (the order of
/// the Form field in MC6809InstrInfoTables.td's IndexedForms table).
/// The addressing forms a load/store/arithmetic family's table rows name:
/// the indexed ones, and Dir, the direct-page form of a load or store.
enum class IdxForm : uint8_t { O0, O5, O8, O16, O0I, O8I, O16I, Dir };
} // namespace MC6809

} // namespace llvm

namespace llvm {

class MC6809Subtarget;
class MC6809RegisterBankInfo;

class MC6809InstrInfo final : public MC6809GenInstrInfo {
  // const MC6809Subtarget &STI;
  const MC6809RegisterInfo RI;

public:
  explicit MC6809InstrInfo(const MC6809Subtarget &STI);

  /// getRegisterInfo - TargetInstrInfo is a superset of MRegister info.  As
  /// such, whenever a client has an instance of instruction info, it should
  /// always be able to get register info as well (through this method).
  ///
  const MC6809RegisterInfo &getRegisterInfo() const { return RI; }

  // Bug #387: the _Sym (static/extended-addressing) sibling of a spill /
  // frame pseudo whose frame index has been moved to the static stack, or 0 if
  // the pseudo has no static-stack lowering. Shared by MC6809RegisterInfo
  // (eliminateFrameIndex, which performs the rewrite) and MC6809FrameLowering
  // (processFunctionBeforeFrameFinalized, which only marks a local static when
  // every pseudo that accesses it has such a sibling).
  unsigned getStaticSymOpcode(unsigned MemOpc) const;

  /// The twin of a stack-slot load or store that defines no flags, which is
  /// the form the register allocator is given for its spills and reloads, or
  /// 0 if Opc is no such load or store.
  static unsigned getKeepCCOpcode(unsigned Opc);
  /// The flag-setting form of such a twin, or 0 if Opc is not one.
  static unsigned getFlagSettingOpcode(unsigned Opc);

  // Map a concrete EXTENDED static-stack access opcode (as emitted by the _Sym
  // expanders when the static frame lives in .bss) to its DIRECT-PAGE sibling,
  // for when MC6809StaticStackAlloc places the frame in page 0. Returns 0 for
  // opcodes with no direct-page form (LEA, PC-rel), which then correctly keep
  // extended addressing of the page-0 symbol.
  unsigned getStaticStackDirectPageOpcode(unsigned ExtOpc) const;
  /// For an indexed `*i_o0` / `*i_o5` opcode addressing `,r` (offset 0),
  /// the `*i_Inc1` / `*i_Inc2` post-increment sibling that also steps the
  /// index register by Bytes (1 for byte ops, 2 for word ops); 0 if there
  /// is none or the width does not match the op's accumulator.
  static unsigned getPostIncrementOpcode(unsigned Opc, int Bytes);
  /// Likewise the `*i_Dec1` / `*i_Dec2` pre-decrement sibling (`,-r`,
  /// `,--r`), which steps the index register back by Bytes before the access.
  static unsigned getPreDecrementOpcode(unsigned Opc, int Bytes);

  /// The concrete opcode for an indexed arithmetic/compare family member
  /// whose memory operand is a symbol (static-stack slot or global): direct
  /// page for a direct-page global, PC-relative under PIC, else extended.
  unsigned getSymArithOpcode(unsigned IdxOpc, const MachineOperand &Sym, bool IsPIC) const;

  Register isLoadFromStackSlot(const MachineInstr &MI, int &FrameIndex) const override;

  Register isStoreToStackSlot(const MachineInstr &MI, int &FrameIndex) const override;

  void reMaterialize(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg, unsigned SubIdx, const MachineInstr &Orig, LaneBitmask UsedLanes = LaneBitmask::getAll()) const override;

protected:
  bool isReMaterializableImpl(const MachineInstr &MI) const override;

public:
  MachineInstr *commuteInstructionImpl(MachineInstr &MI, bool NewMI, unsigned OpIdx1, unsigned OpIdx2) const override;

  unsigned getInstSizeInBytes(const MachineInstr &MI) const override;

  unsigned getInstBundleLength(const MachineInstr &MI) const;

  // Bug #196: findCommutedOpIndices not overridden — inherit base
  // TargetInstrInfo behaviour which uses TableGen-generated
  // `isCommutable` flags. Same approach as AArch64.

  MachineBasicBlock *getBranchDestBlock(const MachineInstr &MI) const override;

  bool analyzeBranch(MachineBasicBlock &MBB, MachineBasicBlock *&TBB, MachineBasicBlock *&FBB, SmallVectorImpl<MachineOperand> &Cond, bool AllowModify = false) const override;

  unsigned removeBranch(MachineBasicBlock &MBB, int *BytesRemoved = nullptr) const override;

  unsigned insertBranch(MachineBasicBlock &MBB, MachineBasicBlock *TBB, MachineBasicBlock *FBB, ArrayRef<MachineOperand> Cond, const DebugLoc &DL, int *BytesAdded = nullptr) const override;

  void insertIndirectBranch(MachineBasicBlock &MBB, MachineBasicBlock &NewDestBB, MachineBasicBlock &RestoreBB, const DebugLoc &DL, int64_t BrOffset = 0, RegScavenger *RS = nullptr) const override;

  bool isBranchOffsetInRange(unsigned BranchOpc, int64_t BrOffset) const override;

  unsigned getBranchDistanceCost(int64_t Distance) const override;
  bool splitCriticalEdgesInsideLoops() const override { return false; }
  // A value returned in X from a loop that keeps it in D.
  bool splitLoopExitsForCrossClassCopies() const override { return true; }

  void copyPhysReg(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, const DebugLoc &DL, Register DestReg, Register SrcReg, bool KillSrc, bool RenamableDest = false, bool RenamableSrc = false) const override;

  // An inline-asm memory operand prints as `0,r` (see PrintAsmMemoryOperand),
  // so its address lives in an index register.
  const TargetRegisterClass *getInlineAsmMemoryOperandRegClass(InlineAsm::ConstraintCode C) const override { return &MC6809::INDEX16RegClass; }

  void storeRegToStackSlot(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register SrcReg, bool IsKill, int FrameIndex, const TargetRegisterClass *RC, Register VReg, MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;

  void loadRegFromStackSlot(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register DestReg, int FrameIndex, const TargetRegisterClass *RC, Register VReg, unsigned SubReg = 0, MachineInstr::MIFlag Flags = MachineInstr::NoFlags) const override;

  void loadStoreRegStackSlot(MachineBasicBlock &MBB, MachineBasicBlock::iterator MI, Register Reg, bool IsKill, int FrameIndex, const TargetRegisterClass *RC, bool IsLoad) const;

  bool expandPostRAPseudo(MachineInstr &MI) const override;
  bool expandPostRAPseudoImpl(MachineInstr &MI) const;

  /// MC6809ExpandPseudos brackets each expansion with these, so that a
  /// staging register written earlier in the same expansion counts as
  /// holding a value the rest of the expansion -- not emitted yet, so not
  /// visible to liveness -- may still read.
  void beginExpansion(MachineInstr &MI) const {
    ExpansionMBB = MI.getParent();
    ExpansionPrev = MI.getPrevNode();
    ExpansionMI = &MI;
  }
  void endExpansion() const {
    ExpansionMBB = nullptr;
    ExpansionMI = nullptr;
  }
  /// Where to ask whether a register saved at P is read after the window
  /// it is saved across: just after the pseudo being expanded, when that
  /// still lies at or after P -- the pseudo's own operand reads happen
  /// inside the window, before anything clobbers the register -- else P.
  MachineBasicBlock::iterator stagingQueryPoint(MachineBasicBlock &MBB, MachineBasicBlock::iterator P) const;
  /// R (or a register overlapping it) is written by the expansion in
  /// progress before P.
  bool writtenInExpansion(MachineBasicBlock::iterator P, Register R) const;

  /// The CC flag whose value the s1 carry-out of a selected phantom-carry
  /// producer pseudo (SetCarry/SetOverflow families and their *Use forms, the
  /// single-bit shift-extends) really lives in: C or V. std::nullopt for any
  /// other opcode.
  static std::optional<MCPhysReg> phantomFlagOfProducer(unsigned Opcode);

  /// Whether \p MO, an operand of the phantom-carry producer \p MI, is a
  /// flag-capture tag: an implicit def of a byte register that the selector
  /// attached because the flag is consumed as a value. The producer's
  /// expansion then writes the 0/1 flag byte into it itself, right after the
  /// instruction that set the flag, where nothing can be inserted between.
  static bool isFlagCaptureTag(const MachineInstr &MI, const MachineOperand &MO);

  /// Whether \p MI accesses memory through a volatile or atomic memory
  /// operand. Such an access is observable in itself: a device register may
  /// change or act on every read and every write. A pass must not delete it,
  /// merge it with another access, or forward a value past it.
  ///
  /// An instruction with no memory operands answers false. Spill and reload
  /// code created after register allocation carries none, and the passes that
  /// ask are the ones that clean such code up.
  static bool hasOrderedMemOperand(const MachineInstr &MI);

  /// Emit the sequence that deposits CC flag \p Flag as a 0/1 byte in
  /// \p DstReg (an A/B accumulator or a direct-page imaginary byte register)
  /// at \p Builder's insertion point.
  void emitFlagCapture(MachineIRBuilder &Builder, MCPhysReg Flag, Register DstReg) const;

  /// The _Mem sibling of a two-source _Reg pseudo and the explicit operand
  /// index of the second source that becomes the memory operand, or nothing
  /// if the pseudo has no such form.
  struct MemFoldSibling {
    unsigned MemOpc;
    unsigned FoldIdx;
  };
  static std::optional<MemFoldSibling> getMemFoldSibling(unsigned Opc);
  /// Whether a two-source pseudo's sources may be exchanged (its operation
  /// is commutative and both sources have the same class), so a memory
  /// operand can take either position.
  static bool isCommutableTwoSource(unsigned Opc);

  MachineInstr *foldMemoryOperandImpl(MachineFunction &MF, MachineInstr &MI, ArrayRef<unsigned> Ops, int FrameIndex, MachineInstr *&CopyMI, LiveIntervals *LIS = nullptr, VirtRegMap *VRM = nullptr) const override;
  /// The LoadMI form: fold a frame-index load directly into a consumer's
  /// memory operand instead of rematerializing it into a register (the
  /// inline spiller's fold-before-remat path). Essential for the AQ-only
  /// i32 class, where a rematerialized clone would be a second unspillable
  /// i32 register value at the consumer.
  MachineInstr *foldMemoryOperandImpl(MachineFunction &MF, MachineInstr &MI, ArrayRef<unsigned> Ops, MachineInstr &LoadMI, MachineInstr *&CopyMI, LiveIntervals *LIS = nullptr, VirtRegMap *VRM = nullptr) const override;

private:
  // The folds themselves; the hooks above see to the flags of what these
  // make.
  MachineInstr *foldSlotIntoUser(MachineFunction &MF, MachineInstr &MI, ArrayRef<unsigned> Ops, int FrameIndex, VirtRegMap *VRM) const;
  MachineInstr *foldLoadIntoUser(MachineFunction &MF, MachineInstr &MI, ArrayRef<unsigned> Ops, MachineInstr &LoadMI, LiveIntervals *LIS) const;

public:
  bool reverseBranchCondition(SmallVectorImpl<MachineOperand> &Cond) const override;

  /// Bug #202: target-specific MIR verification. Catches structural
  /// MIR shapes that round-17/18 of bug #161 hit four times in a row
  /// (degenerate `op X,X` postbytes on HD6309 page-3 reg-reg ops, plus
  /// HD6309 TFR with size-mismatched operands which byte-replicates).
  /// Invoked by MachineVerifier when -verify-machineinstrs is on.
  bool verifyInstruction(const MachineInstr &MI, StringRef &ErrInfo) const override;

  std::pair<unsigned, unsigned> decomposeMachineOperandsTargetFlags(unsigned TF) const override;

  ArrayRef<std::pair<unsigned, const char *>> getSerializableDirectMachineOperandTargetFlags() const override;

  ArrayRef<std::pair<int, const char *>> getSerializableTargetIndices() const override;

  int64_t getFramePoppedByCallee(const MachineInstr &MI) const {
    assert(isFrameInstr(MI) && "Not a frame instruction");
    assert(MI.getOperand(1).getImm() >= 0 && "Size must not be negative");
    return MI.getOperand(1).getImm();
  }

  // Bug #149 Phase 1 (offset-relaxation): given a current indexed-immediate
  // opcode and the actual offset value, return the smallest-encoding opcode
  // for the same {data-register, base-register-flavour} combination, plus
  // the new offset size in bits (0/5/8/16). Returns {0, -1} if the opcode
  // isn't an indexed-imm form, or if the smallest form is the current one.
  //
  // The caller (MC6809FinalLowering) is responsible for adjusting the MI's
  // operand list — for size 0 the offset operand is dropped entirely; for
  // 5/8/16 it stays an immediate (just the encoding width changes).
  std::pair<unsigned, int> getRelaxedIdxOpcode(unsigned CurrentOpcode, int64_t Offset) const;

  /// The offset form of a constant-offset indexed instruction, if Opc is one.
  static std::optional<MC6809::IdxForm> getIdxForm(unsigned Opc);
  /// The same operation, on the same registers, in another offset form; 0 if
  /// it has no such form. From TableGen's IndexedForms table.
  static unsigned getIdxSibling(unsigned Opc, MC6809::IdxForm Form);
  /// For a non-indirect Opc: the non-indirect form of its family that
  /// encodes Offset in the fewest bytes (no offset, then 5, 8 and 16 bits);
  /// 0 if Opc is indirect, not indexed, or no form fits.
  static unsigned getIdxFormForOffset(unsigned Opc, int64_t Offset);
  /// For a non-indirect Opc: its indirect (`[n,r]`) sibling of the same
  /// offset width (o5, which has no indirect form, goes to o8I); 0 if none.
  static unsigned getIdxIndirectSibling(unsigned Opc);
  /// For a non-indirect Opc: the indirect form of its family that encodes
  /// Offset (no offset, then 8 and 16 bits); 0 if none.
  static unsigned getIdxIndirectFormForOffset(unsigned Opc, int64_t Offset);

  /// What an instruction leaves in the condition codes, when they describe
  /// the value of one register: the register it loads, stores, tests or
  /// computes into.
  struct ValueFlags {
    Register Value; ///< Z says whether this register is zero.
    bool Sign;      ///< N is its sign bit (not for LEAX, LEAY or MUL).
    bool ClearsV;   ///< V is left clear, as a compare with zero leaves it.
    bool KeepsC;    ///< C is left as it was, as a TST leaves it.
  };
  /// The flags MI leaves, if they describe a register MI still holds
  /// afterwards; nullopt for any other instruction. It comes from what each
  /// instruction's definition records, not from MI's operands: a 16-bit
  /// load defines both halves of D, and MUL defines A and B, but their flags
  /// are those of D alone.
  static std::optional<ValueFlags> getValueFlags(const MachineInstr &MI);

  /// A plain indexed load or store (non-indirect form): the register it
  /// loads or stores, and which.
  struct IdxLoadStore {
    Register Value;
    bool IsStore;
  };
  static std::optional<IdxLoadStore> getIdxLoadStore(unsigned Opc);
  /// The plain indexed load (or store) of Value with an offset operand: the
  /// 8-bit-offset form if Offset fits, else the 16-bit one (offset
  /// relaxation narrows it later). 0 if Value has no such instruction.
  /// The value register of a direct-page load or store (`ldd <x`, `stx <y`),
  /// and whether it stores; nullopt for anything else.
  static std::optional<IdxLoadStore> getDirLoadStore(unsigned Opc);
  /// The direct-page load or store of Value, or 0 if there is none.
  static unsigned getDirLoadStoreOpcode(Register Value, bool IsStore);
  static unsigned getIdxLoadStoreOpcode(Register Value, bool IsStore, int64_t Offset);

  /// The base register and constant offset of an indexed access (`op n,r`,
  /// or `op ,r` for offset 0): the explicit index register it uses (the last
  /// one, for a form that also names an index register as its value) and
  /// the first explicit immediate, sign-extended. False if MI names no index
  /// register, or if its offset is not an immediate (a symbol).
  static bool getIdxBaseOffset(const MachineInstr &MI, Register &Base, int64_t &Offset);
  /// Where Sub's bytes sit in memory when Super is stored (the 6809 is
  /// big-endian): their offset from the first byte of Super's store, 0 when
  /// Sub == Super; -1 if Sub is not part of Super.
  static int getSubRegByteOffset(const TargetRegisterInfo &TRI, Register Super, Register Sub);
  /// The number of bytes a store or load of R moves.
  static unsigned getValueRegBytes(Register R);

protected:
  // Bug #357: report a value-preserving same-width TFRp as a copy so generic
  // MachineCopyPropagation can forward/eliminate it.
  std::optional<DestSourcePair> isCopyInstrImpl(const MachineInstr &MI) const override;

private:
  mutable MachineBasicBlock *ExpansionMBB = nullptr;
  mutable MachineInstr *ExpansionPrev = nullptr;
  // The pseudo being expanded; cleared before anything is emitted after it
  // is erased (its memory may be recycled for a new instruction).
  mutable MachineInstr *ExpansionMI = nullptr;
  // const MC6809RegisterBankInfo &RBI;

  // void copyPhysRegImpl(MachineBasicBlock &MBB, MachineIRBuilder &Builder, Register DestReg, Register SrcReg) const;

  // Post RA pseudos
  void expandSetIf(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandCallRelative(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLEAPtrAdd(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLoadIdx(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandJsrIdx(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLoadSym(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandStoreSym(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLeaSym(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLeaOS9Sym(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLoadPostMod(MachineIRBuilder &Builder, MachineInstr &MI, bool IsInc) const;
  void expandStorePostMod(MachineIRBuilder &Builder, MachineInstr &MI, bool IsInc) const;
  void expandLoadImm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandLoad1Imm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  // void expandLDImmRemat(MachineIRBuilder &Builder) const;
  // void expandLDZ(MachineIRBuilder &Builder) const;
  // void expandIncDec(MachineIRBuilder &Builder) const;
  void expandStoreIdx(MachineIRBuilder &Builder, MachineInstr &MI) const;

  void expandNegate(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandShiftLeft(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandShiftRight(MachineIRBuilder &Builder, MachineInstr &MI, bool Arithmetic) const;
  void expandRotate(MachineIRBuilder &Builder, MachineInstr &MI, bool Left) const;
  void expandMulD(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandMul16(MachineIRBuilder &Builder, MachineInstr &MI) const;

  void expandANDReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandORReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandXORReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddSetCarryReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddSetCarryByteReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddSetCarryUseReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddSetCarryUseByteReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubByteReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  // void expandSubImmRev(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubSetCarryReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubSetCarryByteReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubSetCarryUseReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSubSetCarryUseByteReg(MachineIRBuilder &Builder, MachineInstr &MI) const;

  // Bug #297: native HD6309 i32 ADD/SUB via page-2 ADDW+ADCD / SUBW+SBCD.
  // Three operand shapes — _Mem (commit 2/6), _Imm and _Reg (commit
  // 2.1/6).  _Pull and the carry-Use variants stay llvm_unreachable
  // (not reachable from any TableGen pattern or selector arm).
  void expandAddSub_i32_Mem(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  // Static-stack sibling of expandAddSub_i32_Mem: the memory operand is a
  // TI_STATIC_STACK target index addressed by extended (or PC-relative under
  // PIC) mode instead of offset,index-register.
  void expandAddSub_i32_Sym(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  void expandAddSub_i32_Imm(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  void expandAddSub_i32_Reg(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  // Bug #311 Phase 2: i32 add/sub with carry-IN.  Uses EXG-D,W to
  // route W's bytes through ADCB/ADCA (HD6309 lacks ADCW); ADCD
  // handles the D half.
  void expandAddSubCarryUse_i32_Imm(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  void expandAddSubCarryUse_i32_Mem(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;
  void expandAddSubCarryUse_i32_Reg(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd) const;

  void expandCompareImm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandCompareIdx(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandCompareStep(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandArithStep(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandAddSubZextByte(MachineIRBuilder &Builder, MachineInstr &MI, bool IsAdd, bool Step) const;
  void expandCompareReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  // void expandCompare32Imm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  // void expandCompare32IdxImm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  // void expandCompare32IdxReg(MachineIRBuilder &Builder, MachineInstr &MI) const;

  void expandTestReg(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandTestReg32(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandTestMem(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandStepMem(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandFusedCompareBranch(MachineIRBuilder &Builder, MachineInstr &MI) const;

  void expandAdd32Imm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSub32Imm(MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandSub32ImmRev(MachineIRBuilder &Builder, MachineInstr &MI) const;

  // NZ pseudos
  // void expandNZ(MachineIRBuilder &Builder) const;
  // void expandCMPTerm(MachineIRBuilder &Builder) const;

  // Control flow pseudos
  // void expandGBR(MachineIRBuilder &Builder) const;

  // Views of the generated IndexedForms table (buildOpcodeMaps).
  void buildOpcodeMaps();

  DenseMap<RegPlusOffsetLen, unsigned> LEAPtrAddImmOpcode;
  DenseMap<RegPlusReg, unsigned> LEAPtrAddRegOpcode;

  DenseMap<Register, unsigned> LoadImmediateOpcode;
  DenseMap<RegPlusReg, unsigned> LoadIdxRegOpcode;

  DenseMap<RegPlusReg, unsigned> StoreIdxRegOpcode;

  DenseMap<Register, unsigned> AddImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> AddIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> AddIdxRegOpcode;

  DenseMap<Register, unsigned> AddCarryImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> AddCarryIdxImmOpcode;

  DenseMap<Register, unsigned> SubImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> SubIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> SubIdxRegOpcode;

  DenseMap<Register, unsigned> SubBorrowImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> SubBorrowIdxImmOpcode;

  DenseMap<Register, unsigned> CompareImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> CompareIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> CompareIdxRegOpcode;

  DenseMap<Register, unsigned> TestRegOpcode;

  DenseMap<Register, unsigned> ANDImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> ANDIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> ANDIdxRegOpcode;
  DenseMap<Register, unsigned> ORImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> ORIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> ORIdxRegOpcode;
  DenseMap<Register, unsigned> XORImmediateOpcode;
  DenseMap<RegPlusOffsetLen, unsigned> XORIdxImmOpcode;
  DenseMap<RegPlusReg, unsigned> XORIdxRegOpcode;

  struct ContextImmediate {
    DenseMap<Register, unsigned> *Opcode;
    int IdentityValue;
    // Bug #93: when true, expandImm always emits the instruction even if
    // the immediate equals IdentityValue. Required for any pseudo that
    // participates in a carry chain — the carry-in/out is part of the
    // computation, so `A op 0` is NOT a no-op when CC.C is involved.
    bool NeverSkip = false;
  };

  // Plain arithmetic — safe to skip when immediate is the identity value.
  ContextImmediate AddImm = {&AddImmediateOpcode, 0};
  ContextImmediate SubImm = {&SubImmediateOpcode, 0};

  // Carry-producing variants (SetCarry) — the carry FLAG OUTPUT is consumed
  // downstream, so we must always emit even for identity immediates.
  ContextImmediate AddSetCarryImm = {&AddImmediateOpcode, 0, true};
  ContextImmediate SubSetCarryImm = {&SubImmediateOpcode, 0, true};

  // Carry-consuming variants (SetCarryUse / borrow) — the carry FLAG INPUT
  // participates in the result, so `A - 0 - borrow != A`.
  ContextImmediate AddCarryImm = {&AddCarryImmediateOpcode, 0, true};
  ContextImmediate SubBorrowImm = {&SubBorrowImmediateOpcode, 0, true};

  // Bitwise — safe to skip on identity.
  ContextImmediate ANDImm = {&ANDImmediateOpcode, -1};
  ContextImmediate ORImm = {&ORImmediateOpcode, 0};
  ContextImmediate XORImm = {&XORImmediateOpcode, 0};

  void expandImm(ContextImmediate Context, MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandCarryImm16(bool IsAdd, MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandCarryMem16(bool IsAdd, MachineIRBuilder &Builder, MachineInstr &MI) const;

  struct ContextIndexImmediate {
    DenseMap<RegPlusOffsetLen, unsigned> *Opcode;
  };

  ContextIndexImmediate AddIdxImm = {&AddIdxImmOpcode};
  ContextIndexImmediate AddCarryIdxImm = {&AddCarryIdxImmOpcode};
  ContextIndexImmediate SubIdxImm = {&SubIdxImmOpcode};
  ContextIndexImmediate SubBorrowIdxImm = {&SubBorrowIdxImmOpcode};
  ContextIndexImmediate ANDIdxImm = {&ANDIdxImmOpcode};
  ContextIndexImmediate ORIdxImm = {&ORIdxImmOpcode};
  ContextIndexImmediate XORIdxImm = {&XORIdxImmOpcode};

  void expandIdxImm(ContextIndexImmediate Context, MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandBitwiseImm16(ContextImmediate Context, unsigned OpcA, unsigned OpcB, MachineIRBuilder &Builder, MachineInstr &MI) const;
  void expandBitwiseMem16(ContextIndexImmediate Context, MachineIRBuilder &Builder, MachineInstr &MI) const;

  struct ContextIndexRegister {
    DenseMap<RegPlusReg, unsigned> *Opcode;
  };

  ContextIndexRegister AddIdxReg = {&AddIdxRegOpcode};
  ContextIndexRegister SubIdxReg = {&SubIdxRegOpcode};
  ContextIndexRegister ANDIdxReg = {&ANDIdxRegOpcode};
  ContextIndexRegister ORIdxReg = {&ORIdxRegOpcode};
  ContextIndexRegister XORIdxReg = {&XORIdxRegOpcode};

  void expandIdxReg(ContextIndexRegister Context, MachineIRBuilder &Builder, MachineInstr &MI) const;

  //  DenseMap<Register, unsigned> NegRegOpcode;

  static int offsetSizeInBits(MachineOperand &OffsetOp);

  bool isJumpTableBranch(const MachineBasicBlock::instr_iterator &I) const;
  bool isIndirBranch(const MachineBasicBlock::instr_iterator &I) const;
  bool isCondBranch(const MachineBasicBlock::instr_iterator &I) const;
  bool isUnCondBranch(const MachineBasicBlock::instr_iterator &I) const;
  MachineBasicBlock *getBB(const MachineBasicBlock::instr_iterator &I) const;
};

namespace MC6809 {

enum AddressSpace { AS_Memory, AS_DirectPage, NumAddrSpaces };

/// Bug #387: target-index kinds. A frame access in a static-stack function
/// is lowered to a TI_STATIC_STACK target index carrying the per-function
/// byte offset; MC6809StaticStackAlloc rewrites it to a GlobalAddress once
/// the whole-program static-stack layout is known.
enum TargetIndex {
  TI_STATIC_STACK,
};

MC6809CC::CondCode getBranchConditionForPredicate(CmpInst::Predicate Pred, bool &IsSigned);

enum TOF {
  MO_NO_FLAGS = 0,
  MO_LO,
  MO_HI,
  MO_HI_JT,
  MO_OS9_DATA,
  MO_OS9_BSS,
};

/// emitFrameOffset - Emit instructions as needed to set DestReg to SrcReg
/// plus Offset.  This is intended to be used from within the prolog/epilog
/// insertion (PEI) pass, where a virtual scratch register may be allocated
/// if necessary, to be replaced by the scavenger at the end of PEI.
void emitFrameOffset(MachineBasicBlock &MBB, MachineBasicBlock::iterator MBBI, const DebugLoc &DL, unsigned DestReg, unsigned SrcReg, StackOffset Offset, const TargetInstrInfo *TII, MachineInstr::MIFlag = MachineInstr::NoFlags);

/// Add the implicit defs and uses MI's description declares that MI lacks.
/// `MI.setDesc` keeps the old operand list, so an instruction rebuilt in
/// place would claim to touch nothing but what the old one said (a reload
/// turned into LDX without its N/Z defs looked flag-transparent to the
/// compare-with-zero elision, which then let it sit between a flag producer
/// and its branch); `addImplicitDefUseOperands` would double any the old
/// description had. Defs added are dead when DeadDefs is set -- as
/// instruction selection makes them, with nothing yet reading the flags.
void addMissingImplicitOperands(MachineInstr &MI, bool DeadDefs = false);

/// What the code after an instruction does with the flags it leaves.
struct FlagUse {
  /// The flags something tests before anything sets them again: for a
  /// conditional branch, the ones its condition tests.
  unsigned Tested = 0;
  /// Those, and the flags an instruction lists as read without testing them
  /// (`bmi` lists Z and V beside N). They need not hold the right value, but
  /// must have been set by something.
  unsigned Named = 0;
};

/// Of the flags \p MI lists as read, the ones it tests: a conditional
/// branch, or a pseudo that takes a compare's result, lists more than its
/// condition tests.
unsigned flagsTestedBy(const MachineInstr &MI);

/// The four arithmetic flags, each with its bit in a MC6809CC::Flags set.
extern const std::pair<MCRegister, unsigned> FlagRegs[4];

/// What is done, after \p MI, with the flags as \p MI leaves them: in its
/// block, and beyond it by what the successors have live in.
FlagUse flagUseAfter(MachineBasicBlock &MBB, MachineInstr &MI, const TargetRegisterInfo &TRI);

} // namespace MC6809

} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809INSTRINFO_H
