//===-- MC6809Combiner.cpp - MC6809 GlobalIsel Combiner -------------------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file declares the MC6809 global machine instruction combiner.
//
// This runs between phases of the GlobalISel process to optimize away
// inefficient patterns discovered in the global machine instructions.
//
//===----------------------------------------------------------------------===//

#include "MC6809Combiner.h"

#include "MC6809.h"
#include "MC6809LegalizerInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/Analysis/AliasAnalysis.h"
#include "llvm/CodeGen/GlobalISel/CSEInfo.h"
#include "llvm/CodeGen/GlobalISel/Combiner.h"
#include "llvm/CodeGen/GlobalISel/CombinerHelper.h"
#include "llvm/CodeGen/GlobalISel/CombinerInfo.h"
#include "llvm/CodeGen/GlobalISel/GIMatchTableExecutor.h"
#include "llvm/CodeGen/GlobalISel/GIMatchTableExecutorImpl.h"
#include "llvm/CodeGen/GlobalISel/GISelChangeObserver.h"
#include "llvm/CodeGen/GlobalISel/GenericMachineInstrs.h"
#include "llvm/CodeGen/GlobalISel/LegalizerHelper.h"
#include "llvm/CodeGen/GlobalISel/MIPatternMatch.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/GlobalISel/Utils.h"
#include "llvm/CodeGen/MachineDominators.h"
#include "llvm/CodeGen/MachineFunction.h"
#include "llvm/CodeGen/MachineFunctionPass.h"
#include "llvm/CodeGen/MachineInstr.h"
#include "llvm/CodeGen/MachineRegisterInfo.h"
#include "llvm/CodeGen/TargetInstrInfo.h"
#include "llvm/CodeGen/TargetOpcodes.h"
#include "llvm/CodeGen/TargetPassConfig.h"
#include "llvm/IR/Function.h"
#include "llvm/IR/PatternMatch.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Target/TargetMachine.h"

#define GET_GICOMBINER_DEPS
#include "MC6809GenGICombiner.inc"
#undef GET_GICOMBINER_DEPS

#define DEBUG_TYPE "mc6809-combiner"


using namespace llvm;

namespace {

#define GET_GICOMBINER_TYPES
#include "MC6809GenGICombiner.inc"
#undef GET_GICOMBINER_TYPES

class MC6809CombinerImpl : public Combiner {
protected:
  // TODO: Make CombinerHelper methods const.
  mutable CombinerHelper Helper;
  const MC6809CombinerImplRuleConfig &RuleConfig;
  AAResults *AA;

public:
  MC6809CombinerImpl(MachineFunction &MF, CombinerInfo &CInfo, const TargetPassConfig *TPC, bool IsPreLegalize, GISelValueTracking &VT, GISelCSEInfo *CSEInfo, const MC6809CombinerImplRuleConfig &RuleConfig, const MC6809Subtarget &STI,
                     MachineDominatorTree *MDT, const LegalizerInfo *LI, AAResults *AA);

  static const char *getName() { return "MC6809Combiner"; }

  bool tryCombineAll(MachineInstr &I) const override;

  // G_PTR_ADD (GLOBAL_VALUE @x + y_const), z_const =>
  // GLOBAL_VALUE @x + (y_const + z_const)
  bool matchFoldGlobalOffset(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const;
  // G_PTR_ADD (GLOBAL_VALUE @x + y_const), z_const =>
  // GLOBAL_VALUE @x + (y_const + z_const)
  void applyFoldGlobalOffset(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const;
  bool matchFoldGlobalOffsetInt(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const;
  bool worthFoldingGlobalOffset(const MachineInstr &GlobalBase, int64_t NewOffset) const;

  // Whether MI adds to the step of a pointer carried round a loop.
  bool addsToLoopStep(const MachineInstr &MI) const;

  bool matchLoadAddressIntoAccumulator(MachineInstr &MI) const;
  void applyLoadAddressIntoAccumulator(MachineInstr &MI) const;

  bool matchLoadPartOfValue(MachineInstr &MI, BuildFnTy &MatchInfo) const;
  bool matchLoadWordsOfLong(MachineInstr &MI, BuildFnTy &MatchInfo) const;
  bool matchStoreWordsOfLong(MachineInstr &MI, BuildFnTy &MatchInfo) const;

  bool matchExtendThroughPhisWhereFolded(MachineInstr &MI, MachineInstr *&ExtMI) const;

  bool matchExtractLowBit(MachineInstr &MI, MachineInstr *&Shift) const;
  void applyExtractLowBit(MachineInstr &MI, MachineInstr *&Shift) const;

  bool matchUAddO1(MachineInstr &MI) const;
  void applyUAddO1(MachineInstr &MI) const;

  bool matchCMPZZero(MachineInstr &MI, MachineOperand *&Zero) const;
  void applyCMPZZero(MachineInstr &MI, MachineOperand *&Zero) const;

  // G_LOAD/G_STORE pair => G_MEMCPY_INLINE
  bool matchLoadStoreToMemcpy(MachineInstr &MI, GLoad *&Load) const;
  void applyLoadStoreToMemcpy(MachineInstr &MI, GLoad *&Load) const;

  // G_STORE => G_MEMSET
  bool matchStoreToMemset(MachineInstr &MI, uint8_t &Value) const;
  void applyStoreToMemset(MachineInstr &MI, uint8_t &Value) const;

  bool matchFoldAddE(MachineInstr &MI, BuildFnTy &MatchInfo) const;
  bool matchFoldSbc(MachineInstr &MI, BuildFnTy &MatchInfo) const;
  bool matchFoldShift(MachineInstr &MI, BuildFnTy &MatchInfo) const;

  bool matchShiftUnusedCarryIn(MachineInstr &MI, BuildFnTy &MatchInfo) const;

  // Bug #247: Narrow `G_TRUNC s32 (G_MUL s64 X, K)` -> `G_MUL s32 trunc(X), trunc(K)`
  // when K's high 32 bits are zero. The i64 mul lowers to __muldi3 which
  // (under LTO -O2 cross-TU inlining + HD6309 codegen) hits a wrong-answer
  // bug; the i32 mul lowers via a much smaller __mulsi3 path that doesn't.
  bool matchNarrowMulI64TruncToI32(MachineInstr &MI, BuildFnTy &MatchInfo) const;

  APInt getDemandedBits(Register R) const;
  APInt getDemandedBits(Register R, DenseMap<Register, APInt> &Cache) const;

private:
#define GET_GICOMBINER_CLASS_MEMBERS
#include "MC6809GenGICombiner.inc"
#undef GET_GICOMBINER_CLASS_MEMBERS
};
} // end anonymous namespace

#define GET_GICOMBINER_IMPL
#include "MC6809GenGICombiner.inc"
#undef GET_GICOMBINER_IMPL

MC6809CombinerImpl::MC6809CombinerImpl(MachineFunction &MF, CombinerInfo &CInfo, const TargetPassConfig *TPC, bool IsPreLegalize, GISelValueTracking &VT, GISelCSEInfo *CSEInfo, const MC6809CombinerImplRuleConfig &RuleConfig, const MC6809Subtarget &STI,
                                       MachineDominatorTree *MDT, const LegalizerInfo *LI, AAResults *AA)
    : Combiner(MF, CInfo, &VT, CSEInfo), Helper(Observer, B, IsPreLegalize, &VT, MDT, LI), RuleConfig(RuleConfig), AA(AA),
#define GET_GICOMBINER_CONSTRUCTOR_INITS
#include "MC6809GenGICombiner.inc"
#undef GET_GICOMBINER_CONSTRUCTOR_INITS
{
}

// An object's address plus a constant is as much a link-time constant as the
// address, and an access to it can name it outright (`ldd sym+2`) instead of
// loading the address and indexing from it (`ldx #sym ; ldd 2,x`). Whether
// that is the better code depends on what else wants the address.
//
// In the direct page it always is: direct mode is two bytes and four cycles
// an access, less than any indexed form, and the alternative there is to
// build the address at run time from the page's base. The offset must stay
// inside the object, so that the address stays in the page.
//
// Elsewhere the address in an index register serves every access after the
// first for two bytes, against three extended and four PC-relative. So the
// constant is folded only when the function forms few such addresses from
// this global, and wants the global's own address for nothing but loading
// and storing: then no index register need hold it at all. Up to two
// offsets, the folded code is no larger and no slower in either mode; from
// three it is larger when PC-relative.
bool MC6809CombinerImpl::worthFoldingGlobalOffset(const MachineInstr &GlobalBase, int64_t NewOffset) const {
  const MachineOperand &BaseGV = GlobalBase.getOperand(1);
  const auto *GVar = dyn_cast<GlobalVariable>(BaseGV.getGlobal());
  if (BaseGV.getGlobal()->getAddressSpace() == MC6809::AS_DirectPage) {
    if (!GVar || !GVar->getValueType()->isSized())
      return false;
    uint64_t Size = GVar->getParent()->getDataLayout().getTypeAllocSize(GVar->getValueType());
    return NewOffset >= 0 && static_cast<uint64_t>(NewOffset) < Size;
  }

  unsigned Offsets = 0;
  for (const MachineInstr &Use : MRI.use_nodbg_instructions(GlobalBase.getOperand(0).getReg())) {
    switch (Use.getOpcode()) {
    case TargetOpcode::G_LOAD:
      break;
    case TargetOpcode::G_STORE:
      // As the address, not the value stored.
      if (Use.getOperand(0).getReg() == GlobalBase.getOperand(0).getReg())
        return false;
      break;
    case TargetOpcode::G_PTR_ADD:
      if (!getIConstantVRegValWithLookThrough(Use.getOperand(2).getReg(), MRI))
        return false;
      ++Offsets;
      break;
    default:
      return false;
    }
  }
  return Offsets <= 2;
}

// G_PTR_ADD (GLOBAL_VALUE @x + y_const), z_const =>
// GLOBAL_VALUE @x + (y_const + z_const)
// `(p + 4) + 1` is `p + 5` to the generic rules, one add for two. Where
// `p + 4` is the step of a pointer carried round a loop it is made all the
// same, so nothing is saved, and the new add reads `p`, which died at the
// step: the pointer as it was before each step then has to be kept beside
// the stepped one, a copy every time round. An add to such a step is left
// on it.
bool MC6809CombinerImpl::addsToLoopStep(const MachineInstr &MI) const {
  const Register Stepped = MI.getOperand(1).getReg();
  const MachineInstr *Step = MRI.getVRegDef(Stepped);
  if (!Step || Step->getOpcode() != TargetOpcode::G_PTR_ADD)
    return false;
  const MachineInstr *Carried = MRI.getVRegDef(Step->getOperand(1).getReg());
  if (!Carried || !Carried->isPHI())
    return false;
  return any_of(Carried->uses(), [&](const MachineOperand &MO) { return MO.isReg() && MO.getReg() == Stepped; });
}

bool MC6809CombinerImpl::matchFoldGlobalOffset(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const {
  const auto &Add = cast<GPtrAdd>(MI);
  using namespace TargetOpcode;

  MachineInstr *GlobalBase = getOpcodeDef(G_GLOBAL_VALUE, Add.getBaseReg(), MRI);
  auto ConstOffset = getIConstantVRegValWithLookThrough(Add.getOffsetReg(), MRI);

  if (!GlobalBase || !ConstOffset)
    return false;
  const MachineOperand *BaseGV = &GlobalBase->getOperand(1);
  int64_t NewOffset = BaseGV->getOffset() + ConstOffset->Value.getSExtValue();
  if (!worthFoldingGlobalOffset(*GlobalBase, NewOffset))
    return false;
  MatchInfo = {BaseGV, NewOffset};
  return true;
}

// G_INTTOPTR (G_ADD (G_PTRTOINT (GLOBAL_VALUE @x + y_const)), z_const) =>
// GLOBAL_VALUE @x + (y_const + z_const), for a direct-page @x. This is what
// legalization leaves of a G_PTR_ADD on a one-byte pointer.
bool MC6809CombinerImpl::matchFoldGlobalOffsetInt(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const {
  using namespace TargetOpcode;
  LLT PtrTy = MRI.getType(MI.getOperand(0).getReg());
  if (!PtrTy.isPointer() || PtrTy.getAddressSpace() != MC6809::AS_DirectPage)
    return false;
  MachineInstr *Add = getOpcodeDef(G_ADD, MI.getOperand(1).getReg(), MRI);
  if (!Add)
    return false;
  // The constant may be on either side of the add.
  for (unsigned I : {1u, 2u}) {
    MachineInstr *ToInt = getOpcodeDef(G_PTRTOINT, Add->getOperand(I).getReg(), MRI);
    auto ConstOffset = getIConstantVRegValWithLookThrough(Add->getOperand(3 - I).getReg(), MRI);
    if (!ToInt || !ConstOffset)
      continue;
    MachineInstr *GlobalBase = getOpcodeDef(G_GLOBAL_VALUE, ToInt->getOperand(1).getReg(), MRI);
    if (!GlobalBase || GlobalBase->getOperand(1).getGlobal()->getAddressSpace() != MC6809::AS_DirectPage)
      continue;
    const MachineOperand *BaseGV = &GlobalBase->getOperand(1);
    // The byte arithmetic wraps; the offset is small and unsigned.
    int64_t NewOffset = BaseGV->getOffset() + ConstOffset->Value.getZExtValue();
    if (!worthFoldingGlobalOffset(*GlobalBase, NewOffset))
      continue;
    MatchInfo = {BaseGV, NewOffset};
    return true;
  }
  return false;
}

// The root (a G_PTR_ADD, or the G_INTTOPTR of the direct-page form) becomes
// the G_GLOBAL_VALUE itself.
void MC6809CombinerImpl::applyFoldGlobalOffset(MachineInstr &MI, std::pair<const MachineOperand *, int64_t> &MatchInfo) const {
  using namespace TargetOpcode;
  assert(MI.getOpcode() == G_PTR_ADD || MI.getOpcode() == G_INTTOPTR);
  const TargetInstrInfo &TII = B.getTII();
  // Copied now: the operand it points at may be this instruction's own.
  const GlobalValue *GV = MatchInfo.first->getGlobal();
  unsigned Flags = MatchInfo.first->getTargetFlags();
  Observer.changingInstr(MI);
  while (MI.getNumOperands() > 2)
    MI.removeOperand(MI.getNumOperands() - 1);
  MI.setDesc(TII.get(TargetOpcode::G_GLOBAL_VALUE));
  MI.getOperand(1).ChangeToGA(GV, MatchInfo.second, Flags);
  Observer.changedInstr(MI);
}

// The generic match, refused where a phi input is a load and the extension
// is a real one: there is no extending load for it to become.
bool MC6809CombinerImpl::matchExtendThroughPhisWhereFolded(MachineInstr &MI, MachineInstr *&ExtMI) const {
  if (!Helper.matchExtendThroughPhis(MI, ExtMI))
    return false;
  if (ExtMI->getOpcode() == TargetOpcode::G_ANYEXT)
    return true;
  const auto &Phi = cast<GPhi>(MI);
  for (unsigned I = 0; I < Phi.getNumIncomingValues(); ++I)
    if (getDefIgnoringCopies(Phi.getIncomingValue(I), MRI)->getOpcode() == TargetOpcode::G_LOAD)
      return false;
  return true;
}

// G_PTRTOINT (G_LOAD p0) => G_LOAD s16, when the load has no other use and
// the integer goes nowhere but D: the target of a jump made through D.
bool MC6809CombinerImpl::matchLoadAddressIntoAccumulator(MachineInstr &MI) const {
  Register Dst = MI.getOperand(0).getReg();
  Register Src = MI.getOperand(1).getReg();
  if (MRI.getType(Dst) != LLT::scalar(16) || MRI.getType(Src) != LLT::pointer(0, 16) || !MRI.hasOneNonDBGUse(Src))
    return false;
  const MachineInstr *Load = MRI.getVRegDef(Src);
  if (!Load || Load->getOpcode() != TargetOpcode::G_LOAD)
    return false;
  return !MRI.use_nodbg_empty(Dst) && all_of(MRI.use_nodbg_instructions(Dst), [](const MachineInstr &Use) { return Use.isCopy() && Use.getOperand(0).getReg() == MC6809::AD; });
}

void MC6809CombinerImpl::applyLoadAddressIntoAccumulator(MachineInstr &MI) const {
  MachineInstr &Load = *MRI.getVRegDef(MI.getOperand(1).getReg());
  MachineFunction &MF = *Load.getMF();
  const MachineMemOperand *MMO = *Load.memoperands_begin();
  Observer.changingInstr(Load);
  Load.getOperand(0).setReg(MI.getOperand(0).getReg());
  Load.setMemRefs(MF, {MF.getMachineMemOperand(MMO, MMO->getPointerInfo(), LLT::scalar(16))});
  Observer.changedInstr(Load);
  MI.eraseFromParent();
}

// G_TRUNC (G_LOAD), G_TRUNC (G_LSHR (G_LOAD), 8n) and a G_UNMERGE_VALUES
// (G_LOAD) of which one part is used => a load of that part alone, where the
// load has no other use. Otherwise all of the value is read and the part
// moved out of it: on the 6309, where a long is one register, `ldq 2,s ;
// tfr w,d ; tfr d,x` for a low word that is `ldx 4,s`; on either CPU a byte
// of a word through D. The narrow load stands where the wide one did, so
// what it reads is what that read.
bool MC6809CombinerImpl::matchLoadPartOfValue(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  Register Dst, Whole;
  unsigned ShiftBits = 0;
  SmallVector<Register, 8> UnusedParts;
  if (MI.getOpcode() == TargetOpcode::G_TRUNC) {
    Dst = MI.getOperand(0).getReg();
    Whole = MI.getOperand(1).getReg();
    // Through a right shift by whole bytes, of either kind: the bits kept
    // are all the value's own.
    const MachineInstr *Shift = MRI.getVRegDef(Whole);
    if (Shift && (Shift->getOpcode() == TargetOpcode::G_LSHR || Shift->getOpcode() == TargetOpcode::G_ASHR) && MRI.hasOneNonDBGUse(Whole)) {
      auto Amount = getIConstantVRegValWithLookThrough(Shift->getOperand(2).getReg(), MRI);
      if (!Amount)
        return false;
      ShiftBits = Amount->Value.getZExtValue();
      Whole = Shift->getOperand(1).getReg();
    }
  } else {
    // The one part of an unmerge that is used; part 0 is the lowest.
    const unsigned NumParts = MI.getNumOperands() - 1;
    Whole = MI.getOperand(NumParts).getReg();
    for (unsigned I = 0; I != NumParts; ++I) {
      Register Part = MI.getOperand(I).getReg();
      if (MRI.use_nodbg_empty(Part)) {
        UnusedParts.push_back(Part);
        continue;
      }
      if (Dst)
        return false;
      Dst = Part;
      ShiftBits = I * MRI.getType(Part).getSizeInBits();
    }
    if (!Dst)
      return false;
  }
  const LLT DstTy = MRI.getType(Dst), WholeTy = MRI.getType(Whole);
  if (!DstTy.isScalar() || !WholeTy.isScalar())
    return false;
  const unsigned DstBits = DstTy.getSizeInBits(), WholeBits = WholeTy.getSizeInBits();
  if ((DstBits != 8 && DstBits != 16 && DstBits != 32) || ShiftBits % 8 || WholeBits % 8 || ShiftBits + DstBits > WholeBits)
    return false;
  // Not a volatile load, whose width is part of what it does, nor one
  // through a direct-page pointer, a byte that takes no offset.
  auto *Load = dyn_cast_or_null<GLoad>(MRI.getVRegDef(Whole));
  if (!Load || !Load->isSimple() || !MRI.hasOneNonDBGUse(Whole) || Load->getMemSizeInBits().getValue() != WholeBits || MRI.getType(Load->getPointerReg()).getAddressSpace() != 0)
    return false;
  // After the legalizer the narrow load must be one the target has.
  if (!Helper.isPreLegalize() && DstBits == 32 && !MI.getMF()->getSubtarget<MC6809Subtarget>().has6309())
    return false;
  const bool BigEndian = MI.getMF()->getDataLayout().isBigEndian();
  const int64_t Offset = (BigEndian ? WholeBits - ShiftBits - DstBits : ShiftBits) / 8;
  MatchInfo = [=](MachineIRBuilder &B) {
    B.setInstrAndDebugLoc(*Load);
    Register Ptr = Load->getPointerReg();
    if (Offset)
      Ptr = B.buildPtrAdd(MRI.getType(Ptr), Ptr, B.buildConstant(LLT::scalar(16), Offset)).getReg(0);
    MachineFunction &MF = B.getMF();
    B.buildLoad(Dst, Ptr, *MF.getMachineMemOperand(&Load->getMMO(), Offset, DstTy));
    // The unmerge goes, and with it the parts only debug values named.
    for (Register Part : UnusedParts)
      MRI.markUsesInDebugValueAsUndef(Part);
  };
  return true;
}

// Whether MI is one link of a shift by one bit through the words of a long
// or a long long: a word shifted with the carry in and the carry out.
static bool isCarryShift(const MachineInstr &MI) { return MI.getOpcode() == MC6809::G_SHLE || MI.getOpcode() == MC6809::G_LSHRE; }

// G_UNMERGE_VALUES s16, s16 (G_LOAD s32) with each word read only by a link
// of a carry chain => a load of each word, on the 6309 after the legalizer
// (before it, and on the 6809, the legalizer does this itself). The two
// loads stand where the one did.
//
// Only for a carry chain, which wants each word in D in its turn and has
// no use for Q. Done for every long taken apart, it was measured: the 6309
// C library with floating point grew by 2.8 KB at -Os.
bool MC6809CombinerImpl::matchLoadWordsOfLong(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  if (Helper.isPreLegalize() || !MI.getMF()->getSubtarget<MC6809Subtarget>().has6309() || MI.getNumOperands() != 3)
    return false;
  const LLT S16 = LLT::scalar(16);
  Register Lo = MI.getOperand(0).getReg(), Hi = MI.getOperand(1).getReg(), Whole = MI.getOperand(2).getReg();
  if (MRI.getType(Lo) != S16 || MRI.getType(Whole) != LLT::scalar(32) || MRI.use_nodbg_empty(Lo) || MRI.use_nodbg_empty(Hi))
    return false;
  for (Register Word : {Lo, Hi})
    if (!all_of(MRI.use_nodbg_instructions(Word), isCarryShift))
      return false;
  auto *Load = dyn_cast_or_null<GLoad>(MRI.getVRegDef(Whole));
  if (!Load || !Load->isSimple() || !MRI.hasOneNonDBGUse(Whole) || Load->getMemSizeInBits().getValue() != 32 || MRI.getType(Load->getPointerReg()).getAddressSpace() != 0)
    return false;
  MatchInfo = [=](MachineIRBuilder &B) {
    B.setInstrAndDebugLoc(*Load);
    MachineFunction &MF = B.getMF();
    Register Ptr = Load->getPointerReg();
    // The high word is at the lower address.
    B.buildLoad(Hi, Ptr, *MF.getMachineMemOperand(&Load->getMMO(), 0, S16));
    Register LoPtr = B.buildPtrAdd(MRI.getType(Ptr), Ptr, B.buildConstant(S16, 2)).getReg(0);
    B.buildLoad(Lo, LoPtr, *MF.getMachineMemOperand(&Load->getMMO(), 2, S16));
  };
  return true;
}

// G_STORE (G_MERGE_VALUES s16, s16) => a store of each word, under the same
// conditions, where the merged value has no other use and each word comes
// from a link of a carry chain.
bool MC6809CombinerImpl::matchStoreWordsOfLong(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  if (Helper.isPreLegalize() || !MI.getMF()->getSubtarget<MC6809Subtarget>().has6309())
    return false;
  auto &Store = cast<GStore>(MI);
  Register Whole = Store.getValueReg();
  if (!Store.isSimple() || MRI.getType(Whole) != LLT::scalar(32) || Store.getMemSizeInBits().getValue() != 32 || MRI.getType(Store.getPointerReg()).getAddressSpace() != 0 || !MRI.hasOneNonDBGUse(Whole))
    return false;
  const MachineInstr *Merge = MRI.getVRegDef(Whole);
  const LLT S16 = LLT::scalar(16);
  if (!Merge || Merge->getOpcode() != TargetOpcode::G_MERGE_VALUES || Merge->getNumOperands() != 3 || MRI.getType(Merge->getOperand(1).getReg()) != S16)
    return false;
  Register Lo = Merge->getOperand(1).getReg(), Hi = Merge->getOperand(2).getReg();
  for (Register Word : {Lo, Hi})
    if (const MachineInstr *Def = MRI.getVRegDef(Word); !Def || !isCarryShift(*Def))
      return false;
  MatchInfo = [=, &Store](MachineIRBuilder &B) {
    MachineFunction &MF = B.getMF();
    Register Ptr = Store.getPointerReg();
    B.buildStore(Hi, Ptr, *MF.getMachineMemOperand(&Store.getMMO(), 0, S16));
    Register LoPtr = B.buildPtrAdd(MRI.getType(Ptr), Ptr, B.buildConstant(S16, 2)).getReg(0);
    B.buildStore(Lo, LoPtr, *MF.getMachineMemOperand(&Store.getMMO(), 2, S16));
  };
  return true;
}

bool MC6809CombinerImpl::matchExtractLowBit(MachineInstr &MI, MachineInstr *&Shift) const {
  using namespace MIPatternMatch;
  Register Src;
  if (MI.getOpcode() == MC6809::G_TRUNC) {
    if (MRI.getType(MI.getOperand(0).getReg()) != LLT::scalar(1))
      return false;
    Src = MI.getOperand(1).getReg();
    Register NewSrc;
    if (mi_match(Src, MRI, m_GAnd(m_Reg(NewSrc), MIPatternMatch::m_SpecificICst(1))))
      Src = NewSrc;
  } else {
    assert(MI.getOpcode() == MC6809::G_ICMP);
    ICmpInst::Predicate Pred;
    if (!mi_match(MI.getOperand(0).getReg(), MRI, m_GICmp(m_Pred(Pred), m_GAnd(m_Reg(Src), MIPatternMatch::m_SpecificICst(1)), MIPatternMatch::m_SpecificICst(0))))
      return false;
    // The NE case handled automatically via an optimization that converts it to
    // a G_TRUNC.
    if (Pred != CmpInst::ICMP_EQ)
      return false;
  }

  for (MachineInstr &RefMI : MRI.reg_nodbg_instructions(Src)) {
    if (RefMI.getOpcode() != MC6809::G_LSHR)
      continue;
    if (RefMI.getOperand(1).getReg() != Src)
      continue;
    auto ConstAmt = getIConstantVRegValWithLookThrough(RefMI.getOperand(2).getReg(), MRI);
    if (!ConstAmt || !ConstAmt->Value.isOne())
      continue;
    if (!Helper.dominates(RefMI, MI) && !Helper.dominates(MI, RefMI))
      continue;
    Shift = &RefMI;
    return true;
  }

  return false;
}

void MC6809CombinerImpl::applyExtractLowBit(MachineInstr &MI, MachineInstr *&Shift) const {
  assert(Shift->getOpcode() == MC6809::G_LSHR);
  LLT S1 = LLT::scalar(1);

  bool Negate = MI.getOpcode() == MC6809::G_ICMP && MI.getOperand(1).getPredicate() == CmpInst::ICMP_EQ;

  if (Helper.dominates(*Shift, MI)) {
    B.setInstrAndDebugLoc(*Shift);
  } else {
    assert(Helper.dominates(MI, *Shift));
    B.setInstrAndDebugLoc(MI);
  }

  auto EvenShift = B.buildInstr(MC6809::G_LSHRE, {Shift->getOperand(0), S1}, {Shift->getOperand(1), B.buildConstant(S1, 0)});
  if (Negate)
    B.buildNot(MI.getOperand(0).getReg(), EvenShift.getReg(1));
  else
    B.buildCopy(MI.getOperand(0).getReg(), EvenShift.getReg(1));
  MC6809LegalizerInfo Legalizer(B.getMF().getSubtarget<MC6809Subtarget>());
  LegalizerHelper LegalizerHelper(B.getMF(), Legalizer, Observer, B);
  B.setInstrAndDebugLoc(*EvenShift);
  if (!Legalizer.legalizeLshrEShlE(LegalizerHelper, MRI, *EvenShift))
    llvm_unreachable("Failed to legalize shift.");
  Shift->eraseFromParent();
  MI.eraseFromParent();
}

// Use of the overflow flag from an increment is better done on the 6502 by
// comparing the result to zero, since this allows increment and decrement
// operators instead of just ADC.
bool MC6809CombinerImpl::matchUAddO1(MachineInstr &MI) const {
  if (MI.getOpcode() != MC6809::G_UADDO)
    return false;
  std::optional<ValueAndVReg> Val = getIConstantVRegValWithLookThrough(MI.getOperand(3).getReg(), MRI);
  if (!Val || !Val->Value.isOne())
    return false;
  return true;
}

void MC6809CombinerImpl::applyUAddO1(MachineInstr &MI) const {
  LLT Ty = MRI.getType(MI.getOperand(0).getReg());
  B.setInstrAndDebugLoc(MI);
  B.buildAdd(MI.getOperand(0), MI.getOperand(2), MI.getOperand(3));
  B.buildICmp(CmpInst::ICMP_EQ, MI.getOperand(1), MI.getOperand(0), B.buildConstant(Ty, 0));
  MI.eraseFromParent();
}

static bool isRepeatingBytePattern(uint64_t Value, uint32_t Bytes) {
  // Support variants like 0x01010101, 0x02020202...
  for (uint32_t I = 1; I < Bytes; I++) {
    if (((Value >> (I * 8)) & 0xFF) != (Value & 0xFF)) {
      return false;
    }
  }
  return true;
}

// G_LOAD/G_STORE pair => G_MEMCPY_INLINE
bool MC6809CombinerImpl::matchLoadStoreToMemcpy(MachineInstr &MI, GLoad *&Load) const {
  const auto *Store = dyn_cast<GStore>(&MI);
  if (!Store)
    return false;

  Load = dyn_cast_or_null<GLoad>(MI.getPrevNode());
  if (!Load)
    return false;
  if (Load->getDstReg() != Store->getValueReg())
    return false;
  if (!Load->isUnordered() || !Store->isUnordered())
    return false;
  if (MI.mayAlias(AA, *Load, true))
    return false;

  return true;
}

void MC6809CombinerImpl::applyLoadStoreToMemcpy(MachineInstr &MI, GLoad *&Load) const {
  const auto &Store = cast<GStore>(MI);
  B.setInstrAndDebugLoc(MI);

  B.buildInstr(MC6809::G_MEMCPY_INLINE, {}, {Store.getPointerReg(), Load->getPointerReg(), B.buildConstant(LLT::scalar(16), MRI.getType(Store.getValueReg()).getSizeInBytes())}).addMemOperand(&Store.getMMO()).addMemOperand(&Load->getMMO());

  MI.eraseFromParent();
}

// G_STORE => G_MEMSET (large constant stores of repeating bytes)
bool MC6809CombinerImpl::matchStoreToMemset(MachineInstr &MI, uint8_t &Value) const {
  const auto *Store = dyn_cast<GStore>(&MI);
  if (!Store)
    return false;

  LLT Ty = MRI.getType(Store->getValueReg());
  if (!Ty.isScalar())
    return false;

  uint32_t SrcBits = Ty.getSizeInBits();
  if ((SrcBits & 7) != 0 || SrcBits < 24)
    return false;

  uint32_t SrcBytes = SrcBits >> 3;
  auto SrcValue = getIConstantVRegValWithLookThrough(Store->getValueReg(), MRI);
  if (!SrcValue)
    return false;

  auto SrcUInt64 = SrcValue->Value.getZExtValue();
  if (!isRepeatingBytePattern(SrcUInt64, SrcBytes))
    return false;

  Value = SrcUInt64 & 0xFF;
  return true;
}

void MC6809CombinerImpl::applyStoreToMemset(MachineInstr &MI, uint8_t &Value) const {
  const auto &Store = cast<GStore>(MI);
  B.setInstrAndDebugLoc(MI);

  auto Length = MRI.getType(Store.getValueReg()).getSizeInBytes();

  B.buildInstr(MC6809::G_MEMSET, {}, {Store.getPointerReg(), B.buildConstant(LLT::scalar(8), Value), B.buildConstant(LLT::scalar(16), Length), UINT64_C(0)}).addMemOperand(&Store.getMMO());

  MI.eraseFromParent();
}

bool MC6809CombinerImpl::matchFoldAddE(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  auto LHS = getIConstantVRegValWithLookThrough(MI.getOperand(2).getReg(), MRI);
  if (!LHS)
    return false;
  auto RHS = getIConstantVRegValWithLookThrough(MI.getOperand(3).getReg(), MRI);
  if (!RHS)
    return false;
  auto CIn = getIConstantVRegValWithLookThrough(MI.getOperand(4).getReg(), MRI);
  if (!CIn)
    return false;

  bool Overflow;
  APInt Result;
  if (MI.getOpcode() == MC6809::G_UADDE) {
    Result = LHS->Value.uadd_ov(RHS->Value, Overflow);
    bool O;
    Result = Result.uadd_ov(CIn->Value.zext(Result.getBitWidth()), O);
    Overflow |= O;
  } else {
    Result = LHS->Value.sadd_ov(RHS->Value, Overflow);
    bool O;
    Result = Result.sadd_ov(CIn->Value.zext(Result.getBitWidth()), O);
    Overflow |= O;
  }

  Register Dst = MI.getOperand(0).getReg();
  Register COut = MI.getOperand(1).getReg();
  MatchInfo = [=](MachineIRBuilder &B) {
    B.buildConstant(Dst, Result);
    B.buildConstant(COut, Overflow);
  };
  return true;
}

bool MC6809CombinerImpl::matchFoldSbc(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  auto LHS = getIConstantVRegValWithLookThrough(MI.getOperand(5).getReg(), MRI);
  if (!LHS)
    return false;
  auto RHS = getIConstantVRegValWithLookThrough(MI.getOperand(6).getReg(), MRI);
  if (!RHS)
    return false;
  auto CarryIn = getIConstantVRegValWithLookThrough(MI.getOperand(7).getReg(), MRI);
  if (!CarryIn)
    return false;

  APInt NotRHS = ~RHS->Value;

  bool CarryOut;
  APInt Result;
  Result = LHS->Value.uadd_ov(~RHS->Value, CarryOut);
  bool O;
  Result = Result.uadd_ov(CarryIn->Value.zext(Result.getBitWidth()), O);
  CarryOut |= O;

  bool Overflow = LHS->Value.isNegative() == !RHS->Value.isNegative() && Result.isNegative() != LHS->Value.isNegative();

  bool Negative = Result.isNegative();
  bool Zero = Result.isZero();

  Register Dst = MI.getOperand(0).getReg();
  Register C = MI.getOperand(1).getReg();
  Register N = MI.getOperand(2).getReg();
  Register V = MI.getOperand(3).getReg();
  Register Z = MI.getOperand(4).getReg();
  MatchInfo = [=](MachineIRBuilder &B) {
    B.buildConstant(Dst, Result);
    B.buildConstant(C, CarryOut);
    B.buildConstant(N, Negative);
    B.buildConstant(V, Overflow);
    B.buildConstant(Z, Zero);
  };
  return true;
}

bool MC6809CombinerImpl::matchFoldShift(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  auto Val = getIConstantVRegValWithLookThrough(MI.getOperand(2).getReg(), MRI);
  if (!Val)
    return false;
  // A byte, or one word of a long shifted by one bit.
  const unsigned Bits = Val->Value.getBitWidth();
  auto CarryIn = getIConstantVRegValWithLookThrough(MI.getOperand(3).getReg(), MRI);
  if (!CarryIn)
    return false;

  bool CarryOut;
  APInt Result;

  if (MI.getOpcode() == MC6809::G_LSHRE) {
    CarryOut = Val->Value[0];
    Result = Val->Value.lshr(1) | CarryIn->Value.zext(Bits).shl(Bits - 1);
  } else {
    CarryOut = Val->Value.isSignBitSet();
    Result = Val->Value.shl(1) | CarryIn->Value.zext(Bits);
  }

  Register Dst = MI.getOperand(0).getReg();
  Register C = MI.getOperand(1).getReg();
  MatchInfo = [=](MachineIRBuilder &B) {
    B.buildConstant(Dst, Result);
    B.buildConstant(C, CarryOut);
  };
  return true;
}

bool MC6809CombinerImpl::matchShiftUnusedCarryIn(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  const auto ConstCarryIn = getIConstantVRegValWithLookThrough(MI.getOperand(3).getReg(), MRI);
  if (ConstCarryIn && ConstCarryIn->Value.isZero())
    return false;

  APInt DemandedBits = getDemandedBits(MI.getOperand(0).getReg());
  if (MI.getOpcode() == MC6809::G_LSHRE) {
    if (DemandedBits.isSignBitSet())
      return false;
  } else {
    if (DemandedBits[0])
      return false;
  }

  MatchInfo = [=, &MI](MachineIRBuilder &B) {
    Observer.changingInstr(MI);
    MI.getOperand(3).setReg(B.buildConstant(LLT::scalar(1), 0).getReg(0));
    Observer.changedInstr(MI);
  };
  return true;
}

// Bug #247: narrow s64 → s32 for the
//
//   trunc s32 (add s64 (mul s64 X, K), Y)
//
// pattern when K is constant with high 32 bits zero. Mathematically:
//   low32((X * K) + Y) = low32(low32(X) * low32(K) + low32(Y))   when K < 2^32
//
// On MC6809, this swaps a __muldi3 + 8-byte i64 add chain for a __mulsi3 +
// 4-byte i32 add. The i64 path under LTO -O2 cross-TU inlining + heavy
// regalloc pressure on HD6309 produces wrong-answer code (the suspect
// late-InstCombine-induced shape from #247's bisect); the i32 path
// sidesteps it.
//
// Also matches the simpler `trunc s32 (mul s64 X, K)` shape (no add) for
// completeness.
bool MC6809CombinerImpl::matchNarrowMulI64TruncToI32(MachineInstr &MI, BuildFnTy &MatchInfo) const {
  if (!Helper.isPreLegalize())
    return false;
  if (MI.getOpcode() != MC6809::G_TRUNC)
    return false;
  Register Dst = MI.getOperand(0).getReg();
  Register Src = MI.getOperand(1).getReg();
  LLT DstTy = MRI.getType(Dst);
  LLT SrcTy = MRI.getType(Src);
  if (DstTy != LLT::scalar(32) || SrcTy != LLT::scalar(64))
    return false;
  if (!MRI.hasOneNonDBGUse(Src))
    return false;

  MachineInstr *Inner = MRI.getVRegDef(Src);
  if (!Inner)
    return false;

  // Look through one G_ADD to find the G_MUL.
  Register MulReg;
  Register OtherReg; // the addend (Y); empty if no add
  if (Inner->getOpcode() == MC6809::G_ADD) {
    Register A = Inner->getOperand(1).getReg();
    Register B = Inner->getOperand(2).getReg();
    MachineInstr *AD = MRI.getVRegDef(A);
    MachineInstr *BD = MRI.getVRegDef(B);
    if (AD && AD->getOpcode() == MC6809::G_MUL && MRI.hasOneNonDBGUse(A)) {
      MulReg = A;
      OtherReg = B;
    } else if (BD && BD->getOpcode() == MC6809::G_MUL && MRI.hasOneNonDBGUse(B)) {
      MulReg = B;
      OtherReg = A;
    } else {
      return false;
    }
  } else if (Inner->getOpcode() == MC6809::G_MUL) {
    MulReg = Src;
  } else {
    return false;
  }

  MachineInstr *MulMI = MRI.getVRegDef(MulReg);
  Register MulLhs = MulMI->getOperand(1).getReg();
  Register MulRhs = MulMI->getOperand(2).getReg();
  auto RhsConst = getIConstantVRegValWithLookThrough(MulRhs, MRI);
  if (!RhsConst)
    return false;
  // Require K's high 32 bits to be zero — otherwise narrowing would change
  // the low 32 bits of the product (high half of K cross-multiplies in).
  APInt K = RhsConst->Value;
  if (K.getActiveBits() > 32)
    return false;
  uint64_t KLow = K.getZExtValue() & 0xFFFFFFFFULL;

  // C++17: [=] implicitly captures *this when needed.  The explicit
  // ", this" spelling is a C++20 extension and trips -Wc++20-extensions
  // on the project's current standard.
  MatchInfo = [=](MachineIRBuilder &B) {
    LLT S32 = LLT::scalar(32);
    auto NarrowLhs = B.buildTrunc(S32, MulLhs);
    auto NarrowK = B.buildConstant(S32, KLow);
    if (OtherReg) {
      auto NarrowMul = B.buildMul(S32, NarrowLhs, NarrowK);
      auto NarrowOther = B.buildTrunc(S32, OtherReg);
      B.buildAdd(Dst, NarrowMul, NarrowOther);
    } else {
      B.buildMul(Dst, NarrowLhs, NarrowK);
    }
  };
  return true;
}

APInt MC6809CombinerImpl::getDemandedBits(Register R) const {
  DenseMap<Register, APInt> Cache;
  return getDemandedBits(R, Cache);
}

APInt MC6809CombinerImpl::getDemandedBits(Register R, DenseMap<Register, APInt> &Cache) const {
  auto It = Cache.find(R);
  if (It != Cache.end())
    return It->second;

  uint64_t Size = MRI.getType(R).getSizeInBits();

  APInt DemandedBits = APInt::getZero(Size);
  for (const MachineOperand &Use : MRI.use_nodbg_operands(R)) {
    const MachineInstr &MI = *Use.getParent();
    switch (MI.getOpcode()) {
    default:
      DemandedBits = APInt::getAllOnes(Size);
      break;
    case MC6809::G_AND: {
      APInt Zeroes = VT->getKnownZeroes(MI.getOperand(Use.getOperandNo() == 1 ? 2 : 1).getReg());
      DemandedBits |= ~Zeroes;
      break;
    }
    case MC6809::G_OR: {
      APInt Ones = VT->getKnownOnes(MI.getOperand(Use.getOperandNo() == 1 ? 2 : 1).getReg());
      DemandedBits |= ~Ones;
      break;
    }
    case MC6809::G_LSHRE: {
      APInt DstDemandedBits = getDemandedBits(MI.getOperand(0).getReg());
      if (Use.getOperandNo() == 2) {
        APInt CarryOutDemanded = getDemandedBits(MI.getOperand(1).getReg());
        DemandedBits |= DstDemandedBits << 1 | CarryOutDemanded.zext(8);
      } else {
        assert(Use.getOperandNo() == 3);
        DemandedBits |= DstDemandedBits.lshr(7).trunc(1);
      }
      break;
    }
    case MC6809::G_SHLE: {
      APInt DstDemandedBits = getDemandedBits(MI.getOperand(0).getReg());
      if (Use.getOperandNo() == 2) {
        APInt CarryOutDemanded = getDemandedBits(MI.getOperand(1).getReg());
        DemandedBits |= DstDemandedBits.lshr(1) | (CarryOutDemanded.zext(8) << 7);
      } else {
        assert(Use.getOperandNo() == 3);
        DemandedBits |= DstDemandedBits.trunc(1);
      }
      break;
    }
    }
    if (DemandedBits.isAllOnes())
      break;
  }
  Cache.try_emplace(R, DemandedBits);
  return DemandedBits;
}
namespace {

#define MC6809COMBINERHELPER_GENCOMBINERHELPER_CPP
#include "MC6809GenGICombiner.inc"
#undef MC6809COMBINERHELPER_GENCOMBINERHELPER_CPP

// Pass boilerplate
// ================

class MC6809Combiner : public MachineFunctionPass {
  MC6809CombinerImplRuleConfig RuleConfig;

public:
  static char ID;

  MC6809Combiner();

  StringRef getPassName() const override { return "MC6809Combiner"; }

  bool runOnMachineFunction(MachineFunction &MF) override;

  void getAnalysisUsage(AnalysisUsage &AU) const override;
};

} // end anonymous namespace

void MC6809Combiner::getAnalysisUsage(AnalysisUsage &AU) const {
  AU.addRequired<TargetPassConfig>();
  AU.setPreservesCFG();
  getSelectionDAGFallbackAnalysisUsage(AU);
  AU.addRequired<GISelValueTrackingAnalysisLegacy>();
  AU.addPreserved<GISelValueTrackingAnalysisLegacy>();
  AU.addRequired<MachineDominatorTreeWrapperPass>();
  AU.addPreserved<MachineDominatorTreeWrapperPass>();
  AU.addRequired<GISelCSEAnalysisWrapperPass>();
  AU.addPreserved<GISelCSEAnalysisWrapperPass>();
  AU.addRequired<AAResultsWrapperPass>();

  MachineFunctionPass::getAnalysisUsage(AU);
}

MC6809Combiner::MC6809Combiner() : MachineFunctionPass(ID) {
  initializeMC6809CombinerPass(*PassRegistry::getPassRegistry());
  // Honor -mc6809combiner-disable-rule / -mc6809combiner-only-enable-rule.
  // The generated RuleConfig exposes these options but they were never
  // parsed, so individual combine rules could not be toggled. Wiring this
  // up makes per-rule bisection possible (it was how Bug #333 was found).
  if (!RuleConfig.parseCommandLineOption())
    report_fatal_error("Invalid rule identifier passed to MC6809Combiner");
}

bool MC6809Combiner::runOnMachineFunction(MachineFunction &MF) {
  if (MF.getProperties().hasProperty(MachineFunctionProperties::Property::FailedISel))
    return false;

  auto &TPC = getAnalysis<TargetPassConfig>();

  // Enable CSE.
  GISelCSEAnalysisWrapper &Wrapper = getAnalysis<GISelCSEAnalysisWrapperPass>().getCSEWrapper();
  auto *CSEInfo = &Wrapper.get(TPC.getCSEConfig());

  const MC6809Subtarget &ST = MF.getSubtarget<MC6809Subtarget>();
  const auto *LI = ST.getLegalizerInfo();

  const Function &F = MF.getFunction();
  bool EnableOpt = MF.getTarget().getOptLevel() != CodeGenOptLevel::None && !skipFunction(F);
  bool IsPreLegalize = !MF.getProperties().hasProperty(MachineFunctionProperties::Property::Legalized);
  GISelValueTracking *VT = &getAnalysis<GISelValueTrackingAnalysisLegacy>().get(MF);
  MachineDominatorTree *MDT = &getAnalysis<MachineDominatorTreeWrapperPass>().getDomTree();
  AAResults *AA = &getAnalysis<AAResultsWrapperPass>().getAAResults();
  CombinerInfo CInfo(
      /*AllowIllegalOps*/ IsPreLegalize, /*ShouldLegalizeIllegal*/ false,
      /*LegalizerInfo*/ nullptr, EnableOpt, F.hasOptSize(), F.hasMinSize());
  MC6809CombinerImpl Impl(MF, CInfo, &TPC, IsPreLegalize, *VT, CSEInfo, RuleConfig, ST, MDT, LI, AA);
  return Impl.combineMachineInstrs();
}

char MC6809Combiner::ID = 0;
INITIALIZE_PASS_BEGIN(MC6809Combiner, DEBUG_TYPE, "Combine MC6809 machine instrs", false, false)
INITIALIZE_PASS_DEPENDENCY(TargetPassConfig)
INITIALIZE_PASS_DEPENDENCY(GISelValueTrackingAnalysisLegacy)
INITIALIZE_PASS_END(MC6809Combiner, DEBUG_TYPE, "Combine MC6809 machine instrs", false, false)

namespace llvm {
FunctionPass *createMC6809Combiner() { return new MC6809Combiner; }
} // namespace llvm
