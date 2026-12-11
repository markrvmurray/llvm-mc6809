//===-- MC6809CallLowering.cpp - MC6809 Call lowering -----------*- C++ -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file implements the lowering of LLVM calls to machine code calls for
// GlobalISel.
//
//===----------------------------------------------------------------------===//

#include "MC6809CallLowering.h"

#include "MC6809CallingConv.h"
#include "MC6809FrameLowering.h"
#include "MC6809MachineFunctionInfo.h"
#include "MC6809RegisterInfo.h"
#include "MC6809Subtarget.h"
#include "MCTargetDesc/MC6809MCTargetDesc.h"

#include "llvm/CodeGen/Analysis.h"
#include "llvm/CodeGen/CallingConvLower.h"
#include "llvm/CodeGen/FunctionLoweringInfo.h"
#include "llvm/CodeGen/GlobalISel/MachineIRBuilder.h"
#include "llvm/CodeGen/GlobalISel/Utils.h"
#include "llvm/CodeGen/MachineBasicBlock.h"
#include "llvm/CodeGen/MachineFrameInfo.h"
#include "llvm/CodeGen/MachineInstrBuilder.h"
#include "llvm/CodeGen/MachineMemOperand.h"
#include "llvm/CodeGen/TargetCallingConv.h"
#include "llvm/CodeGen/TargetFrameLowering.h"
#include "llvm/CodeGen/TargetOpcodes.h"
#include "llvm/CodeGen/TargetRegisterInfo.h"
#include "llvm/IR/CallingConv.h"
#include "llvm/IR/InstIterator.h"
#include "llvm/IR/Instructions.h"
#include "llvm/IR/IntrinsicInst.h"
#include "llvm/IR/Intrinsics.h"
#include "llvm/Support/CommandLine.h"
#include "llvm/Target/TargetMachine.h"
#include <memory>

using namespace llvm;

#define DEBUG_TYPE "mc6809-call-lowering"

static cl::opt<bool> EnableTailCalls("mc6809-tail-calls", cl::desc("Lower a call in tail position as a jump"), cl::init(true), cl::Hidden);

namespace {

struct MC6809ValueAssigner : CallLowering::ValueAssigner {

  /// Cached copy of the reserved register set for the current fn. These
  /// registers must be avoided when selecting registers for arguments.
  BitVector Reserved;

  /// Track whether we're inside a multi-piece split (e.g. i64 → 4×i16).
  /// determineAssignments sets isSplit on piece 0 and isSplitEnd on the
  /// last piece, but middle pieces get neither flag. We use this state
  /// to force middle pieces to the stack (gcc6809 ABI: all split pieces
  /// go on the stack, none in registers).
  bool InsideSplit = false;

  MC6809ValueAssigner(bool IsIncoming, MachineRegisterInfo &MRI, const MachineFunction &MF, bool IsReturn = false) : CallLowering::ValueAssigner(IsIncoming, IsReturn ? RetCC_MC6809 : CC_MC6809, CC_MC6809_VarArgs) {
    Reserved = MRI.getTargetRegisterInfo()->getReservedRegs(MF);
  }

  bool assignArg(unsigned ValNo, EVT OrigVT, MVT ValVT, MVT LocVT, CCValAssign::LocInfo LocInfo, const CallLowering::ArgInfo &Info, ISD::ArgFlagsTy Flags, CCState &State) override {
    // Ensure that reserved registers are not used in calling convention by
    // marking them as already allocated.
    for (Register R : Reserved.set_bits())
      State.AllocateReg(R);

    // gcc6809 byval convention: the struct's bytes are placed on the
    // outgoing arg stack as a contiguous block of ByValSize bytes,
    // bypassing IX entirely (the byval pointer is NOT passed in a
    // register; the bytes themselves are pushed). On the callee side
    // the formal pointer parameter resolves to a frame-index pointer
    // into that in-frame block.
    //
    // We intercept byval before the regular CC table because the .td
    // rules would otherwise route the byval ptr through CCIfPtr →
    // CCAssignToReg<[IX]>, which is the wrong layout.
    if (Flags.isByVal()) {
      unsigned ByValSize = Flags.getByValSize();
      // gcc6809 uses 1-byte alignment for everything on the stack
      // (STRUCTURE_SIZE_BOUNDARY 8 in m6809.h).
      Align ByValAlign(1);
      unsigned Offset = State.AllocateStack(ByValSize, ByValAlign);
      State.addLoc(CCValAssign::getMem(ValNo, ValVT, Offset, LocVT, CCValAssign::Full));
      StackSize = State.getStackSize();
      return false;
    }

    // Middle-piece fix: determineAssignments splits i64 into 4×i16
    // and sets isSplit on piece 0, isSplitEnd on piece 3, but pieces
    // 1 and 2 get neither flag. Without this fix, piece 1 grabs IX
    // (violating gcc6809 ABI where all split pieces go on the stack).
    // Track split state across assignArg calls and force middle
    // pieces to the stack by setting isSplit on them.
    if (Flags.isSplit())
      InsideSplit = true;
    else if (Flags.isSplitEnd())
      InsideSplit = false;
    else if (InsideSplit)
      Flags.setSplit(); // Middle piece — force to stack via CCIfSplit

    // gcc6809's __gcccall variadic ABI puts ALL args (including the
    // named ones like printf's fmt) on the stack. The variadic CC
    // table CC_MC6809_VarArgs is `CCAssignToStack<0,1>` for all
    // types — exactly the all-on-stack layout gcc6809 uses on both
    // the call site and the callee side. State.isVarArg() carries
    // the function-level variadic flag through from
    // determineAndHandleAssignments, so the call site / formal-args
    // path passes its `IsVarArg` flag and we just dispatch on it.
    if (getAssignFn(State.isVarArg())(ValNo, ValVT, LocVT, LocInfo, Flags, Info.Ty, State))
      return true;
    StackSize = State.getStackSize();
    return false;
  }
};

/// Handler to pass values outward to calls and return statements.
struct MC6809OutgoingValueHandler : CallLowering::OutgoingValueHandler {
  /// The instruction causing control flow to leave the current function. This
  /// instruction will be annotated with implicit use operands to record
  /// registers used to pass arguments.
  MachineInstrBuilder &MIB;

  MC6809OutgoingValueHandler(MachineIRBuilder &MIRBuilder, MachineInstrBuilder &MIB, MachineRegisterInfo &MRI) : OutgoingValueHandler(MIRBuilder, MRI), MIB(MIB) {}

  void assignValueToReg(Register ValVReg, Register PhysReg, const CCValAssign &VA, ISD::ArgFlagsTy Flags) override {
    // Ensure that the physical remains alive until control flow leaves the
    // current function.
    MIB.addUse(PhysReg, RegState::Implicit);
    Register ExtReg = extendRegister(ValVReg, VA);
    MIRBuilder.buildCopy(PhysReg, ExtReg);
  }

  void assignValueToAddress(Register ValVReg, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    MachineFunction &MF = MIRBuilder.getMF();
    // A stack slot is at least a byte, however narrow the IR type: an i1 has
    // been widened by now, and selection has no one-bit store.
    if (MemTy.getSizeInBits() < 8)
      MemTy = LLT::scalar(8);
    auto *MMO = MF.getMachineMemOperand(MPO, MachineMemOperand::MOStore, MemTy, inferAlignFromPtrInfo(MF, MPO));
    Register ExtReg = extendRegister(ValVReg, VA);
    MIRBuilder.buildStore(ExtReg, Addr, *MMO);
  }
};

struct MC6809OutgoingArgsHandler : MC6809OutgoingValueHandler {
  /// A VReg containing the value of the stack pointer right before control flow
  /// leaves the current function. The VReg is cached to avoid generating it
  /// more than once.
  Register SPReg = 0;

  MC6809OutgoingArgsHandler(MachineIRBuilder &MIRBuilder, MachineInstrBuilder &MIB, MachineRegisterInfo &MRI) : MC6809OutgoingValueHandler(MIRBuilder, MIB, MRI) {}

  Register getStackAddress(uint64_t Size, int64_t Offset, MachinePointerInfo &MPO, ISD::ArgFlagsTy Flags) override {
    // gcc6809 convention: i8 stack args occupy 1-byte slots (not
    // padded to a word). The CC table now uses CCAssignToStack<1,1>
    // for i8, so Offset already points at the value byte and no
    // adjustment is needed here.
    MPO = MachinePointerInfo::getStack(MIRBuilder.getMF(), Offset);

    LLT P = LLT::pointer(0, 16);

    if (!SPReg)
      SPReg = MIRBuilder.buildCopy(P, Register(MC6809::SS)).getReg(0);

    auto OffsetReg = MIRBuilder.buildConstant(LLT::scalar(16), Offset).getReg(0);
    return MIRBuilder.buildPtrAdd(P, SPReg, OffsetReg).getReg(0);
  }

  // Bring the base-class single-vreg overload into scope so the override
  // below can fall through to it for non-byval args.
  using MC6809OutgoingValueHandler::assignValueToAddress;

  // gcc6809 byval convention: the caller copies the struct's bytes
  // directly into the outgoing arg stack region. The byval pointer
  // (Arg.Regs[ValRegIndex]) names the source struct in the caller's
  // own frame; Addr is the destination stack slot inside the call's
  // outgoing args region.
  //
  // We emit a byte-wise copy loop unrolled inline. For the small
  // structs typical of MC6809 code (4-16 bytes) this is fine; for
  // larger byval blobs a memcpy libcall would be more compact, but
  // none of our tests exercise that case yet.
  void assignValueToAddress(const CallLowering::ArgInfo &Arg, unsigned ValRegIndex, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    if (Arg.Flags[ValRegIndex].isByVal()) {
      MachineFunction &MF = MIRBuilder.getMF();
      uint64_t Size = Arg.Flags[ValRegIndex].getByValSize();
      Register SrcPtr = Arg.Regs[ValRegIndex];
      LLT I8Ty = LLT::scalar(8);
      LLT PtrTy = LLT::pointer(0, 16);
      LLT OffTy = LLT::scalar(16);

      for (uint64_t I = 0; I < Size; ++I) {
        Register OffsetReg = MIRBuilder.buildConstant(OffTy, I).getReg(0);
        Register CurSrc = MIRBuilder.buildPtrAdd(PtrTy, SrcPtr, OffsetReg).getReg(0);
        Register CurDst = MIRBuilder.buildPtrAdd(PtrTy, Addr, OffsetReg).getReg(0);
        auto *SrcMMO = MF.getMachineMemOperand(MachinePointerInfo(), MachineMemOperand::MOLoad, I8Ty, Align(1));
        auto *DstMMO = MF.getMachineMemOperand(MPO, MachineMemOperand::MOStore, I8Ty, Align(1));
        Register Byte = MIRBuilder.buildLoad(I8Ty, CurSrc, *SrcMMO).getReg(0);
        MIRBuilder.buildStore(Byte, CurDst, *DstMMO);
      }
      return;
    }
    // Non-byval: defer to the single-vreg overload above.
    assignValueToAddress(Arg.Regs[ValRegIndex], Addr, MemTy, MPO, VA);
  }
};

struct MC6809OutgoingReturnHandler : MC6809OutgoingValueHandler {
  MC6809OutgoingReturnHandler(MachineIRBuilder &MIRBuilder, MachineInstrBuilder &MIB, MachineRegisterInfo &MRI) : MC6809OutgoingValueHandler(MIRBuilder, MIB, MRI) {}

  Register getStackAddress(uint64_t Size, int64_t Offset, MachinePointerInfo &MPO, ISD::ArgFlagsTy Flags) override {
    auto &MFI = MIRBuilder.getMF().getFrameInfo();
    int FI = MFI.CreateFixedObject(Size, Offset, false);
    MPO = MachinePointerInfo::getFixedStack(MIRBuilder.getMF(), FI);
    auto AddrReg = MIRBuilder.buildFrameIndex(LLT::pointer(0, 16), FI);
    return AddrReg.getReg(0);
  }
};

/// Handler for the arguments of a call made as a jump. An argument passed on
/// the stack is either already where the callee will look for it, and nothing
/// is done, or is written into the slot of this function's own argument that
/// it exactly covers (\p Stores). The register arguments are copied into place,
/// and the stores made, by \c finish, after every value has been computed:
/// with no call frame around them, nothing else keeps an extension from
/// landing between two of the copies, and no argument may be written over
/// before another is worked out from it.
struct MC6809TailCallArgsHandler : MC6809OutgoingValueHandler {
  ArrayRef<MC6809CallLowering::TailStore> Stores;
  SmallVector<std::pair<Register, Register>, 2> RegArgs;
  SmallVector<std::pair<Register, const MC6809CallLowering::TailStore *>, 2> StackArgs;

  MC6809TailCallArgsHandler(MachineIRBuilder &MIRBuilder, MachineInstrBuilder &MIB, MachineRegisterInfo &MRI, ArrayRef<MC6809CallLowering::TailStore> Stores) : MC6809OutgoingValueHandler(MIRBuilder, MIB, MRI), Stores(Stores) {}

  void assignValueToReg(Register ValVReg, Register PhysReg, const CCValAssign &VA, ISD::ArgFlagsTy Flags) override {
    MIB.addUse(PhysReg, RegState::Implicit);
    RegArgs.emplace_back(PhysReg, extendRegister(ValVReg, VA));
  }

  Register getStackAddress(uint64_t Size, int64_t Offset, MachinePointerInfo &MPO, ISD::ArgFlagsTy Flags) override { return Register(); }

  void assignValueToAddress(Register ValVReg, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    const auto *Store = find_if(Stores, [&](const MC6809CallLowering::TailStore &S) { return S.Offset == VA.getLocMemOffset(); });
    if (Store != Stores.end())
      StackArgs.emplace_back(extendRegister(ValVReg, VA), Store);
  }

  void assignValueToAddress(const CallLowering::ArgInfo &Arg, unsigned ValRegIndex, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override { assignValueToAddress(Arg.Regs[ValRegIndex], Addr, MemTy, MPO, VA); }

  /// The slot of this function's own argument that \p Val is, unchanged, as
  /// read where the function starts; none if it is anything else.
  std::optional<int> sourceSlot(Register Val) const {
    const MachineInstr *Load = getDefIgnoringCopies(Val, MRI);
    if (!Load || Load->getOpcode() != TargetOpcode::G_LOAD || MRI.getType(Load->getOperand(0).getReg()) != MRI.getType(Val))
      return std::nullopt;
    const MachineInstr *Addr = MRI.getVRegDef(Load->getOperand(1).getReg());
    if (!Addr || Addr->getOpcode() != TargetOpcode::G_FRAME_INDEX || !is_contained(MIRBuilder.getMF().getInfo<MC6809FunctionInfo>()->IncomingArgumentSlots, Addr->getOperand(1).getIndex()))
      return std::nullopt;
    return Addr->getOperand(1).getIndex();
  }

  /// Make the stores, then the register copies. A store of another of this
  /// function's arguments, unchanged, is a move from that argument's slot,
  /// read just before it is written; the moves go in an order that reads each
  /// slot before writing it (`g(p, a, b)` from `f(p, x, a, b)`: b's new slot
  /// first, then a's), so that no value has to be held meanwhile. Moves that
  /// go round in a circle (an exchange) cannot be ordered so, and use the
  /// values read where the function starts.
  void finish() {
    MachineFunction &MF = MIRBuilder.getMF();
    LLT P = LLT::pointer(0, 16);
    struct Pending {
      Register Val;
      int To;
      std::optional<int> From;
    };
    SmallVector<Pending, 4> Todo;
    for (const auto &[Val, Store] : StackArgs)
      Todo.push_back({Val, Store->FrameIndex, sourceSlot(Val)});
    auto Emit = [&](const Pending &Item, bool ReadNow) {
      Register Val = Item.Val;
      if (ReadNow) {
        MachinePointerInfo From = MachinePointerInfo::getFixedStack(MF, *Item.From);
        auto *LoadMMO = MF.getMachineMemOperand(From, MachineMemOperand::MOLoad, MRI.getType(Val), inferAlignFromPtrInfo(MF, From));
        Val = MIRBuilder.buildLoad(MRI.getType(Val), MIRBuilder.buildFrameIndex(P, *Item.From), *LoadMMO).getReg(0);
      }
      MachinePointerInfo To = MachinePointerInfo::getFixedStack(MF, Item.To);
      auto *MMO = MF.getMachineMemOperand(To, MachineMemOperand::MOStore, MRI.getType(Val), inferAlignFromPtrInfo(MF, To));
      MIRBuilder.buildStore(Val, MIRBuilder.buildFrameIndex(P, Item.To), *MMO);
    };
    while (!Todo.empty()) {
      auto *Ready = find_if(Todo, [&](const Pending &Item) { return none_of(Todo, [&](const Pending &Other) { return &Other != &Item && Other.From == Item.To; }); });
      if (Ready == Todo.end()) {
        for (const Pending &Item : Todo)
          Emit(Item, /*ReadNow=*/false);
        break;
      }
      Emit(*Ready, Ready->From.has_value());
      Todo.erase(Ready);
    }
    for (const auto &[PhysReg, ValVReg] : RegArgs)
      MIRBuilder.buildCopy(PhysReg, ValVReg);
  }
};

/// Handler to receive values from formal arguments and call returns.
struct MC6809IncomingValueHandler : CallLowering::IncomingValueHandler {
  MC6809IncomingValueHandler(MachineIRBuilder &MIRBuilder, MachineRegisterInfo &MRI) : IncomingValueHandler(MIRBuilder, MRI) {}

  void assignValueToReg(Register ValVReg, Register PhysReg, const CCValAssign &VA, ISD::ArgFlagsTy Flags = {}) override {
    switch (VA.getLocVT().getSizeInBits()) {
    default:
      report_fatal_error("Not yet implemented.");
    case 8:
    case 16:
    case 32:
      break;
    }

    // Ensure that the physical register is considerd live at the point control
    // flow (re)enters to the current function.
    makeLive(PhysReg);

    MIRBuilder.buildCopy(ValVReg, PhysReg);
  }

  /// Mark the given register as live-in. These will be function-level live-ins
  /// or implicit defs for formal arguments or call statements, respectively.
  virtual void makeLive(Register PhysReg) = 0;
};

struct MC6809IncomingArgsHandler : public MC6809IncomingValueHandler {
  MC6809IncomingArgsHandler(MachineIRBuilder &MIRBuilder, MachineRegisterInfo &MRI) : MC6809IncomingValueHandler(MIRBuilder, MRI) {}

  Register getStackAddress(uint64_t Size, int64_t Offset, MachinePointerInfo &MPO, ISD::ArgFlagsTy Flags) override {
    auto &MFI = MIRBuilder.getMF().getFrameInfo();
    // gcc6809 convention: i8 stack args occupy 1-byte slots. The CC
    // table allocates 1 byte per i8 arg via CCAssignToStack<1,1>, so
    // Offset already points at the value byte. No padding to a word.
    //
    // Byval args occupy ByValSize bytes (not pointer-sized). The CC
    // already advanced the cumulative offset by ByValSize in
    // MC6809ValueAssigner::assignArg, but the Size param passed in
    // here reflects the CCValAssign's LocVT (= pointer width = 2),
    // so we have to consult Flags directly to size the FixedObject.
    uint64_t ObjSize = Flags.isByVal() ? Flags.getByValSize() : Size;
    int FI = MFI.CreateFixedObject(ObjSize, Offset, true);
    // A block passed by value is reached through its pointer, and may have
    // been written by the time of a call: it is not an argument's slot.
    if (!Flags.isByVal())
      MIRBuilder.getMF().getInfo<MC6809FunctionInfo>()->IncomingArgumentSlots.push_back(FI);
    MPO = MachinePointerInfo::getFixedStack(MIRBuilder.getMF(), FI);
    auto AddrReg = MIRBuilder.buildFrameIndex(LLT::pointer(0, 16), FI);
    return AddrReg.getReg(0);
  }

  void assignValueToAddress(Register ValVReg, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    MachineFunction &MF = MIRBuilder.getMF();
    LLT ValTy = MRI.getType(ValVReg);

    auto *MMO = MF.getMachineMemOperand(MPO, MachineMemOperand::MOLoad | MachineMemOperand::MOInvariant, ValTy, inferAlignFromPtrInfo(MF, MPO));
    MIRBuilder.buildLoad(ValVReg, Addr, *MMO);
  }

  // Bring the base-class single-vreg overload into scope.
  using MC6809IncomingValueHandler::assignValueToAddress;

  // gcc6809 byval convention (callee side): the struct's bytes are
  // already on the stack at the FixedObject created in getStackAddress
  // above. The IR-level formal parameter is a pointer to the struct,
  // and the natural value of that pointer is the frame-index pointer
  // returned by getStackAddress (i.e. Addr). No load is needed —
  // the formal vreg simply takes the address.
  void assignValueToAddress(const CallLowering::ArgInfo &Arg, unsigned ValRegIndex, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    if (Arg.Flags[ValRegIndex].isByVal()) {
      MIRBuilder.buildCopy(Arg.Regs[ValRegIndex], Addr);
      return;
    }
    assignValueToAddress(Arg.Regs[ValRegIndex], Addr, MemTy, MPO, VA);
  }

  void makeLive(Register PhysReg) override { MIRBuilder.getMBB().addLiveIn(PhysReg); }
};

struct MC6809IncomingReturnHandler : public MC6809IncomingValueHandler {
  MachineInstrBuilder &Call;

  /// A VReg containing the value of the stack pointer right after control flow
  /// returned to the current function. The VReg is cached to avoid generating
  /// it more than once.
  Register SPReg = 0;

  MC6809IncomingReturnHandler(MachineIRBuilder &MIRBuilder, MachineRegisterInfo &MRI, MachineInstrBuilder &Call) : MC6809IncomingValueHandler(MIRBuilder, MRI), Call(Call) {}

  Register getStackAddress(uint64_t Size, int64_t Offset, MachinePointerInfo &MPO, ISD::ArgFlagsTy Flags) override {
    MPO = MachinePointerInfo::getStack(MIRBuilder.getMF(), Offset);

    LLT P = LLT::pointer(0, 16);

    // Cache the SP virtual register to avoid generating it more than once.
    if (!SPReg)
      SPReg = MIRBuilder.buildCopy(P, Register(MC6809::SS)).getReg(0);

    auto OffsetReg = MIRBuilder.buildConstant(LLT::scalar(16), Offset).getReg(0);
    return MIRBuilder.buildPtrAdd(P, SPReg, OffsetReg).getReg(0);
  }

  void assignValueToAddress(Register ValVReg, Register Addr, LLT MemTy, const MachinePointerInfo &MPO, const CCValAssign &VA) override {
    MachineFunction &MF = MIRBuilder.getMF();
    // Such loads are not invariant; the same stack region may be reused for
    // many different calls.
    auto *MMO = MF.getMachineMemOperand(MPO, MachineMemOperand::MOLoad, MemTy, inferAlignFromPtrInfo(MF, MPO));
    MIRBuilder.buildLoad(ValVReg, Addr, *MMO);
  }

  void makeLive(Register PhysReg) override { Call.addDef(PhysReg, RegState::Implicit); }
};
} // namespace

// Add missing pointer information from the LLT to the argument flags for the
// corresponding MVT. The MVT doesn't contain pointer information, so this would
// otherwise be unavailable for use by the calling convention (i.e., CCIfPtr).
static void adjustArgFlags(CallLowering::ArgInfo &Arg, LLT Ty) {
  if (!Ty.isPointer())
    return;

  auto &Flags = Arg.Flags[0];
  Flags.setPointer();
  Flags.setPointerAddrSpace(Ty.getAddressSpace());
}

/// Returns true if the given return type is too large to fit in a single
/// 6809 register and must therefore be returned via the gcc6809 sret
/// convention: caller allocates a buffer, passes its address in IX, callee
/// writes the result through that pointer. The threshold is 2 bytes — the
/// size of the largest 6809 hardware register (X/Y/U/D). Anything larger
/// (i32, i64, structs, doubles, …) is returned via sret.
///
/// Mirrors gcc6809's `(GET_MODE_SIZE (MODE) > 2)` test in `m6809.h`.
static bool isLargeReturnType(const Type *Ty, const DataLayout &DL) {
  if (Ty->isVoidTy())
    return false;
  return DL.getTypeStoreSize(const_cast<Type *>(Ty)).getKnownMinValue() > 2;
}

/// The argument that carries the address of the buffer for a large result:
/// a pointer ahead of the written arguments, which the calling convention
/// puts in X.
static CallLowering::ArgInfo hiddenResultPointer(Register Addr, LLVMContext &Ctx) {
  // No written argument has this index.
  CallLowering::ArgInfo Arg(Addr, PointerType::get(Ctx, 0), /*OrigArgIndex=*/~0u);
  adjustArgFlags(Arg, LLT::pointer(0, 16));
  Arg.Flags[0].setSRet();
  return Arg;
}

bool MC6809CallLowering::lowerReturn(MachineIRBuilder &MIRBuilder, const Value *Val, ArrayRef<Register> VRegs, FunctionLoweringInfo &FLI) const {
  MachineFunction &MF = MIRBuilder.getMF();
  const auto &TFI = static_cast<const MC6809FrameLowering &>(*MF.getSubtarget().getFrameLowering());
  const Function &F = MF.getFunction();

  auto Return = MIRBuilder.buildInstrNoInsert(TFI.isISR(MF) ? MC6809::RTIr : MC6809::RTSr);

  if (Val) {
    MachineRegisterInfo &MRI = MF.getRegInfo();
    const TargetLowering &TLI = *getTLI();
    const DataLayout &DL = MF.getDataLayout();
    LLVMContext &Ctx = Val->getContext();

    // gcc6809 sret convention: when the return type is larger than 2 bytes,
    // the value is written through the implicit pointer that lowerFormal-
    // Arguments stashed in MC6809FunctionInfo::SRetReturnReg. The pointer
    // arrived in IX as the synthetic first arg; the regular RetCC path is
    // skipped entirely (the function effectively returns void at the
    // hardware level — RTS with no result register).
    if (isLargeReturnType(Val->getType(), DL)) {
      auto *FuncInfo = MF.getInfo<MC6809FunctionInfo>();
      Register SRetVReg = FuncInfo->SRetReturnReg;
      assert(SRetVReg.isValid() && "lowerFormalArguments must allocate SRetReturnReg "
                                   "for large-return functions");
      assert(VRegs.size() == 1 && "expected single vreg for large return");
      LLT ValLLT = MRI.getType(VRegs[0]);
      auto *MMO = MF.getMachineMemOperand(MachinePointerInfo(), MachineMemOperand::MOStore, ValLLT, Align(1));
      MIRBuilder.buildStore(VRegs[0], SRetVReg, *MMO);
      MIRBuilder.insertInstr(Return);
      return true;
    }

    SmallVector<EVT> ValueVTs;
    ComputeValueVTs(TLI, DL, Val->getType(), ValueVTs);

    // The LLTs here are mostly redundant, except they contain information
    // missing from the VTs about whether or not the argument is a pointer. This
    // information is added to the arg flags via adjustArgFlags below.
    SmallVector<LLT> ValueLLTs;
    computeValueLLTs(DL, *Val->getType(), ValueLLTs);
    assert(ValueVTs.size() == VRegs.size() && "Need one MVT for each VReg.");
    assert(ValueLLTs.size() == VRegs.size() && "Need one LLT for each VReg.");

    // Copy flags from the instruction definition over to the return value
    // description for TableGen compatibility layer.
    SmallVector<ArgInfo> Args;
    for (const auto &[VReg, ValueVT, ValueLLT] : zip(VRegs, ValueVTs, ValueLLTs)) {
      Args.emplace_back(VReg, ValueVT.getTypeForEVT(Ctx), 0);
      setArgFlags(Args.back(), AttributeList::ReturnIndex, DL, F);
      adjustArgFlags(Args.back(), ValueLLT);
    }

    // Invoke TableGen compatibility layer. This will generate copies and stores
    // from the return value virtual register to physical and stack locations.
    // Return values always use the regular RetCC_MC6809 — never the variadic
    // CC — even for variadic functions, so the caller can find the result in
    // a known location (X for i16/ptr, B for i8). The MC6809ValueAssigner
    // constructor sets RetCC when IsReturn=true, but we still need to pass
    // IsVarArg=false here so that getAssignFn() picks the (non-vararg) RetCC
    // branch rather than going through the all-on-stack VarArgs path.
    MC6809OutgoingReturnHandler Handler(MIRBuilder, Return, MRI);
    MC6809ValueAssigner Assigner(/*IsIncoming=*/false, MRI, MF, /*IsReturn=*/true);
    if (!determineAndHandleAssignments(Handler, Assigner, Args, MIRBuilder, F.getCallingConv(), /*IsVarArg=*/false))
      return false;
  }

  // Insert the final return once the return values are in place.
  MIRBuilder.insertInstr(Return);
  return true;
}

/// Whether \p F calls llvm.frameaddress.
static bool takesFrameAddress(const Function &F) {
  // The lookup takes a module it could add a declaration to, and adds none.
  const Function *Decl = Intrinsic::getDeclarationIfExists(const_cast<Module *>(F.getParent()), Intrinsic::frameaddress, {PointerType::get(F.getContext(), F.getDataLayout().getAllocaAddrSpace())});
  return Decl && any_of(Decl->users(), [&](const User *U) {
           const auto *Call = dyn_cast<CallBase>(U);
           return Call && Call->getFunction() == &F;
         });
}

bool MC6809CallLowering::lowerFormalArguments(MachineIRBuilder &MIRBuilder, const Function &F, ArrayRef<ArrayRef<Register>> VRegs, FunctionLoweringInfo &FLI) const {
  MachineFunction &MF = MIRBuilder.getMF();
  const DataLayout &DL = MF.getDataLayout();
  MachineRegisterInfo &MRI = MF.getRegInfo();

  // A taken frame address gives the function a frame pointer (hasFP), and on
  // OS-9 that leaves it one index register, which the legalizer must know
  // from its first instruction. llvm.frameaddress is itself lowered only
  // there, so say so now, before anything of the function is translated.
  if (takesFrameAddress(F))
    MF.getFrameInfo().setFrameAddressIsTaken(true);

  SmallVector<ArgInfo> SplitArgs;
  unsigned Idx = 0;
  for (auto &Arg : F.args()) {
    if (DL.getTypeStoreSize(Arg.getType()).isZero())
      continue;

    // Copy flag information over from the function to the argument descriptors.
    ArgInfo OrigArg{VRegs[Idx], Arg.getType(), Idx};
    setArgFlags(OrigArg, Idx + AttributeList::FirstArgIndex, DL, F);
    splitToValueTypes(OrigArg, SplitArgs, DL);
    ++Idx;
  }

  // gcc6809 sret convention: when this function returns a value larger than
  // 2 bytes (i32, i64, structs, …), the caller passes an implicit pointer to
  // the return-value buffer in IX. We model this by prepending a synthetic
  // ptr ArgInfo to the SplitArgs list. CC_MC6809's first-ptr-in-IX rule
  // routes it to IX, leaving the user args to fill the stack (the first
  // user i16/ptr arg, which would normally have gone in IX, falls through
  // to CCAssignToStack — exactly matching gcc6809).
  //
  // The vreg holding the incoming pointer is stashed in MC6809FunctionInfo
  // so lowerReturn can store the result through it.
  if (isLargeReturnType(F.getReturnType(), DL)) {
    Register SRetVReg = MRI.createGenericVirtualRegister(LLT::pointer(0, 16));
    SplitArgs.insert(SplitArgs.begin(), hiddenResultPointer(SRetVReg, F.getContext()));

    auto *FuncInfo = MF.getInfo<MC6809FunctionInfo>();
    FuncInfo->SRetReturnReg = SRetVReg;
  }

  MC6809IncomingArgsHandler Handler(MIRBuilder, MRI);
  MC6809ValueAssigner Assigner(/*IsIncoming=*/true, MRI, MF);
  // gcc6809's __gcccall variadic ABI puts ALL args (including named ones
  // like printf's `fmt`) on the stack — even at the callee, where the
  // named args land on the stack alongside the variadic ones. So we
  // pass F.isVarArg() here and let the assigner dispatch to
  // CC_MC6809_VarArgs (all-on-stack) when this function is variadic.
  if (!determineAndHandleAssignments(Handler, Assigner, SplitArgs, MIRBuilder, F.getCallingConv(), F.isVarArg()))
    return false;

  // Record the beginning of the varargs region of the stack by creating a fake
  // stack argument at that location. The varargs instructions are lowered by
  // walking a pointer forward from that memory location. Assigner.StackSize
  // is the size of the named args' stack region, so the first vararg sits
  // immediately above it (or at offset 0 when all named args are in regs).
  if (F.isVarArg()) {
    auto *FuncInfo = MF.getInfo<MC6809FunctionInfo>();
    FuncInfo->VarArgsStackIndex = MF.getFrameInfo().CreateFixedObject(
        /*Size=*/1, Assigner.StackSize, /*IsImmutable=*/true);
  }

  return true;
}

/// True if \p Reg holds, unchanged, the argument this function itself received
/// in the \p Size bytes at \p Offset of its incoming argument area. Such a
/// value is the entry block's load of an immutable fixed object; nothing ever
/// writes one, so the bytes in memory are still the value.
/// Whether \p I is a note for the optimiser or the debugger (a lifetime
/// marker, an assumption, a use made up to keep a variable visible), which
/// comes to no code.
static bool comesToNoCode(const Instruction &I) {
  const auto *II = dyn_cast<IntrinsicInst>(&I);
  return II && (II->isAssumeLikeIntrinsic() || II->getIntrinsicID() == Intrinsic::fake_use);
}

/// Whether \p I is followed at once by a return, or by a jump to a return
/// that other paths share, with nothing but such notes between.
static bool isLastBeforeReturn(const Instruction &I) {
  const Instruction *Next = I.getNextNode();
  auto SkipNotes = [&] {
    while (Next && comesToNoCode(*Next))
      Next = Next->getNextNode();
  };
  SkipNotes();
  if (const auto *Jump = dyn_cast_or_null<UncondBrInst>(Next)) {
    Next = &*Jump->getSuccessor(0)->getFirstNonPHIIt();
    SkipNotes();
  }
  return isa_and_nonnull<ReturnInst>(Next);
}

/// Whether nothing can write to memory between \p Load and \p CB, which it
/// reaches on every way there: \p CB's block, and the blocks before it each
/// with one predecessor, back to the block of \p Load. Judged on the IR,
/// whose blocks all have their predecessors while the calls are lowered.
static bool memoryUnchangedBetween(const LoadInst &Load, const CallBase &CB) {
  if (!Load.isSimple())
    return false;
  auto Writes = [&](const Instruction &I) { return &I != &CB && !comesToNoCode(I) && (I.mayWriteToMemory() || isa<CallBase>(I)); };
  const BasicBlock *Block = CB.getParent();
  const Instruction *End = &CB;
  for (unsigned Step = 0; Step != 8; ++Step) {
    bool Here = Block == Load.getParent();
    const Instruction *From = Here ? Load.getNextNode() : &Block->front();
    if (any_of(make_range(From->getIterator(), End->getIterator()), Writes))
      return false;
    if (Here)
      return true;
    Block = Block->getUniquePredecessor();
    if (!Block)
      return false;
    End = Block->getTerminator();
  }
  return false;
}

/// The load that gives the target \p Reg, if the jump can read the target
/// again where it is made: a plain load of memory that never changes (an
/// argument of the function's own, read where the function starts), or one
/// with nothing that may write to memory between it and the call \p CB:
/// in the jump's own block \p MBB, or before it (`if (f) return f(x);`,
/// where the target is tested first).
static const MachineInstr *targetReadAgain(Register Reg, const MachineRegisterInfo &MRI, const MachineBasicBlock &MBB, const CallBase *CB) {
  const MachineInstr *Load = getDefIgnoringCopies(Reg, MRI);
  if (!Load || Load->getOpcode() != TargetOpcode::G_LOAD)
    return nullptr;
  const MachineMemOperand *MMO = *Load->memoperands_begin();
  if (MMO->isVolatile() || MMO->isAtomic())
    return nullptr;
  if (MMO->isInvariant())
    return Load;
  if (Load->getParent() == &MBB && none_of(make_range(std::next(MachineBasicBlock::const_iterator(Load)), MBB.end()), [](const MachineInstr &MI) { return MI.mayStore() || MI.isCall() || MI.hasUnmodeledSideEffects(); }))
    return Load;
  const auto *Read = CB ? dyn_cast<LoadInst>(CB->getCalledOperand()) : nullptr;
  if (Load->getParent() != &MBB && Read && MMO->getValue() == Read->getPointerOperand() && memoryUnchangedBetween(*Read, *CB))
    return Load;
  return nullptr;
}

/// Whether \p V, the target of the call \p CB or the address it is read
/// from, may still be wanted after some other call has been made, and so be
/// kept in a register that calls preserve. It is not if it is computed in the
/// block of \p CB with no call after it, or if every other call in the
/// function is itself the last thing before a return.
static bool outlivesCall(const Value &V, const CallBase &CB) {
  auto IsCall = [&](const Instruction &I) { return isa<CallBase>(I) && &I != &CB && !comesToNoCode(I); };
  if (const auto *Def = dyn_cast<Instruction>(&V); Def && Def->getParent() == CB.getParent() && !isa<PHINode>(Def))
    return any_of(make_range(std::next(Def->getIterator()), CB.getIterator()), IsCall);
  return any_of(instructions(*CB.getFunction()), [&](const Instruction &I) { return IsCall(I) && !isLastBeforeReturn(I); });
}

/// The bytes an argument of type \p Ty takes on the stack, or 0 for a kind
/// the estimates below do not follow.
static uint64_t stackSize(Type *Ty) {
  if (Ty->isIntegerTy(8) || Ty->isIntegerTy(1) || (Ty->isPointerTy() && Ty->getPointerAddressSpace() == 1))
    return 1;
  if (Ty->isIntegerTy(16) || Ty->isPointerTy())
    return 2;
  if (Ty->isIntegerTy(32) || Ty->isIntegerTy(64))
    return Ty->getIntegerBitWidth() / 8;
  return 0;
}

/// Where arguments of \p Types go, worked out from the source as the calling
/// convention does: the first word in X (unless \p XFree is false, when X
/// carries the pointer for a large result), the first byte in B, the rest on
/// the stack in order, a byte to a byte. A block passed by value (a nonzero
/// entry of \p ByValSizes) takes its bytes on the stack. -1 in \p Offsets for
/// a register, else the offset on the stack. False for a kind this does not
/// follow.
static bool placeArguments(ArrayRef<Type *> Types, ArrayRef<uint64_t> ByValSizes, bool XFree, bool BFree, SmallVectorImpl<int64_t> &Offsets) {
  int64_t Next = 0;
  for (auto [I, Ty] : enumerate(Types)) {
    uint64_t Size = stackSize(Ty);
    if (I < ByValSizes.size() && ByValSizes[I]) {
      Offsets.push_back(Next);
      Next += ByValSizes[I];
    } else if (Size == 2 && XFree) {
      XFree = false;
      Offsets.push_back(-1);
    } else if (Size == 1 && BFree) {
      BFree = false;
      Offsets.push_back(-1);
    } else if (Size && !Ty->isIntegerTy(1)) {
      Offsets.push_back(Next);
      Next += Size;
    } else {
      return false;
    }
  }
  return true;
}

/// The same for \p F's own arguments. With a variable argument list even the
/// named ones go on the stack.
static bool placeOwnArguments(const Function &F, SmallVectorImpl<int64_t> &Offsets) {
  SmallVector<Type *, 8> Types;
  SmallVector<uint64_t, 8> ByValSizes;
  for (const Argument &A : F.args()) {
    Types.push_back(A.getType());
    ByValSizes.push_back(A.hasByValAttr() ? F.getDataLayout().getTypeAllocSize(A.getParamByValType()).getFixedValue() : 0);
  }
  bool Named = !F.isVarArg();
  return placeArguments(Types, ByValSizes, Named && !isLargeReturnType(F.getReturnType(), F.getDataLayout()), Named, Offsets);
}

/// The argument of \p F's own whose stack slot covers \p Offset, if known.
static const Argument *ownArgumentAt(const Function &F, int64_t Offset) {
  SmallVector<int64_t, 8> Offsets;
  if (!placeOwnArguments(F, Offsets))
    return nullptr;
  for (const Argument &A : F.args()) {
    int64_t From = Offsets[A.getArgNo()];
    uint64_t Size = A.hasByValAttr() ? F.getDataLayout().getTypeAllocSize(A.getParamByValType()).getFixedValue() : stackSize(A.getType());
    if (From >= 0 && From <= Offset && Offset < From + static_cast<int64_t>(Size))
      return &A;
  }
  return nullptr;
}

/// Whether nothing can write to memory, and no call is made, before \p At is
/// reached from where the function starts: \p At's block, and the blocks
/// before it each with one predecessor, back to the entry.
static bool untouchedSinceEntry(const Instruction &At) {
  auto Writes = [](const Instruction &I) { return !comesToNoCode(I) && (I.mayWriteToMemory() || isa<CallBase>(I)); };
  const BasicBlock *Block = At.getParent();
  const Instruction *End = &At;
  for (unsigned Step = 0; Step != 8; ++Step) {
    if (any_of(make_range(Block->begin(), End->getIterator()), Writes))
      return false;
    if (Block->isEntryBlock())
      return true;
    Block = Block->getUniquePredecessor();
    if (!Block)
      return false;
    End = Block->getTerminator();
  }
  return false;
}

/// Whether the slot of \p A, an argument of the function's own on the stack,
/// is worth writing for the call \p CB to be a jump. Once written it is no
/// longer a home that holds the argument for the whole function: the value
/// can no longer be read again from there wherever it is wanted, nor the read
/// moved to where it is used. That costs nothing where every use is reached
/// with nothing written to memory and no call made on the way, and the
/// argument is not handed to another call, unless that call too is the last
/// thing before a return (another jump, on another path); elsewhere it costs
/// a copy kept in the frame, or a read made early and held, more than the
/// jump saves.
static bool cheapToWrite(const Argument &A, const CallBase &CB) {
  for (const Use &U : A.uses()) {
    const auto *User = cast<Instruction>(U.getUser());
    if (User != &CB && isa<CallBase>(User) && !comesToNoCode(*User) && !isLastBeforeReturn(*User))
      return false;
    const Instruction *At = User;
    if (const auto *Phi = dyn_cast<PHINode>(User))
      At = Phi->getIncomingBlock(U)->getTerminator();
    if (!untouchedSinceEntry(*At))
      return false;
  }
  return true;
}

/// Whether \p Reg is this function's own argument read from the slot at
/// \p Offset of \p Size bytes, where a call made as a jump will find it. The
/// slot is one of \p IncomingSlots, whose only load is the one made where the
/// function starts; a jump on another path may have been given leave to write
/// it, just before that jump, which changes nothing on this path.
static bool isIncomingArgumentInPlace(Register Reg, int64_t Offset, uint64_t Size, const MachineRegisterInfo &MRI, const MachineFrameInfo &MFI, ArrayRef<int> IncomingSlots) {
  const MachineInstr *Load = getDefIgnoringCopies(Reg, MRI);
  if (!Load || Load->getOpcode() != TargetOpcode::G_LOAD || !Load->hasOneMemOperand() || (*Load->memoperands_begin())->isVolatile())
    return false;
  if (MRI.getType(Reg).getSizeInBytes() != Size || MRI.getType(Load->getOperand(0).getReg()).getSizeInBytes() != Size)
    return false;
  // The address must be the fixed object itself. A pointer that merely
  // started there (an incoming byval block) names memory the function may
  // have written.
  const MachineInstr *Addr = MRI.getVRegDef(Load->getOperand(1).getReg());
  if (!Addr || Addr->getOpcode() != TargetOpcode::G_FRAME_INDEX)
    return false;
  int FI = Addr->getOperand(1).getIndex();
  return is_contained(IncomingSlots, FI) && MFI.getObjectOffset(FI) == Offset && MFI.getObjectSize(FI) == static_cast<int64_t>(Size);
}

/// A call in tail position can be made as a jump when the callee can run in
/// this function's place: it must find its arguments where it expects them
/// and leave its result where this function's caller expects it, and the
/// caller, who pops the arguments it pushed, must be left with a stack it
/// recognises. So the callee may use no more argument space than this
/// function was given. Each argument passed on the stack is either the very
/// argument this function received in those bytes, and is left where it is,
/// or is written over the argument whose slot it exactly covers
/// (`return g(p, n + 1);`, with `n` on the stack). The written slot then no
/// longer holds its argument for the whole function, which the rest of the
/// backend otherwise relies on; lowerTailCall tells it so, for that slot.
///
/// \p Target is set to how the jump is to reach a callee given by a pointer.
/// If the pointer is read from memory, the jump reads it there itself
/// (`jmp [4,x]`, `jmp [handler]`). Otherwise it has to be held in a register
/// up to the jump: in X if no argument travels there, else in D if none
/// travels in B. U and Y will not do, since the epilogue ahead of the jump
/// restores them.
bool MC6809CallLowering::isEligibleForTailCall(MachineIRBuilder &MIRBuilder, const CallLoweringInfo &Info, ArrayRef<ArgInfo> OutArgs, TailTarget &Target) const {
  // The switch is for the optimisation; `musttail` is a demand.
  if (!EnableTailCalls && !Info.IsMustTailCall)
    return false;

  MachineFunction &MF = MIRBuilder.getMF();
  const Function &F = MF.getFunction();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const MachineFrameInfo &MFI = MF.getFrameInfo();
  const DataLayout &DL = MF.getDataLayout();
  const TargetLowering &TLI = *getTLI();
  const auto &TFI = static_cast<const MC6809FrameLowering &>(*MF.getSubtarget().getFrameLowering());

  // An interrupt handler returns with RTI, which the callee's RTS is not.
  if (TFI.isISR(MF))
    return false;

  // A call the source wrote is only offered here when the optimiser marked
  // it. A library call the legalizer makes carries no such mark, so without
  // optimisation it is left a call, like every call the source wrote.
  if (!Info.CB && (MF.getTarget().getOptLevel() == CodeGenOptLevel::None || F.hasOptNone()))
    return false;

  if (isLargeReturnType(Info.OrigRet.Ty, DL)) {
    // A result too large for a register is written through a pointer. The
    // callee can be handed the pointer this function was given for its own
    // result, but only for a result of the very same type: where the types
    // differ, or this function returns nothing, the callee would write bytes
    // this function's caller did not ask for, or made no room for.
    if (Info.OrigRet.Ty != F.getReturnType())
      return false;
  } else if (!Info.OrigRet.Ty->isVoidTy()) {
    // A result the callee leaves on the stack lands in the argument area.
    // This function's caller only made room for that if it expects the same
    // result.
    SmallVector<ArgInfo, 2> RetArgs;
    splitToValueTypes(Info.OrigRet, RetArgs, DL);
    SmallVector<CCValAssign, 2> RetLocs;
    CCState RetInfo(Info.CallConv, /*IsVarArg=*/false, MF, RetLocs, F.getContext());
    MC6809ValueAssigner RetAssigner(/*IsIncoming=*/true, MRI, MF, /*IsReturn=*/true);
    if (!determineAssignments(RetAssigner, RetArgs, RetInfo) || RetAssigner.StackSize != 0)
      return false;
  }

  // An argument passed as a value has no address the source could have
  // taken, so its slot can be written over just before the jump: nothing
  // else reaches it. (A block passed by value, which is reached through its
  // address, and the variable part of an argument list, which is reached
  // through va_start's, are not among the slots.)
  const auto &IncomingSlots = MF.getInfo<MC6809FunctionInfo>()->IncomingArgumentSlots;
  auto SlotAt = [&](int64_t Offset, uint64_t Size) -> std::optional<int> {
    for (int FI : IncomingSlots)
      if (MFI.getObjectOffset(FI) == Offset && MFI.getObjectSize(FI) == static_cast<int64_t>(Size))
        return FI;
    return std::nullopt;
  };

  // Work out where the arguments go on a copy: doing so rewrites the flags of
  // a split argument, and the lowering proper must start from the originals.
  SmallVector<ArgInfo, 8> Args(OutArgs.begin(), OutArgs.end());
  SmallVector<CCValAssign, 8> ArgLocs;
  CCState CCInfo(Info.CallConv, Info.IsVarArg, MF, ArgLocs, F.getContext());
  MC6809ValueAssigner Assigner(/*IsIncoming=*/false, MRI, MF);
  if (!determineAssignments(Assigner, Args, CCInfo))
    return false;

  unsigned Loc = 0;
  for (const ArgInfo &Arg : Args) {
    unsigned NumParts = Arg.Flags.size();
    ArrayRef<CCValAssign> Locs = ArrayRef(ArgLocs).slice(Loc, NumParts);
    Loc += NumParts;

    // A byval argument is a fresh copy of the caller's block.
    if (Arg.Flags[0].isByVal())
      return false;
    if (all_of(Locs, [](const CCValAssign &VA) { return VA.isRegLoc(); }))
      continue;
    if (Arg.Regs.size() != 1)
      return false;

    // The parts of a split value, least significant first, as the incoming
    // side merged them; none if the value was not put together from parts,
    // when no part of it can be in place.
    SmallVector<Register, 4> Parts;
    if (NumParts == 1) {
      Parts.push_back(Arg.Regs[0]);
    } else if (const MachineInstr *Merge = getDefIgnoringCopies(Arg.Regs[0], MRI); Merge && Merge->getOpcode() == TargetOpcode::G_MERGE_VALUES && Merge->getNumOperands() == NumParts + 1) {
      for (const MachineOperand &MO : drop_begin(Merge->operands()))
        Parts.push_back(MO.getReg());
    }

    bool BigEndianPartOrdering = TLI.hasBigEndianPartOrdering(TLI.getValueType(DL, Arg.Ty), DL);
    uint64_t Covered = 0;
    for (unsigned Part = 0; Part != NumParts; ++Part) {
      const CCValAssign &VA = Locs[BigEndianPartOrdering ? NumParts - 1 - Part : Part];
      if (!VA.isMemLoc() || VA.getLocInfo() != CCValAssign::Full || VA.getValVT() != VA.getLocVT())
        return false;
      uint64_t Size = VA.getLocVT().getStoreSize();
      int64_t Offset = VA.getLocMemOffset();
      Covered += Size;
      if (!Parts.empty() && isIncomingArgumentInPlace(Parts[Part], Offset, Size, MRI, MFI, IncomingSlots))
        continue;
      std::optional<int> Slot = SlotAt(Offset, Size);
      if (!Slot)
        return false;
      // Worth it only where the argument whose slot this is wants no home
      // there for the rest of the function. A library call the legalizer
      // makes (a divide, memcpy) has no call in the source whose argument
      // could be judged: there, only where the function makes no other
      // call. `musttail` asks for the jump whatever it costs.
      if (!Info.IsMustTailCall) {
        const Argument *Own = Info.CB ? ownArgumentAt(F, Offset) : nullptr;
        if (Info.CB ? !Own || !cheapToWrite(*Own, *Info.CB) : any_of(instructions(F), [](const Instruction &I) { return isa<CallBase>(I) && !comesToNoCode(I) && !isLastBeforeReturn(I); }))
          return false;
      }
      Target.Stores.push_back({Offset, Size, *Slot});
    }
    if (Covered != MRI.getType(Arg.Regs[0]).getSizeInBytes())
      return false;
  }

  if (!Info.Callee.isReg())
    return true;

  auto Carrier = [&](MCRegister Reg) { return find_if(ArgLocs, [&](const CCValAssign &VA) { return VA.isRegLoc() && VA.getLocReg() == Reg; }); };
  const auto *InX = Carrier(MC6809::IX);
  bool XFree = InX == ArgLocs.end();
  const Value *Called = Info.CB ? Info.CB->getCalledOperand() : nullptr;
  bool Must = Info.IsMustTailCall;

  // A target read from memory is read by the jump itself, with no register to
  // hold it: from a global; from among this function's own arguments on the
  // stack; or at an offset from X, when X is free to be given the address or
  // the argument in it is that address (the object a method is called on).
  if (const MachineInstr *Load = targetReadAgain(Info.Callee.getReg(), MRI, MIRBuilder.getMBB(), Info.CB)) {
    Register Base = Load->getOperand(1).getReg();
    int64_t Offset = 0;
    if (const MachineInstr *Add = getOpcodeDef(TargetOpcode::G_PTR_ADD, Base, MRI))
      if (auto Step = getIConstantVRegSExtVal(Add->getOperand(2).getReg(), MRI)) {
        Base = Add->getOperand(1).getReg();
        Offset = *Step;
      }
    const MachineInstr *BaseDef = getDefIgnoringCopies(Base, MRI);
    if (BaseDef && BaseDef->getOpcode() == TargetOpcode::G_GLOBAL_VALUE) {
      // In an OS-9 module a global the module writes is in the data area,
      // reached from U at an offset the linker works out (`jmp
      // [mc6809_os9_data(handler),u]`): U is the data pointer, which the
      // epilogue leaves alone. One in the body is read PC-relative, as it is
      // anywhere in position-independent code. Not in the direct page, whose
      // addresses are bytes.
      const GlobalValue *Global = BaseDef->getOperand(1).getGlobal();
      Offset += BaseDef->getOperand(1).getOffset();
      unsigned Flags = MF.getTarget().getTargetTriple().isOSOS9() ? getOS9GlobalTargetFlags(Global) : MC6809::MO_NO_FLAGS;
      bool Reached = Flags != MC6809::MO_NO_FLAGS || !MF.getTarget().getTargetTriple().isOSOS9() || MF.getTarget().isPositionIndependent();
      if (Reached && Global->getAddressSpace() != MC6809::AS_DirectPage && !Global->isThreadLocal() && isInt<16>(Offset)) {
        Target.How = TailTarget::AtGlobal;
        Target.Global = Global;
        Target.Offset = Offset;
        Target.Flags = Flags;
        return true;
      }
    } else if (BaseDef && BaseDef->getOpcode() == TargetOpcode::G_FRAME_INDEX) {
      // By the jump the frame is gone and S is as it was on entry, with the
      // return address between it and the arguments. A local is gone too.
      // Not from a slot an argument is written into first.
      int FI = BaseDef->getOperand(1).getIndex();
      int64_t From = MFI.getObjectOffset(FI) + Offset;
      bool Written = any_of(Target.Stores, [&](const TailStore &S) { return From < S.Offset + static_cast<int64_t>(S.Size) && S.Offset < From + 2; });
      Offset += MFI.getObjectOffset(FI) + 2;
      if (MFI.isFixedObjectIndex(FI) && MFI.getObjectOffset(FI) >= 0 && !Written && isInt<16>(Offset)) {
        Target.How = TailTarget::AtStack;
        Target.Offset = Offset;
        return true;
      }
    } else if (BaseDef && isInt<16>(Offset)) {
      if (!XFree && getSrcRegIgnoringCopies(Args[InX->getValNo()].Regs[0], MRI) == getSrcRegIgnoringCopies(Base, MRI)) {
        Target.How = TailTarget::AtX;
        Target.Offset = Offset;
        return true;
      }
      // An address kept over a call is in U or Y, and one still to be worked
      // out (a table entry) can be worked out by the read (`ldx d,x`): from
      // either the target is better read into X (below) than the address
      // brought to X first.
      const auto *Read = dyn_cast_or_null<LoadInst>(Called);
      APInt Step(DL.getIndexSizeInBits(0), 0);
      bool InPlace = BaseDef->getOpcode() != TargetOpcode::G_PTR_ADD && Read && !outlivesCall(*Read->getPointerOperand()->stripAndAccumulateConstantOffsets(DL, Step, /*AllowNonInbounds=*/true), *Info.CB);
      if (XFree && MRI.getType(Base) == LLT::pointer(0, 16) && (Must || InPlace)) {
        Target.How = TailTarget::AtX;
        Target.Base = Base;
        Target.Offset = Offset;
        return true;
      }
    }
  }

  if (XFree)
    Target.How = TailTarget::InX;
  else if (Carrier(MC6809::AB) == ArgLocs.end())
    Target.How = TailTarget::InD;
  else
    return false;
  if (Must)
    return true;

  // The jump is a gain only if the target comes straight to its register.
  // One that has to wait in U or Y is moved across and the register
  // restored before the jump (`tfr u,x ; puls u ; jmp ,x`), two bytes more
  // than the call it replaces (`jsr ,u ; puls u,pc`). X holds it from
  // wherever it is computed, unless a call comes between. D is no place
  // for an address, but one read from memory to be jumped to and for
  // nothing else is read into D as an integer, when optimising.
  if (!Called)
    return false;
  if (Target.How == TailTarget::InX)
    return !outlivesCall(*Called, *Info.CB);
  const MachineInstr *Def = getDefIgnoringCopies(Info.Callee.getReg(), MRI);
  return Called->hasOneUse() && Def && Def->getOpcode() == TargetOpcode::G_LOAD && MF.getTarget().getOptLevel() != CodeGenOptLevel::None && !F.hasOptNone();
}

/// This is asked before code selection, of a call whose result a return
/// shared with other paths hands back: if the call would be made as a jump,
/// the return gets a copy of its own next to it. It answers from the source
/// what isEligibleForTailCall answers from the lowered arguments, and says no
/// wherever it cannot tell. A wrong yes costs the copy of the return and
/// nothing else: the lowering still decides.
bool MC6809CallLowering::shouldCopyReturnFor(const CallInst &CI) {
  const Function &F = *CI.getFunction();
  const DataLayout &DL = F.getDataLayout();
  if (!EnableTailCalls || !CI.isTailCall() || F.getFnAttribute("disable-tail-calls").getValueAsBool())
    return false;
  // The asker does not check that the call is the last thing in its block.
  // An intrinsic is not turned away: one that becomes a library call is
  // jumped to like any other, and one that becomes code in line costs the
  // copy of the return and no more.
  if (!isLastBeforeReturn(CI))
    return false;
  // A function that makes another call saves registers to keep values over
  // it, and the copy of the return restores them again (`puls u ; lbra g`
  // beside `puls u,pc`): faster, and two bytes longer than the call was.
  // Where size is all that is asked for, the return is copied only when
  // there is no such call.
  if (F.hasMinSize() && any_of(instructions(F), [&](const Instruction &I) { return isa<CallBase>(I) && &I != &CI && !comesToNoCode(I) && !isLastBeforeReturn(I); }))
    return false;
  if (F.isVarArg() || CI.getFunctionType()->isVarArg())
    return false;
  if (!F.hasFnAttribute("no-isr") && (F.hasFnAttribute("interrupt") || F.hasFnAttribute("interrupt-norecurse")))
    return false;

  // A large result goes through a pointer handed over in X, and only a
  // function with the same result has one to pass on.
  Type *RetTy = CI.getType();
  bool LargeResult = isLargeReturnType(RetTy, DL);
  if (LargeResult != isLargeReturnType(F.getReturnType(), DL) || (LargeResult && RetTy != F.getReturnType()))
    return false;
  if (!LargeResult && !RetTy->isVoidTy() && !RetTy->isIntegerTy() && !RetTy->isPointerTy())
    return false;

  // The first word goes in X and the first byte in B. Whatever else there is
  // goes on the stack, in order, a byte to a byte, and has to land on an
  // argument of this function's own of the same size: that very argument,
  // left where it is, or another, written over. A block passed by value is
  // not such an argument.
  for (unsigned I = 0, E = CI.arg_size(); I != E; ++I)
    if (CI.isByValArgument(I))
      return false;
  SmallVector<Type *, 8> CalleeTypes, CallerTypes;
  for (const Value *Arg : CI.args())
    CalleeTypes.push_back(Arg->getType());
  for (const Argument &Arg : F.args())
    CallerTypes.push_back(Arg.getType());
  SmallVector<int64_t, 8> CalleeOffsets, CallerOffsets;
  if (!placeArguments(CalleeTypes, {}, !LargeResult, /*BFree=*/true, CalleeOffsets))
    return false;
  if (!placeOwnArguments(F, CallerOffsets))
    CallerOffsets.assign(F.arg_size(), -1);
  bool XFree = !LargeResult, BFree = true, Writes = false;
  for (unsigned I = 0, E = CI.arg_size(); I != E; ++I) {
    if (CalleeOffsets[I] < 0) {
      (stackSize(CalleeTypes[I]) == 1 ? BFree : XFree) = false;
      continue;
    }
    uint64_t Size = stackSize(CalleeTypes[I]);
    bool Lands = false;
    for (unsigned J = 0, N = F.arg_size(); J != N && !Lands; ++J)
      if (CallerOffsets[J] == CalleeOffsets[I] && stackSize(CallerTypes[J]) == Size && !CallerTypes[J]->isIntegerTy(1)) {
        bool InPlace = CI.getArgOperand(I) == F.getArg(J);
        Lands = InPlace || cheapToWrite(*F.getArg(J), CI);
        Writes |= !InPlace;
      }
    if (!Lands)
      return false;
  }
  // Writing an argument keeps whatever frame the function has, which a call
  // passing its arguments in place may let go. Where size is asked for, the
  // return is then not copied: the copy repeats the epilogue, and the writes
  // do not pay for it.
  if (Writes && F.hasOptSize())
    return false;
  if (CI.getCalledFunction())
    return true;

  // A call through a pointer is a jump where isEligibleForTailCall finds the
  // target can reach it simply: read from a global by the jump itself, with
  // nothing written to memory since it was read (`jmp [handler]`); in X,
  // when no argument travels there and no other call comes between; or in
  // D, read from memory for the call alone, when no argument travels in B.
  const Value *Called = CI.getCalledOperand();
  const auto *Read = dyn_cast<LoadInst>(Called);
  if (Read) {
    APInt Step(DL.getIndexSizeInBits(0), 0);
    const auto *Global = dyn_cast<GlobalVariable>(Read->getPointerOperand()->stripAndAccumulateConstantOffsets(DL, Step, /*AllowNonInbounds=*/true));
    bool OS9 = F.getParent()->getTargetTriple().isOSOS9();
    if (Global && Global->getAddressSpace() != MC6809::AS_DirectPage && !Global->isThreadLocal() && (!OS9 || getOS9GlobalTargetFlags(Global) != MC6809::MO_NO_FLAGS) && memoryUnchangedBetween(*Read, CI))
      return true;
  }
  if (XFree && !outlivesCall(*Called, CI))
    return true;
  return BFree && Read && Called->hasOneUse();
}

/// An argument's slot, which this function writes before a jump: it no longer
/// holds the argument for the whole function. Every pass that would read the
/// slot again in place of the value read where the function starts (a fold
/// into an instruction that uses it, a rematerialisation, a load moved to
/// its use) asks either whether the object is immutable or whether the load
/// is invariant, so both are taken back, for this slot alone. Its one load
/// was made by lowerFormalArguments, in the entry block; the store reuses the
/// same frame index, so every later pass sees the two touch the same object
/// and keeps them in order.
static void makeArgumentWritable(MachineFunction &MF, int FI) {
  MachineFrameInfo &MFI = MF.getFrameInfo();
  if (!MFI.isImmutableObjectIndex(FI))
    return;
  MFI.setIsImmutableObjectIndex(FI, false);
  const MachineRegisterInfo &MRI = MF.getRegInfo();
  for (MachineBasicBlock &MBB : MF)
    for (MachineInstr &MI : MBB) {
      if (MI.getOpcode() != TargetOpcode::G_LOAD || !MI.hasOneMemOperand())
        continue;
      const MachineInstr *Addr = MRI.getVRegDef(MI.getOperand(1).getReg());
      if (!Addr || Addr->getOpcode() != TargetOpcode::G_FRAME_INDEX || Addr->getOperand(1).getIndex() != FI)
        continue;
      const MachineMemOperand *MMO = *MI.memoperands_begin();
      MI.setMemRefs(MF, {MF.getMachineMemOperand(MMO->getPointerInfo(), MMO->getFlags() & ~MachineMemOperand::MOInvariant, MMO->getMemoryType(), MMO->getBaseAlign(), MMO->getAAInfo())});
    }
}

/// Make a call in tail position as a jump: the callee returns straight to this
/// function's caller. Nothing is pushed and nothing is popped; the register
/// arguments are set and the frame, if any, is taken down ahead of the jump
/// like ahead of a return.
bool MC6809CallLowering::lowerTailCall(MachineIRBuilder &MIRBuilder, CallLoweringInfo &Info, SmallVectorImpl<ArgInfo> &OutArgs, const TailTarget &Target) const {
  MachineFunction &MF = MIRBuilder.getMF();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const TargetRegisterInfo &TRI = *MF.getSubtarget().getRegisterInfo();

  // Each kind of jump names the registers it reads as implicit uses.
  static const unsigned Opcodes[] = {MC6809::TailJump, MC6809::TailJumpX, MC6809::TailJumpD, MC6809::TailJumpAtX, MC6809::TailJumpAtGlobal, MC6809::TailJumpAtStack};
  auto Jump = MIRBuilder.buildInstrNoInsert(Opcodes[Target.How]);
  switch (Target.How) {
  case TailTarget::Named:
    Jump.add(Info.Callee);
    break;
  case TailTarget::AtX:
  case TailTarget::AtStack:
    Jump.addImm(Target.Offset);
    break;
  case TailTarget::AtGlobal:
    Jump.addGlobalAddress(Target.Global, Target.Offset, Target.Flags);
    break;
  default:
    break;
  }
  Jump.addRegMask(TRI.getCallPreservedMask(MF, Info.CallConv));

  for (const TailStore &Store : Target.Stores)
    makeArgumentWritable(MF, Store.FrameIndex);

  MC6809TailCallArgsHandler Handler(MIRBuilder, Jump, MRI, Target.Stores);
  MC6809ValueAssigner Assigner(/*IsIncoming=*/false, MRI, MF);
  if (!determineAndHandleAssignments(Handler, Assigner, OutArgs, MIRBuilder, Info.CallConv, Info.IsVarArg))
    return false;
  Handler.finish();
  // In D the target is the integer an accumulator holds; saying so is what
  // lets one read from memory be read straight into D.
  if (Target.How == TailTarget::InX)
    MIRBuilder.buildCopy(Register(MC6809::IX), Info.Callee.getReg());
  else if (Target.How == TailTarget::InD)
    MIRBuilder.buildCopy(Register(MC6809::AD), MIRBuilder.buildPtrToInt(LLT::scalar(16), Info.Callee.getReg()).getReg(0));
  else if (Target.How == TailTarget::AtX && Target.Base.isValid())
    MIRBuilder.buildCopy(Register(MC6809::IX), Target.Base);

  MIRBuilder.insertInstr(Jump);
  Info.LoweredTailCall = true;
  return true;
}

bool MC6809CallLowering::lowerCall(MachineIRBuilder &MIRBuilder, CallLoweringInfo &Info) const {
  MachineFunction &MF = MIRBuilder.getMF();
  MachineRegisterInfo &MRI = MF.getRegInfo();
  const DataLayout &DL = MF.getDataLayout();
  const MC6809Subtarget &STI = MF.getSubtarget<MC6809Subtarget>();
  const TargetRegisterInfo &TRI = *STI.getRegisterInfo();

  bool IsIndirect = Info.Callee.isReg();

  if (Info.IsTailCall || Info.IsMustTailCall) {
    SmallVector<ArgInfo, 8> TailArgs;
    for (auto &OrigArg : Info.OrigArgs)
      splitToValueTypes(OrigArg, TailArgs, DL);
    // A large result goes where this function's own was to go: the callee is
    // handed the pointer this function received, in the same register.
    if (Register OwnResult = MF.getInfo<MC6809FunctionInfo>()->SRetReturnReg; OwnResult.isValid() && isLargeReturnType(Info.OrigRet.Ty, DL))
      TailArgs.insert(TailArgs.begin(), hiddenResultPointer(OwnResult, MF.getFunction().getContext()));
    TailTarget Target;
    if (isEligibleForTailCall(MIRBuilder, Info, TailArgs, Target))
      return lowerTailCall(MIRBuilder, Info, TailArgs, Target);
    if (Info.IsMustTailCall)
      report_fatal_error("musttail call cannot be made as a jump");
  }

  // Generate the setup call frame pseudo instruction. This will record the size
  // of the outgoing stack frame once it's known. Usually, all such pseudos can
  // be folded into the prolog/epilog of the function without emitting any
  // additional code.
  auto CallSeqStart = MIRBuilder.buildInstr(MC6809::ADJCALLSTACKDOWN);

  // For direct calls, emit LBSR <symbol> (3 bytes).
  // For indirect calls, emit JSR ,REG where REG is one of X/Y/U
  // and holds the function pointer value (2 bytes, postbyte selects
  // the register). The MC6809 backend's JSRi_o0 form constrains the
  // operand to INDEX16 so the regalloc picks an available index
  // register; if none is free at the call site it spills as usual.
  // (NOT JSRi_o0I — that's the indirect form jsr [,REG] which
  // would treat REG as a pointer to the function pointer rather
  // than the function pointer itself.)
  //
  // Bug #268: pre-constrain the callee vreg to INDEX16 so it has a
  // register class by the time the verifier sees the JSRi_o0. Without
  // this, the vreg arrives as a generic (no-class) reg from the
  // pointer-typed function-pointer operand, and -verify-machineinstrs
  // flags it as "Expect register class INDEX16 but got nothing".
  // The setRegClass call is safe regardless of the vreg's prior state:
  // for a generic vreg it assigns the class; for an already-classed
  // vreg setRegClass would be too aggressive, so we check first.
  if (IsIndirect && Info.Callee.getReg().isVirtual() && MRI.getRegClassOrNull(Info.Callee.getReg()) == nullptr)
    MRI.setRegClass(Info.Callee.getReg(), &MC6809::INDEX16RegClass);
  auto Call = MIRBuilder.buildInstrNoInsert(IsIndirect ? MC6809::JSRi_o0 : MC6809::LongBranchSubroutine).add(Info.Callee).addRegMask(TRI.getCallPreservedMask(MF, Info.CallConv));

  SmallVector<ArgInfo, 8> OutArgs;
  for (auto &OrigArg : Info.OrigArgs) {
    splitToValueTypes(OrigArg, OutArgs, DL);
  }

  // gcc6809 sret convention: when the callee returns a value larger than
  // 2 bytes (i32, i64, structs, …), the caller allocates a buffer on its
  // own stack frame, passes the buffer's address as an implicit first
  // pointer arg in IX, and the callee writes the result through that
  // pointer. After the call, we G_LOAD the result back from the buffer
  // into the original return-value vreg.
  bool UseSret = !Info.OrigRet.Ty->isVoidTy() && isLargeReturnType(Info.OrigRet.Ty, DL);
  int SRetFI = -1;
  Register SRetAddrVReg;
  if (UseSret) {
    LLT PtrLLT = LLT::pointer(0, 16);
    uint64_t RetSize = DL.getTypeStoreSize(Info.OrigRet.Ty).getKnownMinValue();
    SRetFI = MF.getFrameInfo().CreateStackObject(RetSize, Align(1),
                                                 /*isSpillSlot=*/false);
    auto FIReg = MIRBuilder.buildFrameIndex(PtrLLT, SRetFI);
    SRetAddrVReg = FIReg.getReg(0);
    OutArgs.insert(OutArgs.begin(), hiddenResultPointer(SRetAddrVReg, Info.OrigRet.Ty->getContext()));
  }

  SmallVector<ArgInfo, 8> InArgs;
  if (!Info.OrigRet.Ty->isVoidTy() && !UseSret)
    splitToValueTypes(Info.OrigRet, InArgs, DL);

  // Copy arguments from virtual registers to their real physical locations.
  // For variadic calls, gcc6809 puts ALL args on the stack (named and
  // variadic alike), so we just propagate Info.IsVarArg through to the
  // assigner and let it dispatch to CC_MC6809_VarArgs (all-on-stack)
  // for the whole call.
  MC6809OutgoingArgsHandler ArgsHandler(MIRBuilder, Call, MRI);
  MC6809ValueAssigner ArgsAssigner(/*IsIncoming=*/false, MRI, MF);
  if (!determineAndHandleAssignments(ArgsHandler, ArgsAssigner, OutArgs, MIRBuilder, Info.CallConv, Info.IsVarArg))
    return false;

  // Insert the call once the outgoing arguments are in place.
  MIRBuilder.insertInstr(Call);

  uint64_t StackSize = ArgsAssigner.StackSize;

  if (UseSret) {
    // Load the result back from the sret buffer into the call's
    // original return-value vreg(s). For a single-vreg return (the
    // common case for i32/i64), this is one G_LOAD; the legalizer
    // will narrow it as needed.
    assert(Info.OrigRet.Regs.size() == 1 && "multi-vreg sret returns not yet supported");
    LLT RetLLT = MRI.getType(Info.OrigRet.Regs[0]);
    auto *MMO = MF.getMachineMemOperand(MachinePointerInfo::getFixedStack(MF, SRetFI), MachineMemOperand::MOLoad, RetLLT, Align(1));
    MIRBuilder.buildLoad(Info.OrigRet.Regs[0], SRetAddrVReg, *MMO);
  } else if (!Info.OrigRet.Ty->isVoidTy()) {
    // Copy the return value from its physical location into a virtual register.
    MC6809IncomingReturnHandler RetHandler(MIRBuilder, MRI, Call);
    MC6809ValueAssigner RetAssigner(/*IsIncoming=*/true, MRI, MF, /*IsReturn=*/true);
    if (!determineAndHandleAssignments(RetHandler, RetAssigner, InArgs, MIRBuilder, Info.CallConv, /*IsVarArg=*/false))
      return false;
    StackSize = std::max(StackSize, RetAssigner.StackSize);
  }

  // A pointer argument the callee hands back (memset, memcpy and memmove
  // return their destination) comes back where a pointer result would, so
  // the caller need not keep its own copy across the call: what follows in
  // this block uses the returned value instead.
  Register Returned, ReturnedArg;
  if (Info.OrigRet.Ty->isVoidTy()) {
    for (const ArgInfo &OrigArg : Info.OrigArgs) {
      if (OrigArg.Regs.size() != 1 || OrigArg.Flags.empty() || !OrigArg.Flags[0].isReturned() || !OrigArg.Ty->isPointerTy())
        continue;
      ReturnedArg = OrigArg.Regs[0];
      Returned = MRI.createGenericVirtualRegister(MRI.getType(ReturnedArg));
      SmallVector<ArgInfo, 1> RetArgs;
      splitToValueTypes(ArgInfo({Returned}, OrigArg.Ty, 0), RetArgs, DL);
      MC6809IncomingReturnHandler RetHandler(MIRBuilder, MRI, Call);
      MC6809ValueAssigner RetAssigner(/*IsIncoming=*/true, MRI, MF, /*IsReturn=*/true);
      if (!determineAndHandleAssignments(RetHandler, RetAssigner, RetArgs, MIRBuilder, Info.CallConv, /*IsVarArg=*/false))
        return false;
      break;
    }
  }

  // Now that the size of the argument stack region is known, the setup call
  // frame pseudo can be given its arguments.
  CallSeqStart.addImm(StackSize).addImm(0);

  // Generate the call frame destroy pseudo with the correct sizes.
  MIRBuilder.buildInstr(MC6809::ADJCALLSTACKUP).addImm(StackSize).addImm(0);

  if (Returned) {
    GISelChangeObserver *Observer = MIRBuilder.getObserver();
    for (MachineInstr &MI : make_range(MIRBuilder.getInsertPt(), MIRBuilder.getMBB().end())) {
      if (MI.isDebugInstr() || !MI.readsRegister(ReturnedArg, /*TRI=*/nullptr))
        continue;
      if (Observer)
        Observer->changingInstr(MI);
      for (MachineOperand &MO : MI.uses())
        if (MO.isReg() && MO.getReg() == ReturnedArg)
          MO.setReg(Returned);
      if (Observer)
        Observer->changedInstr(MI);
    }
  }

  // Mark the function as having calls so the register allocator knows to
  // preserve caller-saved registers and the frame pointer.
  MF.getFrameInfo().setHasCalls(true);
  MF.getFrameInfo().setAdjustsStack(true);
  return true;
}

void MC6809CallLowering::splitToValueTypes(const ArgInfo &OrigArg, SmallVectorImpl<ArgInfo> &SplitArgs, const DataLayout &DL) const {
  size_t OldSize = SplitArgs.size();
  CallLowering::splitToValueTypes(OrigArg, SplitArgs, DL, CallingConv::C);
  auto NewArgs = make_range(SplitArgs.begin() + OldSize, SplitArgs.end());

  // (Note: for i64, NumNew is typically 1 here — the full 4-way split
  // to i16 happens later in determineAssignments, not in splitToValueTypes.
  // The middle-piece CC fix is in MC6809CallingConv.td instead.)

  // Transfer is-pointer information from LLTs to argument flags.
  SmallVector<LLT> SplitLLTs;
  computeValueLLTs(DL, *OrigArg.Ty, SplitLLTs);
  assert((size_t)size(NewArgs) == SplitLLTs.size());
  for (const auto &I : zip(NewArgs, SplitLLTs))
    std::apply(adjustArgFlags, I);
}
