//===-- ABIMC6809.cpp -----------------------------------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Minimal MC6809 ABI plugin for lldb (Motorola 6809 / Hitachi 6309).
//
// Register layout matches the DWARF numbering defined in
// llvm/lib/Target/MC6809/MC6809RegisterInfo.td:
//
//   D  =  0 (16-bit; composed of A:B)
//   X  =  1
//   Y  =  2
//   U  =  3  (user stack / frame pointer)
//   S  =  4  (hardware stack pointer)
//   PC =  5
//   A  =  8  (high byte of D)
//   B  =  9  (low  byte of D)
//   CC = 10  (condition codes)
//   DP = 11  (direct-page register)
//
// The standard MC6809 calling convention used by llvm-mc6809:
//   - S is the active hardware stack pointer.
//   - U is used as a frame pointer when a function needs one.
//   - JSR / BSR pushes a 2-byte big-endian return address onto S;
//     PC high at S+0, PC low at S+1.
//   - Prologue: PSHS U; TFR S,U; LEAS -N,S
//     Frame layout post-prologue:
//       [return addr hi] <- U+0
//       [return addr lo] <- U+1
//       [old U hi]       <- U+2
//       [old U lo]       <- U+3
//       [locals...]      <- U+4...
//     CFA at function entry = S + 2 (caller's PC just below S).
//
//===----------------------------------------------------------------------===//

#include "ABIMC6809.h"

#include "lldb/Core/Module.h"
#include "lldb/Core/PluginManager.h"
#include "lldb/Core/Value.h"
#include "lldb/Symbol/UnwindPlan.h"
#include "lldb/Target/Process.h"
#include "lldb/Target/RegisterContext.h"
#include "lldb/Target/StackFrame.h"
#include "lldb/Target/Target.h"
#include "lldb/Target/Thread.h"
#include "lldb/Utility/ConstString.h"
#include "lldb/Utility/DataExtractor.h"
#include "lldb/Utility/LLDBLog.h"
#include "lldb/Utility/Log.h"
#include "lldb/Utility/RegisterValue.h"
#include "lldb/ValueObject/ValueObjectConstResult.h"
#include "lldb/ValueObject/ValueObjectMemory.h"
#include "lldb/ValueObject/ValueObjectRegister.h"

#include "llvm/IR/DerivedTypes.h"
#include "llvm/MC/MCAsmInfo.h"
#include "llvm/MC/MCDwarf.h"
#include "llvm/MC/MCRegisterInfo.h"
#include "llvm/MC/MCTargetOptions.h"
#include "llvm/MC/TargetRegistry.h"
#include "llvm/TargetParser/Triple.h"
#include <optional>
#include <utility>
#include <vector>

using namespace lldb;
using namespace lldb_private;

LLDB_PLUGIN_DEFINE(ABIMC6809)

// DWARF register numbers (must match MC6809RegisterInfo.td).
enum dwarf_regnums {
  dwarf_d   =  0,  // D (16-bit, A:B)
  dwarf_x   =  1,  // X
  dwarf_y   =  2,  // Y
  dwarf_u   =  3,  // U (frame pointer)
  dwarf_s   =  4,  // S (stack pointer)
  dwarf_pc  =  5,  // PC
  dwarf_w   =  6,  // W (6309, E:F)
  dwarf_v   =  7,  // V (6309)
  dwarf_a   =  8,  // A (high byte of D)
  dwarf_b   =  9,  // B (low  byte of D)
  dwarf_cc  = 10,  // CC
  dwarf_dp  = 11,  // DP
  dwarf_e   = 14,  // E (6309, high byte of W)
  dwarf_f   = 15,  // F (6309, low  byte of W)
  dwarf_q   = 16,  // Q (6309, D:W)
  dwarf_md  = 17,  // MD (6309)
};

static const RegisterInfo g_register_infos[] = {
    // name   alt    size  offset  encoding      format
    {"d",   "d",   2, 0, eEncodingUint, eFormatHex,
     {dwarf_d,  dwarf_d,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"x",   "x",   2, 2, eEncodingUint, eFormatHex,
     {dwarf_x,  dwarf_x,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"y",   "y",   2, 4, eEncodingUint, eFormatHex,
     {dwarf_y,  dwarf_y,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"u",   "u",   2, 6, eEncodingUint, eFormatHex,
     {dwarf_u,  dwarf_u,  LLDB_REGNUM_GENERIC_FP,  LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"s",   "sp",  2, 8, eEncodingUint, eFormatHex,
     {dwarf_s,  dwarf_s,  LLDB_REGNUM_GENERIC_SP,  LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"pc",  "pc",  2, 10, eEncodingUint, eFormatHex,
     {dwarf_pc, dwarf_pc, LLDB_REGNUM_GENERIC_PC,  LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    // The 6309's own registers. A stub sends them only for a 6309, and lldb
    // gives a stub's register these numbers by its name.
    {"w",   "w",   2, 12, eEncodingUint, eFormatHex,
     {dwarf_w,  dwarf_w,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"v",   "v",   2, 14, eEncodingUint, eFormatHex,
     {dwarf_v,  dwarf_v,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"a",   "a",   1, 16, eEncodingUint, eFormatHex,
     {dwarf_a,  dwarf_a,  LLDB_REGNUM_GENERIC_ARG1, LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"b",   "b",   1, 17, eEncodingUint, eFormatHex,
     {dwarf_b,  dwarf_b,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"cc",  "cc",  1, 18, eEncodingUint, eFormatHex,
     {dwarf_cc, dwarf_cc, LLDB_REGNUM_GENERIC_FLAGS, LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"dp",  "dp",  1, 19, eEncodingUint, eFormatHex,
     {dwarf_dp, dwarf_dp, LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"e",   "e",   1, 20, eEncodingUint, eFormatHex,
     {dwarf_e,  dwarf_e,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"f",   "f",   1, 21, eEncodingUint, eFormatHex,
     {dwarf_f,  dwarf_f,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"q",   "q",   4, 22, eEncodingUint, eFormatHex,
     {dwarf_q,  dwarf_q,  LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
    {"md",  "md",  1, 26, eEncodingUint, eFormatHex,
     {dwarf_md, dwarf_md, LLDB_INVALID_REGNUM,     LLDB_INVALID_REGNUM, LLDB_INVALID_REGNUM},
     nullptr, nullptr, nullptr},
};

static const uint32_t k_num_register_infos =
    sizeof(g_register_infos) / sizeof(RegisterInfo);

const RegisterInfo *ABIMC6809::GetRegisterInfoArray(uint32_t &count) {
  count = k_num_register_infos;
  return g_register_infos;
}

ABISP ABIMC6809::CreateInstance(lldb::ProcessSP process_sp,
                                 const ArchSpec &arch) {
  if (arch.GetTriple().getArch() == llvm::Triple::mc6809)
    return ABISP(new ABIMC6809(std::move(process_sp), MakeMCRegisterInfo(arch)));
  return ABISP();
}

bool ABIMC6809::PrepareTrivialCall(Thread &, addr_t, addr_t, addr_t,
                                    llvm::ArrayRef<addr_t>) const {
  return false;
}

bool ABIMC6809::GetArgumentValues(Thread &, ValueList &) const {
  return false;
}

Status ABIMC6809::SetReturnValueObject(StackFrameSP &, ValueObjectSP &) {
  return Status();
}

ValueObjectSP ABIMC6809::GetReturnValueObjectImpl(Thread &,
                                                   CompilerType &) const {
  return ValueObjectSP();
}

namespace {
/// The frame state at function entry, as the compiler states it: the CFA is
/// a register plus an offset, and each saved register is at an offset from
/// the CFA.
struct EntryFrame {
  uint32_t cfa_reg = LLDB_INVALID_REGNUM;
  int32_t cfa_offset = 0;
  std::vector<std::pair<uint32_t, int32_t>> at_cfa;
};
} // namespace

/// Decode the CIE initial instructions the MC6809 backend registers on its
/// MCAsmInfo (createMC6809MCAsmInfo in MC6809MCTargetDesc.cpp): a def_cfa and
/// offset rules, nothing else.  The rules are written down once, in the
/// compiler, and both plans below are built from them.  std::nullopt on
/// anything else.
static std::optional<EntryFrame> DecodeEntryFrame(const llvm::MCAsmInfo &mai) {
  EntryFrame frame;
  bool have_cfa = false;
  for (const llvm::MCCFIInstruction &inst : mai.getInitialFrameState()) {
    switch (inst.getOperation()) {
    case llvm::MCCFIInstruction::OpDefCfa:
      frame.cfa_reg = inst.getRegister();
      frame.cfa_offset = static_cast<int32_t>(inst.getOffset());
      have_cfa = true;
      break;
    case llvm::MCCFIInstruction::OpOffset:
      frame.at_cfa.emplace_back(inst.getRegister(),
                                static_cast<int32_t>(inst.getOffset()));
      break;
    default:
      return std::nullopt;
    }
  }
  if (!have_cfa)
    return std::nullopt;
  return frame;
}

UnwindPlanSP ABIMC6809::CreateEntryFrameUnwindPlan(bool default_plan) {
  if (!m_mc_register_info_up)
    return nullptr;
  const llvm::MCRegisterInfo &mri = *m_mc_register_info_up;
  Log *log = GetLog(LLDBLog::Unwind);

  // A property of the target, not of a process: decode it once.
  static const std::optional<EntryFrame> entry =
      [&]() -> std::optional<EntryFrame> {
    llvm::Triple triple("mc6809");
    std::string error;
    const llvm::Target *target =
        llvm::TargetRegistry::lookupTarget(triple, error);
    if (!target) {
      LLDB_LOG(log, "ABIMC6809: no LLVM target for {0}: {1}", triple.str(),
               error);
      return std::nullopt;
    }
    std::unique_ptr<llvm::MCAsmInfo> mai(
        target->createMCAsmInfo(mri, triple, llvm::MCTargetOptions()));
    if (!mai)
      return std::nullopt;
    std::optional<EntryFrame> decoded = DecodeEntryFrame(*mai);
    if (!decoded)
      LLDB_LOG(log, "ABIMC6809: could not decode the MC6809 CIE initial "
                    "instructions; no unwind plan");
    return decoded;
  }();
  if (!entry)
    return nullptr;

  uint32_t ra = mri.getDwarfRegNum(mri.getRARegister(), false);
  bool have_ra = false;
  UnwindPlan::Row row;
  row.GetCFAValue().SetIsRegisterPlusOffset(entry->cfa_reg, entry->cfa_offset);
  for (const auto &[reg, offset] : entry->at_cfa) {
    row.SetRegisterLocationToAtCFAPlusOffset(reg, offset, true);
    have_ra |= reg == ra;
  }
  if (!have_ra) {
    LLDB_LOG(log, "ABIMC6809: the MC6809 CIE has no rule for the PC");
    return nullptr;
  }
  // The CFA is the caller's value of the register it is defined by: S, as
  // it was before the call pushed the return address.
  row.SetRegisterLocationToIsCFAPlusOffset(entry->cfa_reg, 0, true);

  auto plan_sp = std::make_shared<UnwindPlan>(eRegisterKindDWARF);
  if (default_plan) {
    // A frame lldb knows nothing else about, anywhere in its function: U
    // may hold the function's own value by now, and a register this plan
    // does not describe cannot be recovered in the caller's frame, so it
    // must read as undefined there rather than as the callee's value.  lldb
    // requires this of a default plan and asserts on it.
    row.SetRegisterLocationToUnspecified(dwarf_u, true);
    row.SetUnspecifiedRegistersAreUndefined(true);
    plan_sp->SetSourceName("mc6809 default unwind plan");
    plan_sp->SetUnwindPlanValidAtAllInstructions(eLazyBoolNo);
  } else {
    plan_sp->SetSourceName("mc6809 at-func-entry default");
  }
  plan_sp->SetSourcedFromCompiler(eLazyBoolNo);
  plan_sp->AppendRow(std::move(row));
  plan_sp->SetReturnAddressRegister(ra);
  return plan_sp;
}

UnwindPlanSP ABIMC6809::CreateFunctionEntryUnwindPlan() {
  return CreateEntryFrameUnwindPlan(/*default_plan=*/false);
}

UnwindPlanSP ABIMC6809::CreateDefaultUnwindPlan() {
  return CreateEntryFrameUnwindPlan(/*default_plan=*/true);
}

// The calling convention (MC6809_CSR in llvm/lib/Target/MC6809/
// MC6809CallingConv.td) preserves Y and U across a call; S comes back
// where it was, and DP is never changed by compiled code.  D (A:B), X and
// CC belong to the callee.
bool ABIMC6809::RegisterIsVolatile(const RegisterInfo *reg_info) {
  if (!reg_info)
    return false;
  const char *name = reg_info->name;
  if (!name)
    return false;
  return !(strcmp(name, "y") == 0 || strcmp(name, "u") == 0 ||
           strcmp(name, "s") == 0 || strcmp(name, "dp") == 0);
}

void ABIMC6809::Initialize() {
  PluginManager::RegisterPlugin(GetPluginNameStatic(),
                                "ABI for Motorola MC6809 / Hitachi HD6309",
                                CreateInstance);
}

void ABIMC6809::Terminate() {
  PluginManager::UnregisterPlugin(CreateInstance);
}
