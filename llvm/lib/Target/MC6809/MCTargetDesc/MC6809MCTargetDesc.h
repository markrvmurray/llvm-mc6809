//===-- MC6809MCTargetDesc.h - MC6809 Target Descriptions -------------*- C++ -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file provides MC6809 specific target descriptions.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MCTARGETDESC_MC6809MCTARGETDESC_H
#define LLVM_LIB_TARGET_MC6809_MCTARGETDESC_MC6809MCTARGETDESC_H

#include "llvm/ADT/Sequence.h"
#include "llvm/MC/MCInstrDesc.h"
#include "llvm/Support/DataTypes.h"
#include "llvm/TargetParser/Triple.h"

#include <memory>

namespace llvm {

class FeatureBitset;
class MCAsmBackend;
class MCCodeEmitter;
class MCContext;
class MCInstrInfo;
class MCObjectTargetWriter;
class MCRegisterInfo;
class MCSubtargetInfo;
class MCTargetOptions;
class StringRef;
class Target;
class Triple;
class raw_pwrite_stream;

Target &getTheMC6809Target();

namespace mc6809 {
/// The subtarget feature string \p FS augmented with the features the triple
/// implies: "+os9" for the OS-9 program-module environment.
std::string tripleFeatures(const Triple &TT, StringRef FS);
} // namespace mc6809

MCInstrInfo *createMC6809MCInstrInfo();

/// Creates a machine code emitter for MC6809.
MCCodeEmitter *createMC6809MCCodeEmitter(const MCInstrInfo &MCII, MCContext &Ctx);

/// Creates an assembly backend for MC6809.
MCAsmBackend *createMC6809AsmBackend(const Target &T, const MCSubtargetInfo &STI, const MCRegisterInfo &MRI, const llvm::MCTargetOptions &TO);

/// Creates an ELF object writer for MC6809.
std::unique_ptr<MCObjectTargetWriter> createMC6809ELFObjectWriter(uint8_t OSABI);

} // end namespace llvm

#define GET_REGINFO_ENUM
#include "MC6809GenRegisterInfo.inc"

#define GET_INSTRINFO_ENUM
#include "MC6809GenInstrInfo.inc"

#define GET_SUBTARGETINFO_ENUM
#include "MC6809GenSubtargetInfo.inc"

namespace llvm {
template <> struct enum_iteration_traits<decltype(MC6809::NoRegister)> {
  static constexpr bool IsIterable = true;
};

namespace MC6809Op {

enum OperandType : unsigned { OPERAND_IMM8 = MCOI::OPERAND_FIRST_TARGET, OPERAND_ADDR8, OPERAND_ADDR16, OPERAND_IMM16, OPERAND_IMM3, OPERAND_ADDR24, OPERAND_IMM24, OPERAND_ADDR13, OPERAND_IMM4 };

} // namespace MC6809Op

namespace MC6809 {

enum TSFlag {
  // Bit 0: the instruction addresses memory with an 8-bit direct-page (page-0)
  // absolute address. A symbol operand of such an instruction is truncated to
  // its low byte (VK_ADDR8); address-computing forms (LEA, extended, immediate,
  // indexed) leave this clear and keep a full 16-bit reference.
  TSFlagDirectPageAddr = (1 << 0),
  // Bits 1-2: the number of bytes (0, 1 or 2) the instruction's indexed
  // operand post-increments its index register by (`,x+` / `,x++`).
  TSFlagPostIncrementShift = 1,
  TSFlagPostIncrementMask = (3 << TSFlagPostIncrementShift),
  // Bits 3-4: likewise the bytes it pre-decrements the index register by
  // (`,-x` / `,--x`).
  TSFlagPreDecrementShift = 3,
  TSFlagPreDecrementMask = (3 << TSFlagPreDecrementShift),
  // Bits 5-13: what the instruction leaves in the flags, for one whose Z
  // says whether a register is zero (FlagValueOf in MC6809InstrFormats.td).
  // Bit 5: it is such an instruction. Bits 6-10: the hardware encoding of
  // the register. Bit 11: N is that register's sign. Bit 12: V is left
  // clear. Bit 13: C is left as it was.
  TSFlagValueFlags = (1 << 5),
  TSFlagValueEncShift = 6,
  TSFlagValueEncMask = (0x1f << TSFlagValueEncShift),
  TSFlagValueSign = (1 << 11),
  TSFlagValueClearsV = (1 << 12),
  TSFlagValueKeepsC = (1 << 13)
};

/// The number of bytes an instruction post-increments its index register by.
inline unsigned getPostIncrementBytes(uint64_t TSFlags) { return (TSFlags & TSFlagPostIncrementMask) >> TSFlagPostIncrementShift; }

/// The number of bytes an instruction pre-decrements its index register by.
inline unsigned getPreDecrementBytes(uint64_t TSFlags) { return (TSFlags & TSFlagPreDecrementMask) >> TSFlagPreDecrementShift; }

/// Whether an instruction's indexed operand steps its index register. Such an
/// instruction defines the index register, but its result and its flags
/// belong to the value it moves or computes, not to the stepped address.
inline bool stepsIndexRegister(uint64_t TSFlags) { return getPostIncrementBytes(TSFlags) || getPreDecrementBytes(TSFlags); }

bool isDirectPageSectionName(StringRef Name);
} // namespace MC6809
} // namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MCTARGETDESC_MC6809MCTARGETDESC_H
