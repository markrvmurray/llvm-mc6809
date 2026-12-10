//===-- MC6809InstFormats.td - MC6809 Instruction Formats ----------*- tablegen -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// MC6809 Instruction Format Definitions.
//
//===----------------------------------------------------------------------===//

/// Predicates. Useful for limiting instructions to particular hardware modes
/// or particular hardware implementations.
def IsHD6309 : Predicate<"Subtarget->has6309()">, AssemblerPredicate<(all_of Feature6309), "Feature6309"> {
  let PredicateName = "IsHD6309";
}
def NotHD6309 : Predicate<"!Subtarget->has6309()">, AssemblerPredicate<(all_of Feature6309), ""> {
  let PredicateName = "IsHD6309";
}
def IsOS9 : Predicate<"Subtarget->isOS9()">, AssemblerPredicate<(all_of FeatureOS9), "os9"> {
  let PredicateName = "IsOS9";
}

/// Makes sure that immediate mode operands fit into the required bit field
/// size.  See also *isImm_8 functions in MC6809 code.
class MC6809AsmOperand<string name> : AsmOperandClass {
  let Name = name;
  let DiagnosticType = !strconcat("Invalid", name);
}

class ImmediateAsmOperand<string name> : MC6809AsmOperand<name> {
  let RenderMethod = "addImmOperands";
  let DiagnosticType = "immediate";
}

class PCRelativeOperand<string name> : MC6809AsmOperand<name>;

class RelativeOperand<string name> : MC6809AsmOperand<name>;

class Addr8Operand<string name> : MC6809AsmOperand<name>;

class Addr16Operand<string name> : MC6809AsmOperand<name>;

def imm3 : Operand<i32> {
  let ParserMatchClass = ImmediateAsmOperand<"Imm3">;
  let EncoderMethod = "encodeImm3";
}

def imm8 : Operand<i32> {
  let ParserMatchClass = ImmediateAsmOperand<"Imm8">;
  let EncoderMethod = "encodeImm<MC6809::Imm8, 1>";
}

def imm16 : Operand<i32> {
  let ParserMatchClass = ImmediateAsmOperand<"Imm16">;
  let EncoderMethod = "encodeImm<MC6809::Imm16, 1>";
}

// The OS-9 system-call function code that follows SWI2 in-line: a byte, given
// as a bare expression (`os9 I$Write`, as lwasm and the Microware assembler
// spell it) or with an immediate mark (`os9 #$8A`).
def os9code : Operand<i32> {
  let ParserMatchClass = ImmediateAsmOperand<"Imm8">;
  let EncoderMethod = "encodeImm<MC6809::Imm8, 2>";
}


// A PC-relative displacement is signed: the disassembler sign-extends it, so
// the MCInst holds the same value the assembler put there, and anything that
// adds it to an address (the printer, MCInstrAnalysis::evaluateBranch) gets
// the target rather than a point 256 or 64K bytes past it.
def pcrel8 : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel8">;
  let EncoderMethod = "encodeImm<MC6809::PCRel8, 1>";
  let PrintMethod = "printBranchOperand8";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<8>";
}

// PC-relative operands for indexed addressing modes (opcode + postbyte + offset).
// Fixup offset is 2, not 1, because the postbyte sits between the opcode and offset.
//
// Note the distinct ParserMatchClass `PCRel8Idx` (vs the `PCRel8` used for
// short branches above): in the asm parser, isPCRel8Idx() rejects symbol
// references so the matcher always picks the 16-bit indexed form for any
// label operand. The 8-bit indexed form is reserved for numeric literal
// offsets whose range can be checked at parse time. This was bug #68 —
// the assembler has no relaxation rule to grow o8PC into o16PC, and
// indexed PC-rel ops routinely target labels (jump tables, etc) far
// outside the ±127 byte range. See MC6809AsmParser::isPCRel8Idx for the
// full reasoning.
def pcrel8_idx : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel8Idx">;
  let EncoderMethod = "encodeImm<MC6809::PCRel8, 2>";
  let PrintMethod = "printBranchOperand8";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<8>";
}

def pcrel16 : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel16">;
  let EncoderMethod = "encodeImm<MC6809::PCRel16, 1>";
  let PrintMethod = "printBranchOperand16";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<16>";
}

def pcrel16_idx : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel16">;
  let EncoderMethod = "encodeImm<MC6809::PCRel16, 2>";
  let PrintMethod = "printBranchOperand16";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<16>";
}

// PC-relative operands for immediate-indexed addressing (opcode + imm + postbyte + offset).
// Fixup offset is 3. Same strict matcher as pcrel8_idx — see the comment
// on pcrel8_idx and MC6809AsmParser::isPCRel8Idx for the bug #68 reasoning.
def pcrel8_imm_idx : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel8Idx">;
  let EncoderMethod = "encodeImm<MC6809::PCRel8, 3>";
  let PrintMethod = "printBranchOperand8";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<8>";
}

def pcrel16_imm_idx : Operand<i32> {
  let ParserMatchClass = PCRelativeOperand<"PCRel16">;
  let EncoderMethod = "encodeImm<MC6809::PCRel16, 3>";
  let PrintMethod = "printBranchOperand16";
  let OperandType = "OPERAND_PCREL";
  let DecoderMethod = "DecodeSImm<16>";
}

def offset5 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel5">;
  let EncoderMethod = "encodeImm<MC6809::Rel5, 1>";
  let DecoderMethod = "DecodeSImm<5>";
}
// Variant for ImmediateIndexedOffset5: 5-bit offset bit-packed into
// the postbyte at byte 2 (after opcode + immediate val).
def offset5_o2 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel5">;
  let EncoderMethod = "encodeImm<MC6809::Rel5, 2>";
  let DecoderMethod = "DecodeSImm<5>";
}

def offset8 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel8">;
  let EncoderMethod = "encodeImm<MC6809::Rel8, 1>";
  let DecoderMethod = "DecodeSImm<8>";
}
// Variant for IndexedOffset8 / IndexedOffset8Ind: 8-bit offset at
// byte 2 (after opcode + postbyte).
def offset8_o2 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel8">;
  let EncoderMethod = "encodeImm<MC6809::Rel8, 2>";
  let DecoderMethod = "DecodeSImm<8>";
}
// Variant for ImmediateIndexedOffset8 / ImmediateIndexedOffset8Ind:
// 8-bit offset at byte 3 (after opcode + val + postbyte).
def offset8_o3 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel8">;
  let EncoderMethod = "encodeImm<MC6809::Rel8, 3>";
  let DecoderMethod = "DecodeSImm<8>";
}

def offset16 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel16">;
  let EncoderMethod = "encodeImm<MC6809::Rel16, 1>";
  let DecoderMethod = "DecodeSImm<16>";
}
// Variant for IndexedOffset16 / IndexedOffset16Ind / IndexedOffset16W /
// IndexedOffset16WInd: 16-bit offset at byte 2 (after opcode +
// postbyte). Same bug class as the addr16_o2 fix for
// IndexedExtendedInd (bug #105).
def offset16_o2 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel16">;
  let EncoderMethod = "encodeImm<MC6809::Rel16, 2>";
  let DecoderMethod = "DecodeSImm<16>";
}
// Variant for ImmediateIndexedOffset16 family: 16-bit offset at byte
// 3 (after opcode + val + postbyte).
def offset16_o3 : Operand<i32> {
  let ParserMatchClass = RelativeOperand<"Rel16">;
  let EncoderMethod = "encodeImm<MC6809::Rel16, 3>";
  let DecoderMethod = "DecodeSImm<16>";
}

def addr8 : Operand<i32> {
  let ParserMatchClass = Addr8Operand<"Addr8">;
  let EncoderMethod = "encodeImm<MC6809::Addr8, 1>";
  let OperandType = "OPERAND_ADDR8";
  let OperandNamespace = "MC6809Op";
  let Type = i8;
}
// Variant for formats where the 8-bit DP address is at byte 2
// (e.g. BitDirect, ImmediateDirect: [opc][postbyte/val][addr]).
def addr8_o2 : Operand<i32> {
  let ParserMatchClass = Addr8Operand<"Addr8">;
  let EncoderMethod = "encodeImm<MC6809::Addr8, 2>";
  let OperandType = "OPERAND_ADDR8";
  let OperandNamespace = "MC6809Op";
  let Type = i8;
}

def addr16 : Operand<i32> {
  let ParserMatchClass = Addr16Operand<"Addr16">;
  let EncoderMethod = "encodeImm<MC6809::Addr16, 1>";
  let OperandType = "OPERAND_ADDR16";
  let OperandNamespace = "MC6809Op";
  let Type = i16;
}
// Variants for instruction formats where the 16-bit address is at a
// byte offset other than 1 (directly after the opcode). The encoder
// uses the offset to place the relocation fixup at the right byte;
// getting this wrong produces a silent miscompile where the linker
// writes the address over some other instruction field (e.g. a
// postbyte or a separate 8-bit immediate). Mirrors the pattern used
// by pcrel8/pcrel16 with their _1/_2/_3 variants.
def addr16_o2 : Operand<i32> {
  let ParserMatchClass = Addr16Operand<"Addr16">;
  let EncoderMethod = "encodeImm<MC6809::Addr16, 2>";
  let OperandType = "OPERAND_ADDR16";
  let OperandNamespace = "MC6809Op";
  let Type = i16;
}
def addr16_o3 : Operand<i32> {
  let ParserMatchClass = Addr16Operand<"Addr16">;
  let EncoderMethod = "encodeImm<MC6809::Addr16, 3>";
  let OperandType = "OPERAND_ADDR16";
  let OperandNamespace = "MC6809Op";
  let Type = i16;
}

def imm8to16 : Operand<i32> {
  let ParserMatchClass = ImmediateAsmOperand<"Imm8To16">;
  let EncoderMethod = "encodeImm<MC6809::Imm16, 1>";
}

def label : Operand<OtherVT>;

class RegAsmOperand<string type> : MC6809AsmOperand<"Register"> {
  let Name = "Reg" # type;
  let RenderMethod = "addReg" # type # "Operands";
  let DiagnosticType = "Invalid" # type # "Register";
}

def anyregister : Operand<i8> {
  let EncoderMethod = "encodeRegOpValue";
  let ParserMatchClass = RegAsmOperand<"Any">;
  let DecoderMethod = "DecodeRegOperand";
}

// BIT8 register operand for bit manipulation instructions (band, bor, etc.).
// Uses a custom encoder because the 2-bit encoding (0=CC, 1=A, 2=B) differs
// from the registers' HW encoding numbers.
def bit8register : Operand<i8> {
  let EncoderMethod = "encodeBIT8RegOpValue";
  let ParserMatchClass = RegAsmOperand<"Any">;
  let DecoderMethod = "DecodeBIT8RegisterClass";
}

// A list of registers separated by comma. Used by push/pull
def RegListAsmOperand : MC6809AsmOperand<"RegList"> {
  let ParserMethod = "parseRegList";
}
def reglist : Operand<i8> {
  let EncoderMethod = "encodeRegListOpValue";
  let ParserMatchClass = RegListAsmOperand;
  let PrintMethod = "printRegisterList";
  let DecoderMethod = "DecodeRegListOperand";
}

class CondCodeAsmOperand<string name> : MC6809AsmOperand<name> {
  let Name = name;
  let RenderMethod = "addCondCodeOperands";
  let DiagnosticType = "InvalidCondCode";
}

def condcode : Operand<i4> {
  let EncoderMethod = "encodeCondCodeOpValue";
  let ParserMatchClass = CondCodeAsmOperand<"CondCode">;
  let PrintMethod = "printCondCode";
  let DecoderMethod = "DecodeCondCodeOperand";
}

def CCode : Operand<OtherVT>;

/// All non-virtual MC6809 opcodes are 8 or 16 bits long.
class Opcode<bits<8> opcode = 0x00, int page = 0> {
  bits<8> Pre = !if(!eq(page, 2), 0x10, !if(!eq(page, 3), 0x11, 0x00));
  bits<8> Op = opcode;
  int Page = page;
  int OpcodeSize = !if(!eq(page, 1), 1, !if(!eq(page, 2), 2, !if(!eq(page, 3), 2, 0)));
  int PrefixOffset = !if(!eq(page, 1), 0, 8);
}
def DefaultOpcode : Opcode<0, 0>;

// Pointer register with signed immediate offset for use in instruction address
// modes for load/store instructions.
// index + offset [-32768, 32767].
def am_ls_indexed_imm_offset : ComplexPattern<iPTR, 2, "SelectLSIndexedImmOffset", []>;
def gi_am_ls_indexed_imm_offset : GIComplexOperandMatcher<s16, "selectLSIndexedImmOffset">, GIComplexPatternEquiv<am_ls_indexed_imm_offset>;
// Indirect-indexed: the address operand is itself a (OneUse) pointer loaded from
// [idx + offset]. Matches that inner load and yields its (idx, offset) so the
// consumer becomes a [n,r] indirect access (folding the pointer load away).
def am_ls_indexed_indirect : ComplexPattern<iPTR, 2, "SelectLSIndexedIndirect", []>;
def gi_am_ls_indexed_indirect : GIComplexOperandMatcher<s16, "selectLSIndexedIndirect">, GIComplexPatternEquiv<am_ls_indexed_indirect>;
// Register-offset (accumulator-offset) indexed: (G_PTR_ADD base, reg) -> ld/st
// d,x (or b,x). Yields (base, offset-reg) so a[i] selects the register-offset
// form directly pre-RA instead of LEAPtrAdd + zero-offset load + post-RA fold
// (and, unlike that load-only fold, it also covers stores). The offset reg is
// 16-bit (D/W) for a correct signed-or-unsigned index; an 8-bit (A/B) offset is
// only used when the index is a sign-extend (hardware sign-extends A/B).
def am_ls_indexed_reg_offset : ComplexPattern<iPTR, 2, "SelectLSIndexedRegOffset", []>;
def gi_am_ls_indexed_reg_offset : GIComplexOperandMatcher<s16, "selectLSIndexedRegOffset">, GIComplexPatternEquiv<am_ls_indexed_reg_offset>;
def am_ls_unmerge_indexed_imm_offset : ComplexPattern<iPTR, 2, "SelectLSUnmergeIndexedImmOffset", []>;
def gi_am_ls_unmerge_indexed_imm_offset : GIComplexOperandMatcher<s16, "selectAMUnmergeIndexedImmOffset">, GIComplexPatternEquiv<am_ls_unmerge_indexed_imm_offset>;

// Pointer register with signed immediate offset for use in instruction address
// modes for instructions other than load/store.
// index + offset [-32768, 32767].
def am_indexed_imm_offset : ComplexPattern<iPTR, 2, "SelectAMIndexedImmOffset", []>;
def gi_am_indexed_imm_offset : GIComplexOperandMatcher<s16, "selectAMIndexedImmOffset">, GIComplexPatternEquiv<am_indexed_imm_offset>;
// P3b: indirect-indexed consumer operand (`op [n,r]`), see selectAMIndexedIndirect.
def am_indexed_indirect : ComplexPattern<iPTR, 2, "SelectAMIndexedIndirect", []>;
def gi_am_indexed_indirect : GIComplexOperandMatcher<s16, "selectAMIndexedIndirect">, GIComplexPatternEquiv<am_indexed_indirect>;
def am_unmerge_indexed_imm_offset : ComplexPattern<iPTR, 2, "SelectAMUnmergeIndexedImmOffset", []>;
def gi_am_unmerge_indexed_imm_offset : GIComplexOperandMatcher<s16, "selectAMUnmergeIndexedImmOffset">, GIComplexPatternEquiv<am_unmerge_indexed_imm_offset>;

// Immediate constant
def am_immediate : ComplexPattern<iAny, 2, "SelectAMImmediate", []>;
def gi_am_immediate : GIComplexOperandMatcher<s16, "selectAMImmediate">, GIComplexPatternEquiv<am_immediate>;

// Frame Index
def am_ls_frame_index : ComplexPattern<i16, 1, "SelectAddrFI", [frameindex], []>;
def gi_am_ls_frame_index : GIComplexOperandMatcher<s32, "selectLSFrameIndex">, GIComplexPatternEquiv<am_ls_frame_index>;

/// Addressing modes
/// ----------------
/// Addressing modes on 6x09 do not map to bit fields, except that the
/// indexed mode post-bytes are regular.
///
/// We define the concepts of the addressing modes here, and define how
/// the operands should be parsed per addressing mode.
///
/// The operands are in the a i r y format because tablegen seems to
/// like to collapse multiple characters into one token if they are not
/// separated by spaces. We'll remove those spaces when we print out the
/// operands for any instruction. See also MC6809InstPrinter.cpp.

// What an instruction leaves in the condition codes, for one whose Z flag
// says whether a register is zero: the register it loads, stores, tests or
// computes into. A compare of that register with zero, straight after, tells
// the processor nothing it has not just been told, and whether the compare
// can go depends on the other flags:
//   - N: the register's sign bit, as the compare would make it. LEAX, LEAY
//     and MUL leave N alone.
//   - V: clear, as the compare would leave it. An addition sets V from the
//     operation and a right shift leaves it alone.
//   - C: as it was before the instruction, which is what a TST (though not a
//     CMP #0) leaves.
// The register is recorded by the multiclass or class that makes the
// instruction, never read off its operands: a 16-bit load lists both halves
// of D among its definitions, and a store indexed by an accumulator lists
// the offset beside the value, but the flags describe one register. MUL's Z
// is that of the whole of D. A compare or a BIT describes a difference or an
// intersection, not its register, and has no entry.
//
// Bits: {0} the instruction has such a register; {5-1} that register's
// hardware encoding; {6} N; {7} V clear; {8} C kept.
// MC6809InstrInfo::getValueFlags reads them.
class FlagValueOf<string mnem, Register reg> {
  defvar P2 = !substr(mnem, 0, 2);
  defvar P3 = !substr(mnem, 0, 3);
  // Loads, stores, logical operations and tests.
  defvar Moves = !or(!eq(P2, "ld"), !eq(P2, "st"), !eq(P2, "or"), !eq(P3, "and"), !eq(P3, "eor"), !eq(P3, "tst"));
  // COM sets C and CLR clears it.
  defvar Sets = !or(!eq(P3, "com"), !eq(P3, "clr"));
  defvar Steps = !or(!eq(P3, "inc"), !eq(P3, "dec"));
  defvar Computes = !or(!eq(P3, "add"), !eq(P3, "adc"), !eq(P3, "sub"), !eq(P3, "sbc"), !eq(P3, "neg"),
                        !eq(P3, "asl"), !eq(P3, "rol"), !eq(P3, "lsr"), !eq(P3, "ror"), !eq(P3, "asr"));
  defvar Lea = !or(!eq(mnem, "leax"), !eq(mnem, "leay"));
  defvar Has = !or(Moves, Sets, Steps, Computes, Lea, !eq(mnem, "mul"));
  bits<16> Enc = reg.HWEncoding;
  bits<9> Bits;
  let Bits{0} = Has;
  let Bits{5-1} = !if(Has, Enc{4-0}, 0);
  let Bits{6} = !or(Moves, Sets, Steps, Computes);
  let Bits{7} = !or(Moves, Sets);
  let Bits{8} = !or(Moves, Steps, Lea);
}

// The register an accumulator-mode instruction works on, which is the last
// letter of its mnemonic (`nega`, `comd`, `tstw`).
class AccumulatorOf<string mnem> {
  defvar L = !substr(mnem, !sub(!size(mnem), 1), 1);
  Register Reg = !cond(!eq(L, "a") : AA, !eq(L, "b") : AB, !eq(L, "d") : AD,
                       !eq(L, "e") : AE, !eq(L, "f") : AF, !eq(L, "w") : AW);
}

class MC6809Inst<string mnemonic, Opcode opcode> : Instruction {
  let Namespace = "MC6809";
  bits<64> SoftFail = 0;
  bits<64> Inst = 0;
  bits<8> Pre = opcode.Pre;
  bits<8> Opc = opcode.Op;
  int Size = ?;
  int Page = opcode.Page;
  int OpcodeSize = opcode.OpcodeSize;
  bits<64> P1Inst = 0;
  bits<64> P23Inst = 0;
  string Mode = ?;
  int OperandSize = ?;
  string OperandsStr = ?;
  dag InOperandList = ?;
  string Mnemonic;
  let Mnemonic = mnemonic;
  let AsmString = ?;
  let mayStore = 0;
  let mayLoad = 0;
  let hasSideEffects = true;
  // Set on formats whose memory operand is an 8-bit direct-page (page-0)
  // absolute address, so MCInstLower knows the symbol reference must be
  // truncated to its low byte. Address-computing / full-width forms (extended,
  // immediate, indexed, PC-relative LEA) leave this clear and keep a 16-bit
  // reference even when the symbol lives in a direct-page section.
  bit IsDirectPageAddr = 0;
  let TSFlags{0} = IsDirectPageAddr;
  // The number of bytes the indexed operand post-increments its index
  // register by (0 for every mode but `,r+` and `,r++`).
  bits<2> PostIncrementBytes = 0;
  let TSFlags{2-1} = PostIncrementBytes;
  // Likewise for the bytes it pre-decrements the index register by (`,-r`
  // and `,--r`).
  bits<2> PreDecrementBytes = 0;
  let TSFlags{4-3} = PreDecrementBytes;
  // For a plain load or store, set by the load and store multiclasses: the
  // hardware encoding of the register it loads or stores, and 1 for a load,
  // 2 for a store (0 for anything else). The IndexedForms table carries them.
  bits<16> IdxValueEnc = 0xFFFF;
  bits<2> IdxAccess = 0;
  // For an arithmetic, logical, compare, LEA or test instruction, set by its
  // multiclass: the operation (an ArithOp below). With IdxValueEnc, the
  // register it operates on, the IndexedForms table answers "the add to B
  // indexed by A" without a hand-written map.
  bits<4> ArithOp = 0;
  // What the instruction leaves in the flags, when they describe the value
  // of one register: the Bits of a FlagValueOf, set by the multiclass or
  // class of each such instruction and zero for every other.
  bits<9> FlagValue = 0;
  let TSFlags{13-5} = FlagValue;
}

class Accumulator<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{7-0} = Opc;
  let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "a";
  let FlagValue = FlagValueOf<mnemonic, AccumulatorOf<mnemonic>.Reg>.Bits;
  let OperandSize = 0;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, "");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class BitDirect<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  bits<2> reg;
  bits<3> srcbit;
  bits<3> dstbit;
  let P1Inst{23-16} = addr{7-0}; let P1Inst{15-14} = reg{1-0}; let P1Inst{13-11} = srcbit; let P1Inst{10-8} = dstbit; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = addr{7-0}; let P23Inst{23-22} = reg{1-0}; let P23Inst{21-19} = srcbit; let P23Inst{18-16} = dstbit; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "bd";
  let IsDirectPageAddr = 1;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][reg/bits postbyte][addr] — address at offset 2.
  let InOperandList = (ins bit8register:$reg, imm3:$dstbit, imm3:$srcbit, addr8_o2:$addr);
  let AsmString = !strconcat(mnemonic, " $dst , $srcbit , $dstbit , < $addr");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class BlockRegisterPair0<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "pp";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 + , $reg2 +");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class BlockRegisterPair1<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "pp";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 - , $reg2 -");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class BlockRegisterPair2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "pp";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 + , $reg2");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class BlockRegisterPair3<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "pp";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 , $reg2 +");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Direct<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  let P1Inst{15-8} = addr{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = addr{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "d";
  let IsDirectPageAddr = 1;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins addr8:$addr);
  let AsmString = !strconcat(mnemonic, " < $addr");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Extended<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  let P1Inst{23-16} = addr{7-0}; let P1Inst{15-8} = addr{15-8}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = addr{7-0}; let P23Inst{23-16} = addr{15-8}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "e";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins addr16:$addr);
  let AsmString = !strconcat(mnemonic, " $addr");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Immediate16Bit<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> val;
  let P1Inst{23-16} = val{7-0}; let P1Inst{15-8} = val{15-8}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = val{7-0}; let P23Inst{23-16} = val{15-8}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i16";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins imm16:$val);
  let AsmString = !strconcat(mnemonic, " # $val");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Immediate32Bit<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<32> val;
  let P1Inst{39-32} = val{7-0}; let P1Inst{31-24} = val{15-8}; let P1Inst{23-16} = val{23-16}; let P1Inst{15-8} = val{31-24}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = val{7-0}; let P23Inst{39-32} = val{15-8}; let P23Inst{31-24} = val{23-16}; let P23Inst{23-16} = val{31-24}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i32";
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i32imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Immediate8Bit<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i8";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins imm8:$val);
  let AsmString = !strconcat(mnemonic, " # $val");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

// OS-9 system call: SWI2 followed by the in-line function-code byte, which the
// kernel reads past the SWI2's return address and skips over. One assembler
// construct, as in lwasm and the Microware assembler, so a syscall is written
// `os9 F$Exit` instead of a `swi2` / `.byte` pair that is easy to desynchronise.
class OS9SystemCall<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> fcode;
  let P23Inst{23-16} = fcode{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "os9";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins os9code:$fcode);
  let AsmString = !strconcat(mnemonic, " $fcode");
  let Inst = P23Inst;
}

class ImmediateDirect<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  bits<8> val;
  let P1Inst{23-16} = addr{7-0}; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = addr{7-0}; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "id";
  let IsDirectPageAddr = 1;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][val][addr] — address at offset 2.
  let InOperandList = (ins addr8_o2:$addr, i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,< $addr");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateExtended<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  bits<8> val;
  let P1Inst{31-24} = addr{7-0}; let P1Inst{23-16} = addr{15-8}; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = addr{7-0}; let P23Inst{31-24} = addr{15-8}; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ie";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][val][addr_hi][addr_lo] — address at offset 2.
  let InOperandList = (ins addr16_o2:$addr, i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,$addr");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedDec1<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00010; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00010; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Dec1";
  let PreDecrementBytes = 1;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,, - $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedDec2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00011; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00011; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Dec2";
  let PreDecrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,, -- $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedDec2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10011; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10011; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Dec2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PreDecrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , -- $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedDecW2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b11101111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b11101111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_DecW2";
  let PreDecrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,, -- w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedDecW2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b11110000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b11110000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_DecW2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PreDecrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , -- w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedExtendedInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  bits<8> val;
  let P1Inst{39-32} = addr{7-0}; let P1Inst{31-24} = addr{15-8}; let P1Inst{23} = 0b1; let P1Inst{22-21} = 0b00; let P1Inst{20-16} = 0b11111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = addr{7-0}; let P23Inst{39-32} = addr{15-8}; let P23Inst{31} = 0b1; let P23Inst{30-29} = 0b00; let P23Inst{28-24} = 0b11111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_eI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][val][postbyte=9f][addr_hi][addr_lo] — address at offset 3.
  let InOperandList = (ins i8imm:$val, addr16_o3:$addr);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $addr ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedInc1<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Inc1";
  let PostIncrementBytes = 1;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,, $ireg +");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedInc2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00001; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00001; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Inc2";
  let PostIncrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,, $ireg ++");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedInc2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10001; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10001; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_Inc2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PostIncrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , $ireg ++ ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedIncW2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b11001111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b11001111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_IncW2";
  let PostIncrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,, w ++");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedIncW2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b11010000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b11010000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_IncW2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PostIncrementBytes = 2;
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , w ++ ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedNoOffsetWInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b10010000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b10010000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_0oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset0<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00100; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00100; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o0";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,, $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset0Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10100; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10100; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o0I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset0W<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> val;
  let P1Inst{23-16} = 0b10001111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = 0b10001111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o0W";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val);
  let AsmString = !strconcat(mnemonic, " # $val ,, w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b01001; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b01001; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o16";
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset16_o3:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b11001; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b11001; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o16I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset16_o3:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $offset , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16PC<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23} = 0b1; let P1Inst{22-21} = 0b00; let P1Inst{20-16} = 0b01101; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31} = 0b1; let P23Inst{30-29} = 0b00; let P23Inst{28-24} = 0b01101; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o16PC";
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, pcrel16_imm_idx:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , pc");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16PCInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23} = 0b1; let P1Inst{22-21} = 0b00; let P1Inst{20-16} = 0b11101; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31} = 0b1; let P23Inst{30-29} = 0b00; let P23Inst{28-24} = 0b11101; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o16PCI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, pcrel16_imm_idx:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $offset , pc ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16W<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23-16} = 0b10101111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31-24} = 0b10101111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o16W";
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset16_o3:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset16WInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{39-32} = offset{7-0}; let P1Inst{31-24} = offset{15-8}; let P1Inst{23-16} = 0b10110000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{47-40} = offset{7-0}; let P23Inst{39-32} = offset{15-8}; let P23Inst{31-24} = 0b10110000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_16oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 4;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset16_o3:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $offset , w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset5<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  bits<8> val;
  let P1Inst{23} = 0b0; let P1Inst{22-21} = ireg; let P1Inst{20-16} = offset{4-0}; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b0; let P23Inst{30-29} = ireg; let P23Inst{28-24} = offset{4-0}; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o5";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset5_o2:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset8<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  bits<8> val;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b01000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b01000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o8";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset8_o3:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset8Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  bits<8> val;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b11000; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b11000; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o8I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, offset8_o3:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $offset , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset8PC<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23} = 0b1; let P1Inst{22-21} = 0b00; let P1Inst{20-16} = 0b01100; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31} = 0b1; let P23Inst{30-29} = 0b00; let P23Inst{28-24} = 0b01100; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o8PC";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, pcrel8_imm_idx:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,$offset , pc");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffset8PCInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  bits<8> val;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23} = 0b1; let P1Inst{22-21} = 0b00; let P1Inst{20-16} = 0b11100; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31} = 0b1; let P23Inst{30-29} = 0b00; let P23Inst{28-24} = 0b11100; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_o8PCI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, pcrel8_imm_idx:$offset);
  let AsmString = !strconcat(mnemonic, " # $val ,[ $offset , pc ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetA<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00110; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00110; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oA";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,a , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetAInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10110; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10110; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oAI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ a , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetB<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00101; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00101; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oB";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,b , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetBInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10101; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10101; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oBI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ b , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetD<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b01011; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b01011; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oD";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,d , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetDInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b11011; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b11011; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oDI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ d , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetE<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b00111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b00111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oE";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,e , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetEInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b10111; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b10111; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oEI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ e , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetF<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b01010; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b01010; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oF";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,f , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetFInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b11010; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b11010; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oFI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ f , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetW<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b01110; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b01110; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oW";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,w , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ImmediateIndexedOffsetWInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<8> val;
  let P1Inst{23} = 0b1; let P1Inst{22-21} = ireg; let P1Inst{20-16} = 0b11110; let P1Inst{15-8} = val{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{31} = 0b1; let P23Inst{30-29} = ireg; let P23Inst{28-24} = 0b11110; let P23Inst{23-16} = val{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "ii_oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins i8imm:$val, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " # $val ,[ w , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedDec1<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00010; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00010; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Dec1";
  let PreDecrementBytes = 1;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " , - $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedDec2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00011; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00011; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Dec2";
  let PreDecrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " , -- $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedDec2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10011; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10011; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Dec2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PreDecrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ , -- $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedDecW2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b11101111; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b11101111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_DecW2";
  let PreDecrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " , -- w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedDecW2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b11110000; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b11110000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_DecW2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PreDecrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " [ , -- w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedExtendedInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> addr;
  let P1Inst{31-24} = addr{7-0}; let P1Inst{23-16} = addr{15-8}; let P1Inst{15} = 0b1; let P1Inst{14-13} = 0b00; let P1Inst{12-8} = 0b11111; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = addr{7-0}; let P23Inst{31-24} = addr{15-8}; let P23Inst{23} = 0b1; let P23Inst{22-21} = 0b00; let P23Inst{20-16} = 0b11111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_eI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][postbyte=9f][addr_hi][addr_lo] — address at offset 2.
  let InOperandList = (ins addr16_o2:$addr);
  let AsmString = !strconcat(mnemonic, " [ $addr ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedInc1<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00000; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Inc1";
  let PostIncrementBytes = 1;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " , $ireg +");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedInc2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00001; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00001; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Inc2";
  let PostIncrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " , $ireg ++");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedInc2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10001; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10001; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_Inc2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PostIncrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ , $ireg ++ ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedIncW2<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b11001111; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b11001111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_IncW2";
  let PostIncrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " , w ++");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedIncW2Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b11010000; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b11010000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_IncW2I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let PostIncrementBytes = 2;
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " [ , w ++ ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedNoOffsetWInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b10010000; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b10010000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_0oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " [ , w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset0<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00100; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00100; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o0";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset0Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10100; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10100; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o0I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset0W<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{15-8} = 0b10001111; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = 0b10001111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o0W";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, " , w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b01001; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b01001; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o16";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][postbyte][offset_hi][offset_lo] — offset at byte 2.
  let InOperandList = (ins offset16_o2:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " $offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b11001; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b11001; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o16I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  // Byte layout (page 1): [opc][postbyte][offset_hi][offset_lo] — offset at byte 2.
  let InOperandList = (ins offset16_o2:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ $offset , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16PC<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15} = 0b1; let P1Inst{14-13} = 0b00; let P1Inst{12-8} = 0b01101; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23} = 0b1; let P23Inst{22-21} = 0b00; let P23Inst{20-16} = 0b01101; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o16PC";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel16_idx:$offset);
  let AsmString = !strconcat(mnemonic, " $offset , pc");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16PCInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15} = 0b1; let P1Inst{14-13} = 0b00; let P1Inst{12-8} = 0b11101; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23} = 0b1; let P23Inst{22-21} = 0b00; let P23Inst{20-16} = 0b11101; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o16PCI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel16_idx:$offset);
  let AsmString = !strconcat(mnemonic, " [ $offset , pc ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16W<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15-8} = 0b10101111; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23-16} = 0b10101111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o16W";
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins offset16_o2:$offset);
  let AsmString = !strconcat(mnemonic, " $offset , w");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset16WInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{31-24} = offset{7-0}; let P1Inst{23-16} = offset{15-8}; let P1Inst{15-8} = 0b10110000; let P1Inst{7-0} = Opc;
  let P23Inst{39-32} = offset{7-0}; let P23Inst{31-24} = offset{15-8}; let P23Inst{23-16} = 0b10110000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_16oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 3;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins offset16_o2:$offset);
  let AsmString = !strconcat(mnemonic, " [ $offset , w ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset5<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  let P1Inst{15} = 0b0; let P1Inst{14-13} = ireg; let P1Inst{12-8} = offset{4-0}; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b0; let P23Inst{22-21} = ireg; let P23Inst{20-16} = offset{4-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o5";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins offset5:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " $offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset8<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  let P1Inst{23-16} = offset{7-0}; let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b01000; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = offset{7-0}; let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b01000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o8";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins offset8_o2:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " $offset , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset8Ind<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  bits<16> offset;
  let P1Inst{23-16} = offset{7-0}; let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b11000; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = offset{7-0}; let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b11000; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o8I";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins offset8_o2:$offset, INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ $offset , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset8PC<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{23-16} = offset{7-0}; let P1Inst{15} = 0b1; let P1Inst{14-13} = 0b00; let P1Inst{12-8} = 0b01100; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = offset{7-0}; let P23Inst{23} = 0b1; let P23Inst{22-21} = 0b00; let P23Inst{20-16} = 0b01100; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o8PC";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel8_idx:$offset);
  let AsmString = !strconcat(mnemonic, " $offset , pc");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffset8PCInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> offset;
  let P1Inst{23-16} = offset{7-0}; let P1Inst{15} = 0b1; let P1Inst{14-13} = 0b00; let P1Inst{12-8} = 0b11100; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = offset{7-0}; let P23Inst{23} = 0b1; let P23Inst{22-21} = 0b00; let P23Inst{20-16} = 0b11100; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_o8PCI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel8_idx:$offset);
  let AsmString = !strconcat(mnemonic, " [ $offset , pc ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetA<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00110; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00110; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oA";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " a , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetAInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10110; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10110; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oAI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ a , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetB<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00101; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00101; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oB";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " b , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetBInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10101; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10101; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oBI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ b , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetD<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b01011; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b01011; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oD";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " d , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetDInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b11011; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b11011; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oDI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ d , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetE<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b00111; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b00111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oE";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " e , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetEInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b10111; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b10111; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oEI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ e , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetF<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b01010; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b01010; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oF";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " f , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetFInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b11010; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b11010; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oFI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ f , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetW<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b01110; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b01110; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oW";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " w , $ireg");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class IndexedOffsetWInd<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<2> ireg;
  let P1Inst{15} = 0b1; let P1Inst{14-13} = ireg; let P1Inst{12-8} = 0b11110; let P1Inst{7-0} = Opc;
  let P23Inst{23} = 0b1; let P23Inst{22-21} = ireg; let P23Inst{20-16} = 0b11110; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "i_oWI";
  let mayLoad = 1; // the address is read from memory, whatever is then done at it
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins INDEX16:$ireg);
  let AsmString = !strconcat(mnemonic, " [ w , $ireg ]");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Inherent<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{7-0} = Opc;
  let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "x";
  let OperandSize = 0;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, "");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class LongBranch<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> tgt;
  let P1Inst{23-16} = tgt{7-0}; let P1Inst{15-8} = tgt{15-8}; let P1Inst{7-0} = Opc;
  let P23Inst{31-24} = tgt{7-0}; let P23Inst{23-16} = tgt{15-8}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "lb";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel16:$tgt);
  let AsmString = !strconcat(mnemonic, " $tgt");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class LongConditionalBranch<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> tgt;
  bits<4> cond;
  let P1Inst{23-16} = tgt{7-0}; let P1Inst{15-8} = tgt{15-8}; let P1Inst{7-4} = Opc{3-0}; let P1Inst{3-0} = cond;
  let P23Inst{31-24} = tgt{7-0}; let P23Inst{23-16} = tgt{15-8}; let P23Inst{15-12} = Opc{3-0}; let P23Inst{11-8} = cond; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "lbc";
  let OperandSize = 2;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins condcode:$cond, pcrel16:$tgt);
  let AsmString = !strconcat(mnemonic, " $tgt");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class RegisterPairArithmetic<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "p";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 , $reg2");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class RegisterPairCompare<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "p";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 , $reg2");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class RegisterPairCopy<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "p";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1);
  let AsmString = !strconcat(mnemonic, " $reg1 , $reg2");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class RegisterPairSwap<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<4> reg1;
  bits<4> reg2;
  let P1Inst{15-12} = reg1; let P1Inst{11-8} = reg2; let P1Inst{7-0} = Opc;
  let P23Inst{23-20} = reg1; let P23Inst{19-16} = reg2; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "p";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins anyregister:$reg1, anyregister:$reg2);
  let AsmString = !strconcat(mnemonic, " $reg1 , $reg2");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Return<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  let P1Inst{7-0} = Opc;
  let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "r";
  let OperandSize = 0;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins);
  let AsmString = !strconcat(mnemonic, "");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ShortBranch<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> tgt;
  let P1Inst{15-8} = tgt{7-0}; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = tgt{7-0}; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "b";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins pcrel8:$tgt);
  let AsmString = !strconcat(mnemonic, " $tgt");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class ShortConditionalBranch<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<16> tgt;
  bits<4> cond;
  let P1Inst{15-8} = tgt{7-0}; let P1Inst{7-4} = Opc{3-0}; let P1Inst{3-0} = cond;
  let P23Inst{23-16} = tgt{7-0}; let P23Inst{15-12} = Opc{3-0}; let P23Inst{11-8} = cond; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "bc";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins condcode:$cond, pcrel8:$tgt);
  let AsmString = !strconcat(mnemonic, " $tgt");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class Stack<string mnemonic, Opcode opcode> : MC6809Inst<mnemonic, opcode> {
  bits<8> regs;
  let P1Inst{15-8} = regs; let P1Inst{7-0} = Opc;
  let P23Inst{23-16} = regs; let P23Inst{15-8} = Opc; let P23Inst{7-0} = Pre{7-0};
  let DecoderNamespace = "_Page_" # Page # "_Size_";
  let Mode = "s";
  let OperandSize = 1;
  let Size = !add(OperandSize, OpcodeSize);
  let InOperandList = (ins reglist:$regs, variable_ops);
  let AsmString = !strconcat(mnemonic, " $regs");
  let Inst = !if(!eq(Page, 1), P1Inst, P23Inst);
}

class MC6809Accumulator_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Accumulator<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Accumulator_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Accumulator<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Accumulator_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Accumulator<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809BitDirect_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : BitDirect<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809BlockRegisterPair0_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : BlockRegisterPair0<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809BlockRegisterPair1_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : BlockRegisterPair1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809BlockRegisterPair2_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : BlockRegisterPair2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809BlockRegisterPair3_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : BlockRegisterPair3<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Direct_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Direct<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Direct_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Direct<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Direct_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Direct<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Extended_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Extended<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Extended_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Extended<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Extended_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Extended<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate16Bit_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate16Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate16Bit_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate16Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate16Bit_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate16Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate32Bit_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate32Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate8Bit_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate8Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Immediate8Bit_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Immediate8Bit<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateDirect_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateDirect<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateExtended_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateExtended<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedDec1_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedDec1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedDec2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedDec2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedDec2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedDec2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedDecW2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedDecW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedDecW2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedDecW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedExtendedInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedExtendedInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedInc1_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedInc1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedInc2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedInc2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedInc2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedInc2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedIncW2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedIncW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedIncW2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedIncW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedNoOffsetWInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedNoOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset0Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset0Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset0W_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset0W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset0_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset0<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16PCInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16PC_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16WInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16WInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16W_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset16_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset16<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset5_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset5<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset8Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset8Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset8PCInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset8PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset8PC_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset8PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffset8_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffset8<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetAInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetAInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetA_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetA<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetBInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetBInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetB_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetB<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetDInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetDInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetD_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetD<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetEInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetEInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetE_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetE<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetFInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetFInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetF_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetF<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetWInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ImmediateIndexedOffsetW_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ImmediateIndexedOffsetW<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec1_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec1_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec1_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDec2_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDec2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedDecW2_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedDecW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedExtendedInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedExtendedInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedExtendedInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedExtendedInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedExtendedInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedExtendedInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc1_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc1_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc1_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc1<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedInc2_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedInc2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedIncW2_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedIncW2<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedNoOffsetWInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedNoOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedNoOffsetWInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedNoOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedNoOffsetWInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedNoOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0W_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0W_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0W_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset0_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset0<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PCInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PCInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PCInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PC_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PC_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16PC_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16WInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16WInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16WInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16WInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16WInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16WInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16W_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16W_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16W_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16W<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset16_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset16<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset5_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset5<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset5_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset5<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset5_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset5<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8Ind_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8Ind_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8Ind_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8Ind<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PCInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PCInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PCInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PCInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PC_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PC_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8PC_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8PC<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffset8_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffset8<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetAInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetAInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetAInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetAInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetAInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetAInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetA_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetA<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetA_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetA<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetA_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetA<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetBInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetBInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetBInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetBInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetBInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetBInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetB_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetB<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetB_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetB<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetB_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetB<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetDInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetDInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetDInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetDInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetDInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetDInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetD_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetD<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetD_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetD<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetD_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetD<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetEInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetEInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetEInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetEInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetEInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetEInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetE_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetE<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetE_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetE<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetE_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetE<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetFInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetFInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetFInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetFInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetFInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetFInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetF_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetF<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetF_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetF<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetF_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetF<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetWInd_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetWInd_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetWInd_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetWInd<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetW_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetW<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetW_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetW<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809IndexedOffsetW_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : IndexedOffsetW<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Inherent_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Inherent<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Inherent_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Inherent<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Inherent_P3<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Inherent<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809LongBranch_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : LongBranch<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809LongBranch_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : LongBranch<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809LongConditionalBranch_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : LongConditionalBranch<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809RegisterPairArithmetic_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : RegisterPairArithmetic<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809RegisterPairCompare_P2<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : RegisterPairCompare<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809RegisterPairCopy_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : RegisterPairCopy<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809RegisterPairSwap_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : RegisterPairSwap<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Return_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Return<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ShortBranch_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ShortBranch<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809ShortConditionalBranch_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : ShortConditionalBranch<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

class MC6809Stack_P1<dag outs, string mnemonic, Opcode opc, list<Register> defs, list<Register> uses>
  : Stack<mnemonic, opc> {
    let Defs = defs;
    let Uses = uses;
    let OutOperandList = outs;
}

// One row of the IndexedForms table (MC6809InstrInfoTables.td): a
// constant-offset indexed instruction, the family it belongs to (the defm
// name of its indexed multiclass, e.g. "LDDi") and its offset form. The
// indexed multiclasses emit one for each of their constant-offset forms, so
// "the 8-bit-offset sibling of LDDi_o16" is a table lookup, not a hand table.
// A pseudo whose memory operand is a frame slot (Access "Mem") and its
// static-stack sibling (Access "Sym"), which names a symbol in the static
// frame instead. eliminateFrameIndex rewrites a "Mem" form whose slot moved to
// the static frame into its "Sym" form (MC6809InstrInfo::getStaticSymOpcode,
// generated from these fields), so a "Mem" form without a "Sym" sibling keeps
// its slot on the dynamic frame. Both carry the same Family.
class StaticStackForm<string family, string access> {
  string StaticFamily = family;
  string StaticAccess = access;
}

// A stack-slot load or store and the twin of it that the register allocator
// inserts, which defines no flags (MC6809Load's _MemKeepCC).
class KeepCCForm<string family, string keeps> {
  string KeepCCFamily = family;
  string KeepsCC = keeps;
}

class IndexedFormInfo<Instruction inst, string family, bits<4> form> {
  Instruction Inst = inst;
  string Family = family;
  bits<4> Form = form; // MC6809::IdxForm: 0 o0, 1 o5, 2 o8, 3 o16, 4 o0I, 5 o8I, 6 o16I,
                       // 7 the family's direct-page form; then the forms only
                       // the operation lookups use: 8-13 indexed by A, B, D,
                       // E, F, W; 14 immediate; 15 inherent
  // Set, like the instruction's own, by the `let` of a load or store
  // multiclass around the indexed multiclass that makes this row.
  bits<16> IdxValueEnc = 0xFFFF;
  bits<2> IdxAccess = 0;
  bits<4> ArithOp = 0;
  bits<9> FlagValue = ?;
  // Unused here: they absorb the `let ... in { defm ... }` that wrap the
  // indexed multiclasses, which apply to every record a multiclass makes.
  bit mayLoad = ?;
  bit mayStore = ?;
  bit isCompare = ?;
  bit isAdd = ?;
  bit isBranch = ?;
  bit isBarrier = ?;
  bit isTerminator = ?;
  bit isCall = ?;
  bit hasSideEffects = ?;
  bit isAsCheapAsAMove = ?;
  list<Predicate> Predicates = [];
}

// The operation an arithmetic, logical, compare, LEA or test instruction
// performs (ArithOp, above): MC6809::ArithOp in MC6809InstrInfo.cpp.
defvar ArithOpAdd       = 1;
defvar ArithOpAddCarry  = 2;
defvar ArithOpSub       = 3;
defvar ArithOpSubBorrow = 4;
defvar ArithOpCompare   = 5;
defvar ArithOpAnd       = 6;
defvar ArithOpOr        = 7;
defvar ArithOpEor       = 8;
defvar ArithOpLea       = 9;
defvar ArithOpTest      = 10;

// An ALU family's operation, from its mnemonic (`adda`, `sbcd`, `orb`, ...).
// BIT tests rather than computes, and has no entry.
class ArithOpOf<string mnem> {
  defvar P3 = !substr(mnem, 0, 3);
  int Op = !cond(!eq(P3, "add") : ArithOpAdd,
                 !eq(P3, "adc") : ArithOpAddCarry,
                 !eq(P3, "sub") : ArithOpSub,
                 !eq(P3, "sbc") : ArithOpSubBorrow,
                 !eq(P3, "cmp") : ArithOpCompare,
                 !eq(P3, "and") : ArithOpAnd,
                 !eq(P3, "eor") : ArithOpEor,
                 !eq(!substr(mnem, 0, 2), "or") : ArithOpOr,
                 true : 0);
}
