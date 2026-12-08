//===-- MC6809InstrGISel.td - MC6809 Generic Instructions --*- tablegen -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// MC6809 Generic Instruction Definitions.
//
// These generic instructions capture aspects of the abstract semantics of 6502
// instructions. Often, an existing generic opcode contains more functionality
// than any one 6502 instruction can actually perform. In such cases, the
// legalizer lowers these constructs into a combination of other generic opcodes
// and the target-specific ones here.
//
// Note that a 6502 instruction may map to some combination of generic opcodes;
// that's fine. The problem occurs whenever a generic instruction would map to a
// large sequence of 6502 instructions. Handling those cases in the instruction
// selector, can't take advantage of the superior optimization opportunities
// afforded by the legalizer, GlobalISel CSE, and post-legalizer combiner
// passes.
//
//===----------------------------------------------------------------------===//

class MC6809GenericInstruction : GenericInstruction {
  let Namespace = "MC6809";
  let hasSideEffects = false;
}

// Shift an 8-bit value left one bit, placing $carry_in in the LSB and placing
// the previous MSB bit into $carry_out. This "even" version can be chained to
// perform multi-byte shifts.
def G_SHLE : MC6809GenericInstruction {
  let OutOperandList = (outs type0:$dst, type1:$carry_out);
  let InOperandList = (ins type0:$src, type1:$carry_in);
}

// Logically shift an 8-bit value right one bit, placing $carry_in in the MSB
// and placing the previous LSB bit into $carry_out. This "even" version can be
// chained to perform multi-byte shifts.
def G_LSHRE : MC6809GenericInstruction {
  let OutOperandList = (outs type0:$dst, type1:$carry_out);
  let InOperandList = (ins type0:$src, type1:$carry_in);
}

// Multiply two values, giving a result twice the size of the original values,
// Thus becoming the same as combined G_MUL and G_[SU]MULH
def G_EXPAND_MUL : MC6809GenericInstruction {
  let OutOperandList = (outs type0:$dst);
  let InOperandList = (ins type1:$src1, type1:$src2);
}

// The 6309's DIVQ by a constant: the 32-bit dividend $hi:$lo divided by
// $divisor, a constant, giving the 16-bit quotient and remainder.
def G_DIVQ_IMM : MC6809GenericInstruction {
  let OutOperandList = (outs type0:$quot, type0:$rem);
  let InOperandList = (ins type0:$hi, type0:$lo, type0:$divisor);
}

// The same with the 16-bit dividend $lo sign extended to 32 bits. The high
// half is not an operand: it is made from the low half where that lies, in
// W, by SEXW, and is never a value of its own.
def G_SDIVQ_IMM : MC6809GenericInstruction {
  let OutOperandList = (outs type0:$quot, type0:$rem);
  let InOperandList = (ins type0:$lo, type0:$divisor);
}
