//===-- MC6809InstrFamilies.td - Instruction Family Groupings --*- tablegen -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// Groups pseudo-instructions, concrete instructions, and patterns for each
// instruction family together for maintainability. Pseudo-instructions are
// register-agnostic (used by GlobalISel), concrete instructions are
// register-specific (used by assembler/disassembler), and patterns connect
// LLVM IR operations to pseudo-instructions.
//
//===----------------------------------------------------------------------===//

//===----------------------------------------------------------------------===//
// Load Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809LoadBase<RegisterClass dst, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V];
  let mayLoad = true;
  dag OutOperandList = (outs dst:$dst);
  dag InOperandList = operand;
}

multiclass MC6809Load<RegisterClass dst, ValueType vtype> {
  // A constant reads no memory, and the register allocator may load it
  // again where it is needed rather than spill and reload it. Its N/Z/V defs
  // are real (LD #n sets them), so what MC6809InstrInfo::reMaterialize puts
  // in while registers are being allocated is _ImmKeepCC.
  let isAsCheapAsAMove = true, isMoveImm = true, isReMaterializable = true,
      mayLoad = false in {
    def _Imm : MC6809LoadBase<dst, (ins !cast<Operand>(vtype#"imm"):$imm)>, KeepCCForm<NAME#"_Imm", "no">;
    // The same load where the flags must survive it: defines no flags.
    // MC6809SpillFlags makes it _Imm again wherever nothing after it tests a
    // flag that LD sets; what is left expands to `pshs cc ; ld #n ; puls cc`.
    let Defs = []<Register> in
    def _ImmKeepCC : MC6809LoadBase<dst, (ins !cast<Operand>(vtype#"imm"):$imm)>, KeepCCForm<NAME#"_Imm", "yes">;
  }
  let mayLoad = true in {
    // canFoldAsLoad: lets the inline spiller fold this load into a consumer
    // via foldMemoryOperandImpl's LoadMI overload instead of rematerializing
    // it into a register — the escape needed when the consumer already holds
    // one value of a single-register class (the AQ-only i32 pool) and the
    // rematerialized clone would be a second, unspillable one.
    let canFoldAsLoad = 1 in
    def _Mem : MC6809LoadBase<dst, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">, KeepCCForm<NAME#"_Mem", "no">;
    // Indirect-indexed load: dst = *(*(idx + offset)). The pointer itself lives
    // in memory at [idx+offset]; the 6809 indexed-indirect mode reads it and
    // derefs in one instruction, so the explicit pointer load AND the index
    // register it would occupy both disappear. Selected by the am_ls_indexed_
    // indirect pattern (a OneUse pointer-load folded into its deref); expanded
    // post-PEI to the concrete [n,r] indirect opcode (same operands as _Mem,
    // just the indirect postbyte). Two memory reads, so mayLoad only.
    def _MemIndirect : MC6809LoadBase<dst, (ins INDEX16:$idx, unknown:$offset)>;
    // load of a global's address with the register choice deferred to
    // regalloc (dst is the class vreg). The post-RA expander (expandLoadSym)
    // picks the concrete reg-specific opcode and the addressing mode — direct
    // page / extended / PC-relative — from the global and the relocation model.
    def _Sym : MC6809LoadBase<dst, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">, KeepCCForm<NAME#"_Sym", "no">;
    // A reload: the load from a stack slot that the register allocator puts
    // in. It may go anywhere, between a compare and the branch on it too,
    // and the allocator takes no account of what an instruction of its own
    // clobbers, so this defines no flags. Once the registers are assigned,
    // MC6809SpillFlags makes it the _Mem form wherever nothing after it tests
    // the flags that LD sets; what is left expands to `pshs cc ; ld ; puls
    // cc`. _SymKeepCC is what the frame-index elimination makes of it in a
    // function whose spill slots are static.
    let Defs = []<Register> in {
      let canFoldAsLoad = 1 in
      def _MemKeepCC : MC6809LoadBase<dst, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME#"_KeepCC", "Mem">, KeepCCForm<NAME#"_Mem", "yes">;
      def _SymKeepCC : MC6809LoadBase<dst, (ins unknown:$sym)>, StaticStackForm<NAME#"_KeepCC", "Sym">, KeepCCForm<NAME#"_Sym", "yes">;
    }
  }
}

defm Load_i8 : MC6809Load<ACC8, i8>;
defm Load_i16 : MC6809Load<ACC16, i16>;
defm Load_iPtr : MC6809Load<INDEX16, i16>;
let Predicates = [IsHD6309] in {
  // Bug #208 round 4: dst constrained to AQc. Historically this kept it
  // off the (now retired) SPILL_Q escape registers; today ACC32 and AQc
  // are both just {AQ}, and the constraint documents the LDQ clobber of
  // all AQ sub-regs (AA/AB/AE/AF/AD/AW).
  // Bug #210 round 5 (2026-05-04): kept AQc despite hash.c starvation
  // pressure — the libcall-based G_AND/G_OR/G_XOR i32 (in
  // legalizeBitwise → __andsi3 / __orsi3 / __xorsi3) eliminates the
  // in-line UNMERGE/MERGE artifacts that previously starved
  // __call_hash. The AQc constraint stays load-bearing for
  // strtol/snprintf/asctime correctness (bug #208).
  //
  // Bug #299 (2026-05-15): split _Imm and _Mem variants because
  // they have different sub-reg clobber footprints.
  //
  // Bug #308 (2026-05-19): the original Bug #221 two-LDD-via-$ad
  // expansion in expandLoadIdx was replaced with LDQ-via-$aq
  // bracketed by `emitAQPreservedOverHardStackScratch`.  The new
  // expansion preserves the full AQ family at runtime, so
  // cross-load AD-vregs survive correctly.  Therefore the pseudo's
  // old `Defs = [NZ, V, AD]` is now actively harmful: it tells
  // regalloc that AD is clobbered, which the dead-marking
  // heuristic then turns into a zero-width interval that fails
  // the verifier (Bug #308 manifest in `__split_page`, `wcrtomb`,
  // `ffsll`, `flsl`, `flsll`).  Drop AD from Defs.
  //
  // For the AQ-dst case: regalloc still
  // gets AD-aliasing eviction protection via the explicit AQc dst
  // operand (AD is a sub-reg of AQ).  After expandLoadIdx
  // converts to the concrete LDQi_oN, that instruction's own
  // Defs=[AA,AB,AD,AE,AF,AW,AQ] cover the full clobber for
  // post-RA passes.
  // Not rematerialised, unlike the narrower constants: its only register is
  // Q, and a second copy of a constant there competes with whatever else
  // needs Q at that point -- strtoll ran out of registers. A spilled 32-bit
  // constant is reloaded from its slot instead.
  let isAsCheapAsAMove = true, isMoveImm = true, mayLoad = false in
    def Load_i32_Imm : MC6809LoadBase<AQc, (ins i32imm:$imm)>;
  let mayLoad = true, Defs = [NZ, V], canFoldAsLoad = 1 in
    def Load_i32_Mem : MC6809LoadBase<AQc, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<"Load_i32", "Mem">, KeepCCForm<"Load_i32_Mem", "no">;
  // i32 indirect-indexed load: AQ = *(*(idx+offset)). Single LDQ [n,r].
  // HD6309-only, like all i32.
  let mayLoad = true, Defs = [NZ, V] in
    def Load_i32_MemIndirect : MC6809LoadBase<AQc, (ins INDEX16:$idx, unknown:$offset)>;
  // i32 global load, register deferred (AQc), expanded by expandLoadSym.
  let mayLoad = true, Defs = [NZ, V] in
    def Load_i32_Sym : MC6809LoadBase<AQc, (ins unknown:$sym)>, StaticStackForm<"Load_i32", "Sym">, KeepCCForm<"Load_i32_Sym", "no">;
  // The reload of a 32-bit value (see MC6809Load's _MemKeepCC).
  let mayLoad = true, Defs = []<Register> in {
    let canFoldAsLoad = 1 in
    def Load_i32_MemKeepCC : MC6809LoadBase<AQc, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<"Load_i32_KeepCC", "Mem">, KeepCCForm<"Load_i32_Mem", "yes">;
    def Load_i32_SymKeepCC : MC6809LoadBase<AQc, (ins unknown:$sym)>, StaticStackForm<"Load_i32_KeepCC", "Sym">, KeepCCForm<"Load_i32_Sym", "yes">;
  }
}

// Loads a 0/1 boolean into the LSB of an ACC8 byte (or directly into
// a CC bit when the dst is a named NZVC physreg).  The expansion
// dispatches on the chosen dst register.
def Load_i1_Imm : MC6809LogicalInstr {
  dag OutOperandList = (outs ACC8:$dst);
  dag InOperandList = (ins i1imm:$val);
  let isAsCheapAsAMove = true;
  let isMoveImm = true;
}

// --- Concrete instructions (register-specific, assembler/disassembler) ---

// 8-bit loads: LDA/LDB (6809 Page 1)
defm LDA : Load8Concrete<"lda", Opcode<0x86,1>, Opcode<0x96,1>,
                          Opcode<0xA6,1>, Opcode<0xB6,1>,
                          [NZ,N,Z,V,AA], AA>;
defm LDB : Load8Concrete<"ldb", Opcode<0xC6,1>, Opcode<0xD6,1>,
                          Opcode<0xE6,1>, Opcode<0xF6,1>,
                          [NZ,N,Z,V,AB], AB>;

// 16-bit loads: LDD/LDX/LDU (6809 Page 1)
//
// LDD writes D and nothing else. Q is not among its defs: W, the other half
// of Q, keeps its value, and a def of Q here would tell every liveness
// query made after register allocation that W dies at each LDD above its
// reader. (The allocator never sees this instruction: it works on the
// Load_i16 pseudos, whose register operand is the def.)
defm LDD : Load16Concrete<"ldd", Opcode<0xCC,1>, Opcode<0xDC,1>,
                           Opcode<0xEC,1>, Opcode<0xFC,1>,
                           [NZ,N,Z,V,AA,AB,AD], AD>;
defm LDX : Load16Concrete<"ldx", Opcode<0x8E,1>, Opcode<0x9E,1>,
                           Opcode<0xAE,1>, Opcode<0xBE,1>,
                           [NZ,N,Z,V,IX], IX>;
defm LDU : Load16Concrete<"ldu", Opcode<0xCE,1>, Opcode<0xDE,1>,
                           Opcode<0xEE,1>, Opcode<0xFE,1>,
                           [NZ,N,Z,V,SU], SU>;

// 8-bit loads: LDE/LDF (6309 Page 3)
defm LDE : Load8Concrete_P3<"lde", Opcode<0x86,3>, Opcode<0x96,3>,
                             Opcode<0xA6,3>, Opcode<0xB6,3>,
                             [NZ,N,Z,V,AE], AE>;
defm LDF : Load8Concrete_P3<"ldf", Opcode<0xC6,3>, Opcode<0xD6,3>,
                             Opcode<0xE6,3>, Opcode<0xF6,3>,
                             [NZ,N,Z,V,AF], AF>;

// 16-bit loads: LDY/LDS (6809 Page 2), LDW (6309 Page 2)
defm LDY : Load16Concrete_P2<"ldy", Opcode<0x8E,2>, Opcode<0x9E,2>,
                              Opcode<0xAE,2>, Opcode<0xBE,2>,
                              [NZ,N,Z,V,IY], IY>;
defm LDS : Load16Concrete_P2<"lds", Opcode<0xCE,2>, Opcode<0xDE,2>,
                              Opcode<0xEE,2>, Opcode<0xFE,2>,
                              [NZ,N,Z,V,SS], SS>;
let Predicates = [IsHD6309] in {
  defm LDW : Load16Concrete_P2<"ldw", Opcode<0x86,2>, Opcode<0x96,2>,
                                Opcode<0xA6,2>, Opcode<0xB6,2>,
                                [NZ,N,Z,V,AE,AF,AW], AW>;
}

// LDQ (6309, 32-bit): immediate on Page 1, dir/idx/ext on Page 2.
let Predicates = [IsHD6309], mayLoad = true,
    IdxValueEnc = AQ.HWEncoding, IdxAccess = 1,
    FlagValue = FlagValueOf<"ldq", AQ>.Bits in {
  let mayLoad = false in
  def LDQi32 : MC6809Immediate32Bit_P1<(outs), "ldq", Opcode<0xCD,1>,
               [NZ,N,Z,V,AA,AB,AD,AE,AF,AW,AQ], []>;
  def LDQd   : MC6809Direct_P2<(outs), "ldq", Opcode<0xDC,2>,
               [NZ,N,Z,V,AA,AB,AD,AE,AF,AW,AQ], []>;
  defm LDQi  : MC6809Indexed_P2<"ldq", Opcode<0xEC,2>, (outs),
               [NZ,N,Z,V,AA,AB,AD,AE,AF,AW,AQ], []>;
  def LDQe   : MC6809Extended_P2<(outs), "ldq", Opcode<0xFC,2>,
               [NZ,N,Z,V,AA,AB,AD,AE,AF,AW,AQ], []>;  def LDQd_form : IndexedFormInfo<LDQd, "LDQi", 7>;
  def LDQi32_form : IndexedFormInfo<LDQi32, "LDQi", 14>;
}

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

// Bug #311 Phase 1 step 1.1 (2026-05-20): retired.  Load_i1_Imm's dst
// moved to ACC8; legalizer extends G_CONSTANT i1 → G_CONSTANT i8 before
// isel, so this pattern's `(i1 imm)` shape no longer appears.

multiclass MC6809LoadPat<ValueType vtype> {
  def _#vtype#_Imm : Pat<(vtype imm:$val), (!cast<Instruction>("Load_"#vtype#"_Imm") imm:$val)>;
  def _#vtype#_Idx_Zero : Pat<(vtype (load INDEX16:$idx)), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, (i16 0))>;
  def _#vtype#_Idx_Imm : Pat<(vtype (load (am_ls_indexed_imm_offset INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, i16imm:$offset)>;
  def _#vtype#_Unmerge_Idx_Imm : Pat<(vtype (load (am_ls_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, i16imm:$offset)>;
  def _#vtype#_Idx_Reg8 : Pat<(vtype (load (am_ls_indexed_reg_offset INDEX16:$idx, ACC8:$offset))), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, ACC8:$offset)>;
  def _#vtype#_Idx_Reg16 : Pat<(vtype (load (am_ls_indexed_reg_offset INDEX16:$idx, ACC16:$offset))), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, ACC16:$offset)>;
  def _#vtype#_Frame_Index : Pat<(vtype (load (am_ls_frame_index INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>("Load_"#vtype#"_Mem") INDEX16:$idx, i16imm:$offset)>;
}

defm LoadPat_i8 : MC6809LoadPat<i8>;
defm LoadPat_i16 : MC6809LoadPat<i16>;
let Predicates = [IsHD6309] in {
  defm LoadPat_i32 : MC6809LoadPat<i32>;
}

// Indirect-indexed loads (i8/i16 only -- i32 has no _MemIndirect pseudo). Deref
// a pointer that itself sits at [idx+offset] -> ld [offset,idx]. Higher
// complexity than the plain deref patterns so it is tried first (it folds an
// extra load away).
multiclass MC6809LoadIndirectPat<ValueType vtype> {
  let AddedComplexity = 20 in
  def _#vtype#_Idx_Indirect : Pat<(vtype (load (am_ls_indexed_indirect INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>("Load_"#vtype#"_MemIndirect") INDEX16:$idx, i16imm:$offset)>;
}
defm LoadIndirectPat_i8  : MC6809LoadIndirectPat<i8>;
defm LoadIndirectPat_i16 : MC6809LoadIndirectPat<i16>;
let Predicates = [IsHD6309] in {
  defm LoadIndirectPat_i32 : MC6809LoadIndirectPat<i32>;
}

//===----------------------------------------------------------------------===//
// Store Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809StoreBase<RegisterClass src, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V];
  let mayStore = true;
  dag OutOperandList = (outs);
  dag InOperandList = !con((ins src:$src), operand);
}

multiclass MC6809Store<RegisterClass src> {
  let mayLoad = true in
  // Indirect-indexed store: *(*(idx + offset)) = src. mayLoad too (it reads the
  // in-memory pointer at [idx+offset] before storing through it). Same shape as
  // _Mem; expanded to the [n,r] indirect store opcode.
  def _MemIndirect : MC6809StoreBase<src, (ins INDEX16:$idx, unknown:$offset)>;
  def _Mem : MC6809StoreBase<src, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">, KeepCCForm<NAME#"_Mem", "no">;
  // store to a global's address, register choice deferred to regalloc
  // (src is the class vreg). expandStoreSym picks the concrete reg-specific
  // opcode + addressing mode (direct page / extended / PC-relative).
  def _Sym : MC6809StoreBase<src, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">, KeepCCForm<NAME#"_Sym", "no">;
  // A spill: the store to a stack slot that the register allocator puts in.
  // Like a reload (MC6809Load's _MemKeepCC) it defines no flags.
  let Defs = []<Register> in {
    def _MemKeepCC : MC6809StoreBase<src, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME#"_KeepCC", "Mem">, KeepCCForm<NAME#"_Mem", "yes">;
    def _SymKeepCC : MC6809StoreBase<src, (ins unknown:$sym)>, StaticStackForm<NAME#"_KeepCC", "Sym">, KeepCCForm<NAME#"_Sym", "yes">;
  }
}

defm Store_i8 : MC6809Store<ACC8>;
defm Store_i16 : MC6809Store<ACC16>;
defm Store_iPtr : MC6809Store<INDEX16>;

// Indirect-through-memory call, fused pre-RA from a Load_iPtr_Mem whose loaded
// function pointer is used only by indirect JSRi_o0 calls (e.g. qsort's
// comparator argument). The pointer is read from [idx + offset] as part of the
// call (MC6809 `jsr [n,r]`), so the separate register load is removed and no
// index register is tied up across the call. The addressing operands mirror
// Load_iPtr_Mem (idx, offset) so eliminateFrameIndex resolves a frame-index
// base; expandJsrIdx then selects the JSRi_*I indirect opcode by the resolved
// offset width. The call's register mask and implicit argument/clobber operands
// are appended at fusion time.
let isCall = true, mayLoad = true in
def JSR_iPtr_Mem : MC6809LogicalInstr {
  dag OutOperandList = (outs);
  dag InOperandList = (ins INDEX16:$idx, unknown:$offset);
}

//===----------------------------------------------------------------------===//
// Post-modify (auto-increment / auto-decrement) Load/Store Family
//===----------------------------------------------------------------------===//
//
// Fused at instruction selection from a Load/Store_*_Mem(p, 0) plus a pointer
// advance of +/- the access size: *p++ -> PostInc (access *p, then p += N),
// *--p -> PreDec (p -= N, then access *p). $ptr_out is tied to $ptr_in so the
// allocator keeps the pointer in one index register across the advance. The
// post-RA expander emits the ,R+ / ,R++ / ,-R / ,--R indexed encodings.

class MC6809LoadPostMod<RegisterClass dst> : MC6809LogicalInstr {
  let Defs = [NZ, V];
  let mayLoad = true;
  dag OutOperandList = (outs dst:$dst, INDEX16:$ptr_out);
  dag InOperandList = (ins INDEX16:$ptr_in);
  let Constraints = "$ptr_in = $ptr_out";
}

class MC6809StorePostMod<RegisterClass src> : MC6809LogicalInstr {
  let Defs = [NZ, V];
  let mayStore = true;
  dag OutOperandList = (outs INDEX16:$ptr_out);
  dag InOperandList = (ins src:$src, INDEX16:$ptr_in);
  let Constraints = "$ptr_in = $ptr_out";
}

def Load_i8_PostInc   : MC6809LoadPostMod<ACC8>;
def Load_i8_PreDec    : MC6809LoadPostMod<ACC8>;
def Load_i16_PostInc  : MC6809LoadPostMod<ACC16>;
def Load_i16_PreDec   : MC6809LoadPostMod<ACC16>;
def Load_iPtr_PostInc : MC6809LoadPostMod<INDEX16>;
def Load_iPtr_PreDec  : MC6809LoadPostMod<INDEX16>;

def Store_i8_PostInc   : MC6809StorePostMod<ACC8>;
def Store_i8_PreDec    : MC6809StorePostMod<ACC8>;
def Store_i16_PostInc  : MC6809StorePostMod<ACC16>;
def Store_i16_PreDec   : MC6809StorePostMod<ACC16>;
def Store_iPtr_PostInc : MC6809StorePostMod<INDEX16>;
def Store_iPtr_PreDec  : MC6809StorePostMod<INDEX16>;

// Address of a global with the index register deferred to regalloc, for the
// PIC/PIE G_GLOBAL_VALUE materialisation (the non-PIC case uses Load_iPtr_Imm's
// absolute LDX #addr). expandLeaSym emits LEA{X,Y,U} sym,pc for the allocated
// register, so the address is not pinned to IX + a COPY.
// isReMaterializable / isAsCheapAsAMove: the address is a relocatable constant
// recomputable by a single LEA, so regalloc rematerialises it under pressure
// rather than spilling+reloading (a PC-relative LEA re-resolves at any location,
// so cloning is correct). Mirrors Load_iPtr_Imm's flags for the non-PIC case.
let Defs = [Z], isReMaterializable = 1, isAsCheapAsAMove = 1 in
def Lea_iPtr_Sym : MC6809LogicalInstr, StaticStackForm<"Lea_iPtr", "Sym">, KeepCCForm<"Lea_iPtr_Sym", "no"> {
  dag OutOperandList = (outs INDEX16:$dst);
  dag InOperandList = (ins unknown:$sym);
}

// The same address where the flags must survive it -- LEA sets Z, so this is
// what MC6809InstrInfo::reMaterialize puts in while registers are being
// allocated: defines no flags. MC6809SpillFlags makes it Lea_iPtr_Sym again
// wherever nothing after it tests Z; what is left expands to
// `pshs cc ; lea ; puls cc`.
let Defs = []<Register>, isReMaterializable = 1, isAsCheapAsAMove = 1 in
def Lea_iPtr_SymKeepCC : MC6809LogicalInstr, KeepCCForm<"Lea_iPtr_Sym", "yes"> {
  dag OutOperandList = (outs INDEX16:$dst);
  dag InOperandList = (ins unknown:$sym);
}

// Address of a writable OS9 global, index register deferred to regalloc — the
// OS9 analogue of Lea_iPtr_Sym. OS9 writable data lives in the module's data
// area, reached SU-relative (SU is the data-base register); the symbol carries
// an OS9 target flag (mc6809_os9_data / _bss) the linker resolves to the
// data-area offset. expandLeaOS9Sym emits LEA{X,Y} sym,SU for the allocated
// register, so the address is not pinned to IX + a COPY. The SU base is not
// declared as a Use (like Lea_iPtr_Sym's implicit PC): SU is reserved and
// always available, so leaving the pseudo dependency-free lets regalloc
// rematerialise the address under pressure rather than spilling it.
let Defs = [Z], isReMaterializable = 1, isAsCheapAsAMove = 1 in
def Lea_iPtr_OS9Sym : MC6809LogicalInstr, KeepCCForm<"Lea_iPtr_OS9Sym", "no"> {
  dag OutOperandList = (outs INDEX16:$dst);
  dag InOperandList = (ins unknown:$sym);
}

// Lea_iPtr_OS9Sym where Z must survive it (see Lea_iPtr_SymKeepCC).
let Defs = []<Register>, isReMaterializable = 1, isAsCheapAsAMove = 1 in
def Lea_iPtr_OS9SymKeepCC : MC6809LogicalInstr, KeepCCForm<"Lea_iPtr_OS9Sym", "yes"> {
  dag OutOperandList = (outs INDEX16:$dst);
  dag InOperandList = (ins unknown:$sym);
}

// Address of an extern-weak function or read-only object on OS9, which may
// be undefined: then its address must be null, but a PC-relative LEA of a
// symbol the linker resolved to 0 yields the module's own start (a module is
// linked at 0 and placed at run time). The custom inserter (emitLeaOS9Weak)
// builds: dst = #sym (the link-time body offset, 0 when undefined); if dst
// != 0: dst += module body base (the address of _start, at body offset 0).
def Lea_iPtr_OS9Weak : MC6809Pseudo {
  dag OutOperandList = (outs INDEX16:$dst);
  dag InOperandList = (ins unknown:$sym);
  let usesCustomInserter = true;
}

let Predicates = [IsHD6309] in {
  // Bug #208 follow-up: src constrained to AQc — same rationale as
  // Load_i32. Bug #210 round 5 kept this constraint because the
  // libcall-based bitwise-i32 (legalizeBitwise → __andsi3 / __orsi3
  // / __xorsi3) eliminates hash.c's aqc starvation without needing
  // the wider class.
  //
  // Bug #300 (2026-05-15): symmetric to the Bug #299 Load_i32_Mem
  // Bug #308 (2026-05-19): symmetric to Load_i32_Mem — the original
  // Bug #221 two-LDD-slot-to-slot expansion in expandStoreIdx was
  // replaced with LDQ-from-slot + STQ-to-dst via $aq bracketed by
  // `emitAQPreservedOverHardStackScratch`.  Cross-pseudo AD-vregs
  // survive correctly at runtime, so drop AD from Defs (it was
  // dead-marked by regalloc anyway, producing the verifier hits
  // Bug #308 catalogues).
  let mayStore = true, Defs = [NZ, V] in
    def Store_i32_Mem : MC6809StoreBase<AQc, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<"Store_i32", "Mem">, KeepCCForm<"Store_i32_Mem", "no">;
  // i32 indirect-indexed store: *(*(idx+offset)) = AQ -> STQ [n,r]. mayLoad too
  // (reads the in-memory pointer first).
  let mayStore = true, mayLoad = true, Defs = [NZ, V] in
    def Store_i32_MemIndirect : MC6809StoreBase<AQc, (ins INDEX16:$idx, unknown:$offset)>;
  // i32 global store, register deferred (AQc), expanded by expandStoreSym.
  let mayStore = true, Defs = [NZ, V] in
    def Store_i32_Sym : MC6809StoreBase<AQc, (ins unknown:$sym)>, StaticStackForm<"Store_i32", "Sym">, KeepCCForm<"Store_i32_Sym", "no">;
  // The spill of a 32-bit value (see MC6809Store's _MemKeepCC).
  let mayStore = true, Defs = []<Register> in {
    def Store_i32_MemKeepCC : MC6809StoreBase<AQc, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<"Store_i32_KeepCC", "Mem">, KeepCCForm<"Store_i32_Mem", "yes">;
    def Store_i32_SymKeepCC : MC6809StoreBase<AQc, (ins unknown:$sym)>, StaticStackForm<"Store_i32_KeepCC", "Sym">, KeepCCForm<"Store_i32_Sym", "yes">;
  }
}

// --- Concrete instructions (register-specific, assembler/disassembler) ---

// 8-bit stores: STA/STB (6809 Page 1)
defm STA : Store8Concrete<"sta", Opcode<0x97,1>, Opcode<0xA7,1>, Opcode<0xB7,1>, AA>;
defm STB : Store8Concrete<"stb", Opcode<0xD7,1>, Opcode<0xE7,1>, Opcode<0xF7,1>, AB>;

// 16-bit stores: STD/STX/STU (6809 Page 1)
defm STD : Store16Concrete<"std", Opcode<0xDD,1>, Opcode<0xED,1>, Opcode<0xFD,1>, AD>;
defm STX : Store16Concrete<"stx", Opcode<0x9F,1>, Opcode<0xAF,1>, Opcode<0xBF,1>, IX>;
defm STU : Store16Concrete<"stu", Opcode<0xDF,1>, Opcode<0xEF,1>, Opcode<0xFF,1>, SU>;

// 8-bit stores: STE/STF (6309 Page 3)
defm STE : Store8Concrete_P3<"ste", Opcode<0x97,3>, Opcode<0xA7,3>, Opcode<0xB7,3>, AE>;
defm STF : Store8Concrete_P3<"stf", Opcode<0xD7,3>, Opcode<0xE7,3>, Opcode<0xF7,3>, AF>;

// 16-bit stores: STY/STS (6809 Page 2), STW (6309 Page 2)
defm STY : Store16Concrete_P2<"sty", Opcode<0x9F,2>, Opcode<0xAF,2>, Opcode<0xBF,2>, IY>;
defm STS : Store16Concrete_P2<"sts", Opcode<0xDF,2>, Opcode<0xEF,2>, Opcode<0xFF,2>, SS>;
let Predicates = [IsHD6309] in {
  defm STW : Store16Concrete_P2<"stw", Opcode<0x97,2>, Opcode<0xA7,2>, Opcode<0xB7,2>, AW>;
}

// STQ (6309, 32-bit): dir/idx/ext on Page 2.
let Predicates = [IsHD6309], mayStore = true,
    IdxValueEnc = AQ.HWEncoding, IdxAccess = 2,
    FlagValue = FlagValueOf<"stq", AQ>.Bits in {
  def STQd  : MC6809Direct_P2<(outs), "stq", Opcode<0xDD,2>, [NZ,N,Z,V], [AQ]>;
  defm STQi : MC6809Indexed_P2<"stq", Opcode<0xED,2>, (outs), [NZ,N,Z,V], [AQ]>;
  def STQe  : MC6809Extended_P2<(outs), "stq", Opcode<0xFD,2>, [NZ,N,Z,V], [AQ]>;  def STQd_form : IndexedFormInfo<STQd, "STQi", 7>;
}

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

multiclass MC6809StorePat<ValueType vtype, RegisterClass reg> {
  def _#vtype#_Idx_Zero : Pat<(store reg:$src, INDEX16:$idx), (!cast<Instruction>("Store_"#vtype#"_Mem") reg:$src, INDEX16:$idx, (i16 0))>;
  def _#vtype#_Idx_Imm : Pat<(store reg:$src, (am_ls_indexed_imm_offset INDEX16:$idx, i16imm:$offset)), (!cast<Instruction>("Store_"#vtype#"_Mem") reg:$src, INDEX16:$idx, i16imm:$offset)>;
  def _#vtype#_Unmerge_Idx_Imm : Pat<(store reg:$src, (am_ls_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset)), (!cast<Instruction>("Store_"#vtype#"_Mem") reg:$src, INDEX16:$idx, i16imm:$offset)>;
  // Register-offset STORE (P1 store half): a sole-use G_SEXT of an i8 index rides
  // the hardware-sign-extended 8-bit accumulator offset (STB A,X / STA B,X),
  // eliding the explicit SEX-to-D and the LEAX. Safe ONLY for a byte (i8) value:
  // the value (A or B) and the DISTINCT 8-bit offset vreg are both live at the
  // store, so they interfere and regalloc places them in OPPOSITE accumulators --
  // no value/offset overlap. (When value and offset are the SAME vreg they hold
  // the same value, so `stb b,x` = store v at a[v] is still correct.) A 16-bit
  // value is D = A:B and would overlap ANY 8-bit offset, and a 16-bit (D) offset
  // is a superset of the byte value, so neither is wired -- those fall back to
  // the LEAX + zero-offset form. The matcher (selectLSIndexedRegOffset) only
  // returns the sext-i8 case; the post-RA foldLEAIntoLoad has no store analog, so
  // this pre-RA Pat is the only place the register-offset store is recovered.
  if !eq(vtype, i8) then {
    def _#vtype#_Idx_Reg8 : Pat<(store reg:$src, (am_ls_indexed_reg_offset INDEX16:$idx, ACC8:$offset)), (!cast<Instruction>("Store_"#vtype#"_Mem") reg:$src, INDEX16:$idx, ACC8:$offset)>;
  }
  def _#vtype#_Frame_Index : Pat<(store reg:$src, (am_ls_frame_index INDEX16:$idx, ACC16:$offset)), (!cast<Instruction>("Store_"#vtype#"_Mem") reg:$src, INDEX16:$idx, i16imm:$offset)>;
}

defm StorePat_i8 : MC6809StorePat<i8, ACC8>;
defm StorePat_i16 : MC6809StorePat<i16, ACC16>;
defm StorePat_iPtr : MC6809StorePat<i16, INDEX16>;
let Predicates = [IsHD6309] in {
  // Match the Store_i32 pseudo's AQc src class (bug #208).
  defm StorePat_i32 : MC6809StorePat<i32, AQc>;
}

// Indirect-indexed stores (i8/i16 only -- i32 has no _MemIndirect pseudo).
// Store through a pointer that itself sits at [idx+offset] -> st [offset,idx].
multiclass MC6809StoreIndirectPat<ValueType vtype, RegisterClass reg> {
  let AddedComplexity = 20 in
  def _#vtype#_Idx_Indirect : Pat<(store reg:$src, (am_ls_indexed_indirect INDEX16:$idx, i16imm:$offset)), (!cast<Instruction>("Store_"#vtype#"_MemIndirect") reg:$src, INDEX16:$idx, i16imm:$offset)>;
}
defm StoreIndirectPat_i8  : MC6809StoreIndirectPat<i8, ACC8>;
defm StoreIndirectPat_i16 : MC6809StoreIndirectPat<i16, ACC16>;
let Predicates = [IsHD6309] in {
  defm StoreIndirectPat_i32 : MC6809StoreIndirectPat<i32, AQc>;
}

//===----------------------------------------------------------------------===//
// Arithmetic (Add/Sub) Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

// `op ,ptr+` / `,ptr++` / `,-ptr` / `,--ptr`: the memory source is read
// through a pointer that steps by the access size -- after the access when
// $step is positive, before it when negative -- and the stepped pointer is
// defined by the op (tied to the input). Formed pre-RA from an op's _Mem
// form at offset 0 and the pointer's step (MC6809FoldLoadIntoConsumer).
// The word forms admit the HD6309 W only where the op has an indexed
// encoding for it (ADD/SUB); the carry and bitwise ops keep to D and its
// imaginaries, and the byte forms to A/B and theirs like the _Mem forms --
// cheating through D/B here would only trade the step for the moves.
class MC6809ArithStepBase<RegisterClass dst, list<Register> defs,
                          list<Register> uses = [], bit sideEffects = 0>
    : MC6809LogicalInstr {
  let Defs = defs;
  let Uses = uses;
  let hasSideEffects = sideEffects;
  let mayLoad = 1;
  dag OutOperandList = (outs dst:$dst, INDEX16:$ptr_out);
  dag InOperandList = (ins dst:$src, INDEX16:$ptr_in, i8imm:$step);
  let Constraints = "$dst = $src, $ptr_out = $ptr_in";
}

class MC6809ArithmeticBase<RegisterClass dst, RegisterClass src, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs dst:$dst);
  dag InOperandList = !con((ins src:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #214 / Bug #217 — per-half byte _Reg variant.
// path-(c) of emit6809RegByteFromMem clobbers the hardware accumulator
// half used by LHS and to host the result. To declare this honestly to
// regalloc WITHOUT the union-claim that broke #217 at non-LTO opt
// levels: dst is constrained to ABc so regalloc commits to B-half
// pre-RA. AA-half is untouched; values in AA are preserved without
// regalloc-inserted save/restore.
//
// ABc is now a genuine one-register class ({AB}; its spill-register members
// were retired with the stock frame-index spill migration), so the
// expansion's B-half transit register IS the explicit $dst. The AB
// entry these classes used to carry in Defs is gone: a physical AB
// def at the same slot as the ABc dst def made the dst unassignable
// to the only register in its class ("Some interferences are not
// with virtual registers"). The explicit tied dst operand is the
// honest clobber declaration. Same reasoning for the A-half and the
// Carry/CarryUse/OverflowUse mirrors below.
// ACC8_AB (not the single-register ABc/AAc): with the byte spill
// pseudo-registers retired and the reg-reg patterns emitting _Reg on both
// CPUs, overlapping byte chains would oversubscribe a singleton dst class
// (two unspillable ABc vregs colliding in strtoll's i64 accumulation).
// The B/A naming is now only a historical hint -- the expansion picks the
// ADDA/ADDB opcode family from the ASSIGNED register (getByteOpcodes), so
// either half works. Selector sites that need a specific half for
// MERGE_LOHI pairing still narrow their vregs explicitly.
class MC6809ArithmeticBaseRegByteB<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #221 Phase A — A-half mirror of MC6809ArithmeticBaseRegByteB.
// Constrains dst to AAc and declares Defs += AA
// only. Used by the parallel `_RegA` pseudos defined alongside the
// `_RegB` ones; Phase B wires the selector to choose between them
// based on the upstream value's natural half. Phase A introduces the
// pseudo without selector wiring — `_RegA` exists but no emission
// path uses it, so the binary is byte-identical to today.
class MC6809ArithmeticBaseRegByteA<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

// memDst/memSrc default to dst/src but let the byte instantiations narrow only
// the indexed/pull memory variants to ACC8_AB_SP (off the unencodable HD6309
// E/F accumulators). _Imm/_Reg keep the full class so a shared accumulator vreg
// from an ACC8 producer isn't over-constrained.
multiclass MC6809Arithmetic<ValueType vtype, RegisterClass dst, RegisterClass src, bit IsByte = 0,
                            RegisterClass memDst = dst, RegisterClass memSrc = src> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809ArithmeticBase<dst, src, (ins !cast<Operand>(vtype#"imm"):$val)>;
  }
  let mayLoad = true in {
    def _Mem : MC6809ArithmeticBase<memDst, memSrc, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // P3b: indirect-indexed (`op [n,r]`) -- same operands as _Mem, expanded to
    // the indirect-sibling opcode via indirectSiblingOf in expandIdxImm.
    def _MemIndirect : MC6809ArithmeticBase<memDst, memSrc, (ins INDEX16:$idx, unknown:$offset)>;
    // Static-stack sibling of _Mem: the memory operand is a static-frame
    // symbol (TI_STATIC_STACK target index) rather than an index register +
    // offset. eliminateFrameIndex rewrites a _Mem whose frame index moved to
    // the static frame into this form; the post-RA expander emits the
    // extended (or PC-relative under PIC) access. Same tie and Defs as _Mem.
    def _Sym : MC6809ArithmeticBase<memDst, memSrc, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    if !ne(vtype, i32) then
      def _MemStep : MC6809ArithStepBase<!if(IsByte, ACC8_AB_SP, ACC16), [NZ, V, C]>;
    let Predicates = [IsHD6309] in {
      if !eq(IsByte, 1) then {
        // Bug #214/#217 default: B-half routing. `_Reg` keeps the
        // current emission path so existing C++ refs to
        // MC6809::<X>_i8_Reg remain valid and unchanged.
        def _Reg  : MC6809ArithmeticBaseRegByteB<(ins ACC8_AB_DP:$src2)>;
        // Bug #221 Phase A: parallel A-half pseudo. Phase B's selector
        // heuristic will choose between _RegA and _Reg (= _RegB) based
        // on the upstream value's natural half. Currently unused.
        def _RegA : MC6809ArithmeticBaseRegByteA<(ins ACC8_AB_DP:$src2)>;
      } else {
        def _Reg : MC6809ArithmeticBase<dst, src, (ins src:$src2)>;
        // Second source in an index register. The 6809 has no register-
        // register ADDD: the second operand is read from memory, and the
        // expander pushes it there (`pshs r; op ,s`) -- so an index register
        // serves exactly as well as an accumulator, and much better than
        // the alternative when D is taken (an imaginary register with all
        // its staging). Retargeted from _Reg when the second source arrives
        // in the index bank (MC6809FoldBankCross); same expansion.
        if !eq(vtype, i16) then
          def _RegIdx : MC6809ArithmeticBase<dst, src, (ins INDEX16:$src2)>;
      }
    }
  }
}

let isAdd = true in {
  // Narrow only the byte _Mem/_MemIndirect/_Pull accumulator to ACC8_AB_SP
  // (ACC8 minus HD6309 E/F) — those have no `ADDE`/`ANDF n,x` encoding.
  defm Add_i8 : MC6809Arithmetic<i8, ACC8, ACC8, /*IsByte=*/1, ACC8_AB_SP, ACC8_AB_SP>;
  defm Add_i16 : MC6809Arithmetic<i16, ACC16, ACC16>;
  // Bug #297 (2026-05-15): native HD6309 i32 ADD via page-2 ADDW (low
  // word in AW) + ADCD (high word in AD, carry-in). Pseudos are dead
  // code at this commit — no selector or expander references them yet;
  // selector wiring and legalizer flip land in later #297 commits.
  let Predicates = [IsHD6309] in
    defm Add_i32 : MC6809Arithmetic<i32, ACC32, ACC32>;
}
defm Sub_i8 : MC6809Arithmetic<i8, ACC8, ACC8, /*IsByte=*/1, ACC8_AB_SP, ACC8_AB_SP>;
defm Sub_i16 : MC6809Arithmetic<i16, ACC16, ACC16>;
// Bug #297: native HD6309 i32 SUB via page-2 SUBW + SBCD.
let Predicates = [IsHD6309] in
  defm Sub_i32 : MC6809Arithmetic<i32, ACC32, ACC32>;

// (The former standalone Add_i32_Sym / Sub_i32_Sym defs are now the
// multiclass _Sym members above — every arith/carry/bitwise/compare family
// gets its static-stack sibling from its multiclass, keeping
// getStaticSymOpcode the single source of truth for lowerability.)

// --- Carry-setting variants ---
//
// SetCarry / SetCarryUse pairs implement the lo/hi halves of an
// i16-narrowed-from-i32 add-with-carry: SetCarry produces a carry-out
// (a scheduling-phantom s1 vreg in PHANTOM_CARRY) and SetCarryUse
// consumes it.  The vreg threads the SSA dependency producer→consumer;
// the actual carry value flows through CC.C in the emitted hardware.
//
// Two invariants protect CC.C across the pair:
//
//   1. `Defs = [NZ, V, C]` — declare the CC.C clobber honestly.
//   2. `hasSideEffects = 1` — make the pseudo a scheduling barrier so
//      the pre-RA scheduler can't slip a CC-clobbering instruction
//      between SetCarry and SetCarryUse.
//
// The IR-level carry vreg is tracked selector-side via
// CCFlagChainTracker in MC6809InstructionSelector.cpp.  Same base class
// is shared with SetOverflow because the hardware expansion is identical
// — only the IR vreg's semantic flag (C vs V) differs, recorded by the
// tracker.
class MC6809ArithmeticBaseCarry<RegisterClass dst, RegisterClass src, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  // bug #57: scheduling barrier — see the long comment above.
  let hasSideEffects = 1;
  dag OutOperandList = (outs dst:$dst);
  dag InOperandList = !con((ins src:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #214 / Bug #217 — per-half byte SetCarry _Reg variant.
// See MC6809ArithmeticBaseRegByteB for the rationale. Carries the
// hasSideEffects scheduling barrier (bug #57).
class MC6809ArithmeticBaseCarryRegByteB<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #221 Phase A — A-half mirror of the SetCarry byte _Reg variant.
class MC6809ArithmeticBaseCarryRegByteA<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

multiclass MC6809ArithmeticCarry<ValueType vtype, RegisterClass dst, RegisterClass src, bit IsByte = 0> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809ArithmeticBaseCarry<dst, src, (ins !cast<Operand>(vtype#"imm"):$val)>;
  }
  let mayLoad = true in {
    def _Mem : MC6809ArithmeticBaseCarry<dst, src, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // Static-stack sibling — see MC6809Arithmetic's _Sym member.
    def _Sym : MC6809ArithmeticBaseCarry<dst, src, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    if !ne(vtype, i32) then
      def _MemStep : MC6809ArithStepBase<!if(IsByte, ACC8_AB_SP, ACC16), [NZ, V, C], [], 1>;
    let Predicates = [IsHD6309] in {
      if !eq(IsByte, 1) then {
        def _Reg  : MC6809ArithmeticBaseCarryRegByteB<(ins ACC8_AB_DP:$src2)>;
        // Bug #221 Phase A: parallel A-half pseudo (currently unused).
        def _RegA : MC6809ArithmeticBaseCarryRegByteA<(ins ACC8_AB_DP:$src2)>;
      } else {
        def _Reg : MC6809ArithmeticBaseCarry<dst, src, (ins src:$src2)>;
        if !eq(vtype, i16) then
          def _RegIdx : MC6809ArithmeticBaseCarry<dst, src, (ins INDEX16:$src2)>;
      }
    }
  }
}

let isAdd = true in {
  defm AddSetCarry_i8 : MC6809ArithmeticCarry<i8, ACC8, ACC8, /*IsByte=*/1>;
  defm AddSetCarry_i16 : MC6809ArithmeticCarry<i16, ACC16, ACC16>;
  // Bug #297: i32 carry-out variant. Used by G_UADDO i32 selector
  // (commit 4); currently dormant.
  let Predicates = [IsHD6309] in
    defm AddSetCarry_i32 : MC6809ArithmeticCarry<i32, ACC32, ACC32>;
}
defm SubSetCarry_i8 : MC6809ArithmeticCarry<i8, ACC8, ACC8, /*IsByte=*/1>;
defm SubSetCarry_i16 : MC6809ArithmeticCarry<i16, ACC16, ACC16>;
let Predicates = [IsHD6309] in
  defm SubSetCarry_i32 : MC6809ArithmeticCarry<i32, ACC32, ACC32>;

// Bug #147: parallel pseudos for *signed* G_SADDO / G_SSUBO. Same machine
// expansion as SetCarry (same ADD/SUB/ADC/SBC instructions); the IR
// vreg's value semantically represents the V flag rather than C. The
// selector's CCFlagChainTracker records `Flag = MC6809::V` for these.
let isAdd = true in {
  defm AddSetOverflow_i8  : MC6809ArithmeticCarry<i8,  ACC8,  ACC8, /*IsByte=*/1>;
  defm AddSetOverflow_i16 : MC6809ArithmeticCarry<i16, ACC16, ACC16>;
  // Bug #297: i32 signed-overflow variant.
  let Predicates = [IsHD6309] in
    defm AddSetOverflow_i32 : MC6809ArithmeticCarry<i32, ACC32, ACC32>;
}
defm SubSetOverflow_i8  : MC6809ArithmeticCarry<i8,  ACC8,  ACC8, /*IsByte=*/1>;
defm SubSetOverflow_i16 : MC6809ArithmeticCarry<i16, ACC16, ACC16>;
let Predicates = [IsHD6309] in
  defm SubSetOverflow_i32 : MC6809ArithmeticCarry<i32, ACC32, ACC32>;

// --- Carry-using variants ---
//
// SetCarryUse / SetOverflowUse pseudos consume the producer's
// scheduling-phantom carry vreg AND read CC.C implicitly via Uses=[C].
// Both are ADC or SBC: the overflow form is named for the flag it yields,
// and what it takes in is the carry of the half below, like the other.
// Selector places the consumer
// adjacent to its producer when possible; for cross-BB transitions or
// CC-clobbering intermediates it inserts a byte materialise via
// MaterializeCC_C_to_byte / MaterializeCC_V_to_byte so the value
// survives the gap.
class MC6809ArithmeticBaseSetCarryUse<RegisterClass dst, RegisterClass src, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs dst:$dst);
  dag InOperandList = !con((ins src:$src), operand);
  let Constraints = "$dst = $src";
}

class MC6809ArithmeticBaseSetOverflowUse<RegisterClass dst, RegisterClass src, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs dst:$dst);
  dag InOperandList = !con((ins src:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #214 / Bug #217 — per-half byte SetCarryUse / SetOverflowUse _Reg
// variants. See MC6809ArithmeticBaseRegByteB for the rationale.
class MC6809ArithmeticBaseSetCarryUseRegByteB<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

class MC6809ArithmeticBaseSetOverflowUseRegByteB<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

// Bug #221 Phase A — A-half mirrors of the SetCarryUse / SetOverflowUse
// byte _Reg variants. Carry-in flag flow declared via Uses=[C] (same as
// the B-half variants); the only delta is dst class + Defs += AA.
class MC6809ArithmeticBaseSetCarryUseRegByteA<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

class MC6809ArithmeticBaseSetOverflowUseRegByteA<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let Uses = [C];
  let hasSideEffects = 1;
  dag OutOperandList = (outs ACC8_AB:$dst);
  dag InOperandList = !con((ins ACC8_AB:$src), operand);
  let Constraints = "$dst = $src";
}

multiclass MC6809ArithmeticCarryUse<ValueType vtype, RegisterClass dst, RegisterClass src, bit IsByte = 0> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809ArithmeticBaseSetCarryUse<dst, src, (ins !cast<Operand>(vtype#"imm"):$val)>;
  }
  let mayLoad = true in {
    def _Mem : MC6809ArithmeticBaseSetCarryUse<dst, src, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // Static-stack sibling -- see MC6809Arithmetic's _Sym member. None for
    // i32: its expansion (the EXG D,W sequence of
    // expandAddSubCarryUse_i32_Mem) has no static-stack form, so a slot an
    // i32 carry-in add or subtract reaches stays on the dynamic frame.
    if !ne(vtype, i32) then
      def _Sym : MC6809ArithmeticBaseSetCarryUse<dst, src, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    if !eq(IsByte, 1) then
      def _MemStep : MC6809ArithStepBase<ACC8_AB_SP, [NZ, V, C], [C], 1>;
    let Predicates = [IsHD6309] in {
      if !eq(IsByte, 1) then {
        def _Reg  : MC6809ArithmeticBaseSetCarryUseRegByteB<(ins ACC8_AB_DP:$src2)>;
        // Bug #221 Phase A: parallel A-half pseudo (currently unused).
        def _RegA : MC6809ArithmeticBaseSetCarryUseRegByteA<(ins ACC8_AB_DP:$src2)>;
      } else {
        def _Reg : MC6809ArithmeticBaseSetCarryUse<dst, src, (ins src:$src2)>;
        if !eq(vtype, i16) then
          def _RegIdx : MC6809ArithmeticBaseSetCarryUse<dst, src, (ins INDEX16:$src2)>;
      }
    }
  }
}

multiclass MC6809ArithmeticOverflowUse<ValueType vtype, RegisterClass dst, RegisterClass src, bit IsByte = 0> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809ArithmeticBaseSetOverflowUse<dst, src, (ins !cast<Operand>(vtype#"imm"):$val)>;
  }
  let mayLoad = true in {
    def _Mem : MC6809ArithmeticBaseSetOverflowUse<dst, src, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // Static-stack sibling, none for i32 -- see MC6809ArithmeticCarryUse.
    if !ne(vtype, i32) then
      def _Sym : MC6809ArithmeticBaseSetOverflowUse<dst, src, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    if !eq(IsByte, 1) then
      def _MemStep : MC6809ArithStepBase<ACC8_AB_SP, [NZ, V, C], [V], 1>;
    let Predicates = [IsHD6309] in {
      if !eq(IsByte, 1) then {
        def _Reg  : MC6809ArithmeticBaseSetOverflowUseRegByteB<(ins ACC8_AB_DP:$src2)>;
        // Bug #221 Phase A: parallel A-half pseudo (currently unused).
        def _RegA : MC6809ArithmeticBaseSetOverflowUseRegByteA<(ins ACC8_AB_DP:$src2)>;
      } else {
        def _Reg : MC6809ArithmeticBaseSetOverflowUse<dst, src, (ins src:$src2)>;
        if !eq(vtype, i16) then
          def _RegIdx : MC6809ArithmeticBaseSetOverflowUse<dst, src, (ins INDEX16:$src2)>;
      }
    }
  }
}

let isAdd = true in {
  defm AddSetCarryUse_i8 : MC6809ArithmeticCarryUse<i8, ACC8, ACC8, /*IsByte=*/1>;
  defm AddSetCarryUse_i16 : MC6809ArithmeticCarryUse<i16, ACC16, ACC16>;
  // Bug #297: i32 carry-in chain participant. Used by G_UADDE i32
  // selector (commit 4) to model the second word's add-with-carry.
  let Predicates = [IsHD6309] in
    defm AddSetCarryUse_i32 : MC6809ArithmeticCarryUse<i32, ACC32, ACC32>;
}

defm SubSetCarryUse_i8 : MC6809ArithmeticCarryUse<i8, ACC8, ACC8, /*IsByte=*/1>;
defm SubSetCarryUse_i16 : MC6809ArithmeticCarryUse<i16, ACC16, ACC16>;
let Predicates = [IsHD6309] in
  defm SubSetCarryUse_i32 : MC6809ArithmeticCarryUse<i32, ACC32, ACC32>;

// Bug #147: chain-extend variants for *signed* G_SADDE / G_SSUBE.
// They yield overflow and take carry in: Uses=[C] on the *Use base class.
let isAdd = true in {
  defm AddSetOverflowUse_i8  : MC6809ArithmeticOverflowUse<i8,  ACC8,  ACC8, /*IsByte=*/1>;
  defm AddSetOverflowUse_i16 : MC6809ArithmeticOverflowUse<i16, ACC16, ACC16>;
  // Bug #297: i32 signed-overflow chain participant.
  let Predicates = [IsHD6309] in
    defm AddSetOverflowUse_i32 : MC6809ArithmeticOverflowUse<i32, ACC32, ACC32>;
}
defm SubSetOverflowUse_i8  : MC6809ArithmeticOverflowUse<i8,  ACC8,  ACC8, /*IsByte=*/1>;
defm SubSetOverflowUse_i16 : MC6809ArithmeticOverflowUse<i16, ACC16, ACC16>;
let Predicates = [IsHD6309] in
  defm SubSetOverflowUse_i32 : MC6809ArithmeticOverflowUse<i32, ACC32, ACC32>;

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete arithmetic instructions (ADDA, ADDB, ADDD, SUBA, SUBB, SUBD, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

// `indirect` is what the CPU must have for the `op [n,r]` form: nothing for
// the operations that have an instruction on both, the 6309 for the 16-bit
// bitwise ones, which the 6809 does a byte at a time and so has no single
// instruction to give an indirect operand to.
multiclass MC6809ArithPat<SDNode node, ValueType vtype, RegisterClass reg, string inst, list<Predicate> indirect = []> {
  def _Imm : Pat<(vtype (node reg:$src, imm:$val)), (!cast<Instruction>(inst#"_"#vtype#"_Imm") reg:$src, imm:$val)>;
  def _Idx_Imm : Pat<(vtype (node reg:$src, (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, imm:$offset)>;
  let Predicates = indirect in
  def _Idx_Indirect : Pat<(vtype (node reg:$src, (am_indexed_indirect INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>(inst#"_"#vtype#"_MemIndirect") reg:$src, INDEX16:$idx, imm:$offset)>;
  def _Unmerge_Idx_Imm : Pat<(vtype (node reg:$src, (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset))), (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, imm:$offset)>;
  def _Idx_Reg8 : Pat<(vtype (node reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset))), (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, ACC8:$offset)>;
  def _Idx_Reg16 : Pat<(vtype (node reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset))), (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, ACC16:$offset)>;
  // One reg-reg form for both CPUs: the _Reg expansion emits the page-3
  // reg-reg op on HD6309 and the atomic PSHS / op 0,S / LEAS sequence on
  // plain 6809 (emit6809Reg*FromMem path c). The old NotHD6309 _Push_Pull
  // pattern split the push from the consumer, leaving a window the register
  // allocator filled with S-relative spill code (the push-displacement
  // offset bug class).
  def _Reg : Pat<(vtype (node reg:$src, reg:$src2)), (!cast<Instruction>(inst#"_"#vtype#"_Reg") reg:$src, reg:$src2)>;
}

multiclass MC6809ArithRevPat<SDNode node, ValueType vtype, RegisterClass reg, string inst> {
  def _Imm : Pat<(vtype (node imm:$val, reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Imm") reg:$src, imm:$val))>;
  def _Idx_Imm : Pat<(vtype (node (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, imm:$offset))>;
  def _Idx_Indirect : Pat<(vtype (node (am_indexed_indirect INDEX16:$idx, i16imm:$offset), reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_MemIndirect") reg:$src, INDEX16:$idx, imm:$offset))>;
  def _Unmerge_Idx_Imm : Pat<(vtype (node (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, imm:$offset))>;
  def _Idx_Reg8 : Pat<(vtype (node (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, ACC8:$offset))>;
  def _Idx_Reg16 : Pat<(vtype (node (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Mem") reg:$src, INDEX16:$idx, ACC16:$offset))>;
  // Same single reg-reg form for both CPUs as MC6809ArithPat above.
  def _Reg : Pat<(vtype (node reg:$src2, reg:$src)), (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>("Negate_"#vtype) (!cast<Instruction>(inst#"_"#vtype#"_Reg") reg:$src, reg:$src2)))>;
}

defm AddPat_i8 : MC6809ArithPat<add, i8, ACC8, "Add">;
defm SubPat_i8 : MC6809ArithPat<sub, i8, ACC8, "Sub">;
defm SubRevPat_i8 : MC6809ArithRevPat<sub, i8, ACC8, "Sub">;

defm AddPat_ii6 : MC6809ArithPat<add, i16, ACC16, "Add">;
defm SubPat_ii6 : MC6809ArithPat<sub, i16, ACC16, "Sub">;
defm SubRevPat_ii6 : MC6809ArithRevPat<sub, i16, ACC16, "Sub">;

// Bug #297 commit 4/6 (2026-05-15): native HD6309 i32 ADD/SUB pattern
// instantiation, inline (i.e. NOT via MC6809ArithPat).  The shared
// multiclass would reference `Push_i32` for the _Push_Pull NotHD6309
// arm, but native i32 arith is HD6309-only — defining Push_i32 just to
// satisfy TableGen's eager `!cast` would create a never-selected
// 32-bit-to-stack pseudo with no meaningful semantics on plain MC6809.
// Inline patterns sidestep the issue and keep the surface minimal:
// only the forms a legalizer-flipped G_ADD/G_SUB s32 will produce.
// Carry-out / carry-in chain patterns (AddSetCarry_i32 etc.) are
// emitted by the C++ selector in selectAddO / selectAddE (commit 4),
// not by these patterns.
let Predicates = [IsHD6309] in {
  // G_ADD i32 → Add_i32_*
  def AddPat_i32_Imm : Pat<(i32 (add ACC32:$src, imm:$val)),
                            (Add_i32_Imm ACC32:$src, imm:$val)>;
  def AddPat_i32_Idx_Imm : Pat<(i32 (add ACC32:$src,
                                      (am_indexed_imm_offset INDEX16:$idx,
                                                             i16imm:$offset))),
                                (Add_i32_Mem ACC32:$src, INDEX16:$idx, imm:$offset)>;
  def AddPat_i32_Reg : Pat<(i32 (add ACC32:$src, ACC32:$src2)),
                            (Add_i32_Reg ACC32:$src, ACC32:$src2)>;

  // G_SUB i32 → Sub_i32_*
  def SubPat_i32_Imm : Pat<(i32 (sub ACC32:$src, imm:$val)),
                            (Sub_i32_Imm ACC32:$src, imm:$val)>;
  def SubPat_i32_Idx_Imm : Pat<(i32 (sub ACC32:$src,
                                      (am_indexed_imm_offset INDEX16:$idx,
                                                             i16imm:$offset))),
                                (Sub_i32_Mem ACC32:$src, INDEX16:$idx, imm:$offset)>;
  def SubPat_i32_Reg : Pat<(i32 (sub ACC32:$src, ACC32:$src2)),
                            (Sub_i32_Reg ACC32:$src, ACC32:$src2)>;
}

// LEA-based i16 add/sub for INDEX registers is handled in
// MC6809InstructionSelector.cpp (hand-lowering required for GlobalISel
// because constants are in registers, not bare immediates).

//===----------------------------------------------------------------------===//
// i16 accumulate of a zero-extended byte from memory
//===----------------------------------------------------------------------===//

// `t += (u16)*p` / `t -= (u16)*p` with t in D: `addb <mem> ; adca #0`
// (`subb ; sbca #0`). The legalizer narrows the i16 add to a byte carry
// chain over EXTRACT_LO/HI + MERGE_LOHI, whose separate byte values keep
// t out of D; MC6809FoldLoadIntoConsumer refolds that chain, once the byte
// operand has become a memory read, into these. Only D and its imaginary
// stand-ins: the HD6309 has no ADCE/ADCF for the W halves.
class MC6809AddZextByteBase<dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  let mayLoad = 1;
  dag OutOperandList = (outs ADc:$dst);
  dag InOperandList = !con((ins ADc:$src), operand);
  let Constraints = "$dst = $src";
}

multiclass MC6809AddZextByte {
  def _Mem : MC6809AddZextByteBase<(ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
  // Static-stack sibling -- see MC6809Arithmetic's _Sym member.
  def _Sym : MC6809AddZextByteBase<(ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
  def _MemStep : MC6809ArithStepBase<ADc, [NZ, V, C]>;
}

defm AddZext8_i16 : MC6809AddZextByte;
defm SubZext8_i16 : MC6809AddZextByte;

//===----------------------------------------------------------------------===//
// Bitwise (AND/OR/XOR) Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809BitwiseBase<RegisterClass reg, dag operand> : MC6809LogicalInstr {
  let Defs = [NZ, V];
  dag OutOperandList = (outs reg:$dst);
  dag InOperandList = !con((ins reg:$src), operand);
  let Constraints = "$dst = $src";
}

// memReg defaults to reg; the byte instantiations narrow only the indexed/pull
// memory variants to ACC8_AB_SP (off the unencodable HD6309 E/F accumulators),
// leaving _Imm/_Reg on the full class.
multiclass MC6809Bitwise<ValueType vtype, RegisterClass reg, RegisterClass memReg = reg> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809BitwiseBase<reg, (ins !cast<Operand>(vtype#"imm"):$imm)>;
  }
  // Bug #196: AND/OR/XOR are mathematically commutative; the post-RA
  // expander (expandANDReg/expandORReg/expandXORReg in
  // MC6809InstrInfo.cpp) always picks op2 as the memory-resident
  // source, so swapping op1<->op2 cleanly flips which source becomes
  // accumulator-bound vs. memory-resident. This lets
  // TwoAddressInstructionPass commute when one operand is easier to
  // keep in the accumulator across uses than the other.
  let isCommutable = 1 in {
    def _Reg : MC6809BitwiseBase<reg, (ins reg:$src2)>;
  }
  // Not commutable: the two sources have different classes.
  if !eq(vtype, i16) then
    def _RegIdx : MC6809BitwiseBase<reg, (ins INDEX16:$src2)>;
  let mayLoad = true in {
    def _Mem : MC6809BitwiseBase<memReg, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // P3b: indirect-indexed (`op [n,r]`) -- see MC6809Arithmetic _MemIndirect.
    def _MemIndirect : MC6809BitwiseBase<memReg, (ins INDEX16:$idx, unknown:$offset)>;
    // Static-stack sibling — see MC6809Arithmetic's _Sym member.
    def _Sym : MC6809BitwiseBase<memReg, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    // The word form is HD6309-only (ANDD/ORD/EORD); formation checks.
    def _MemStep : MC6809ArithStepBase<!if(!eq(vtype, i8), ACC8_AB_SP, ADc), [NZ, V]>;
// (non-HD6309-only note retained: ACC8 already excludes
    // E/F there); narrowing it would mismatch the tied accumulator vreg.
  }
}

// G_AND / G_OR / G_XOR on i1 lowers to the i8 byte pseudos below.
// i1 values live in ACC8 with bit 0 carrying the boolean; the high
// 7 bits are already 0 on a well-formed i1, so AND[A|B] / OR[A|B] /
// EOR[A|B] act correctly on bit 0.
// Narrow only the byte _Mem/_MemIndirect/_Pull AND/OR/XOR accumulator to
// ACC8_AB_SP — the HD6309 E/F accumulators have no indexed/pull encoding.
defm AND_i8 : MC6809Bitwise<i8, ACC8, ACC8_AB_SP>;
defm OR_i8 : MC6809Bitwise<i8, ACC8, ACC8_AB_SP>;
defm XOR_i8 : MC6809Bitwise<i8, ACC8, ACC8_AB_SP>;
defm AND_i16 : MC6809Bitwise<i16, ACC16>;
defm OR_i16 : MC6809Bitwise<i16, ACC16>;
defm XOR_i16 : MC6809Bitwise<i16, ACC16>;

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete bitwise instructions (ANDA, ANDB, ORA, ORB, EORA, EORB, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---
// Bitwise patterns reuse MC6809ArithPat from the Arithmetic family above.

defm ANDPat_i8 : MC6809ArithPat<and, i8, ACC8, "AND">;
defm ORPat_i8 : MC6809ArithPat<or, i8, ACC8, "OR">;
defm XORPat_i8 : MC6809ArithPat<xor, i8, ACC8, "XOR">;
defm ANDPat_i16 : MC6809ArithPat<and, i16, ACC16, "AND", [IsHD6309]>;
defm ORPat_i16 : MC6809ArithPat<or, i16, ACC16, "OR", [IsHD6309]>;
defm XORPat_i16 : MC6809ArithPat<xor, i16, ACC16, "XOR", [IsHD6309]>;

//===----------------------------------------------------------------------===//
// Shift/Rotate Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809ShiftBase<RegisterClass reg> : MC6809LogicalInstr {
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs reg:$dst);
  dag InOperandList = (ins reg:$src, i8imm:$val);
  let Constraints = "$dst = $src";
}

multiclass MC6809Shift<RegisterClass reg> {
  def _Reg : MC6809ShiftBase<reg>;
}

defm LSL_i8 : MC6809Shift<ACC8_AB>;
defm LSL_i16 : MC6809Shift<ADc>;

defm ASR_i8 : MC6809Shift<ACC8_AB>;
defm ASR_i16 : MC6809Shift<ADc>;
defm LSR_i8 : MC6809Shift<ACC8_AB>;
defm LSR_i16 : MC6809Shift<ADc>;

// Rotate pseudos for carry-chain shifts (multi-byte shift-by-1) and for
// the 8-bit rotates, which the legalizer builds from these plus a
// carry-in.
// ROL: carry → bit 0, bit 7 → carry. Used for hi byte of left shift chain.
// ROR: carry → bit 7, bit 0 → carry. Used for lo byte of right shift chain.
//
// Both READ the carry flag: they are 9-bit rotates through CC.C, and the
// value rotated in comes from whatever last defined C — the previous byte
// of a chain, or a shift emitted solely to put the wanted bit into the
// carry (an 8-bit rotate right is LSR on a copy, then ROR). Declaring the
// use is what keeps that producer alive when its own byte result is dead,
// and what stops anything that clobbers C from being scheduled in between.
class MC6809RotateBase<RegisterClass reg> : MC6809ShiftBase<reg> {
  let Uses = [C];
}

multiclass MC6809Rotate<RegisterClass reg> {
  def _Reg : MC6809RotateBase<reg>;
}

defm ROL_i8 : MC6809Rotate<ACC8_AB>;
defm ROR_i8 : MC6809Rotate<ACC8_AB>;
// A word rotated through the carry, for the words of a long or a long long
// shifted by one bit: `rolb ; rola` and `rora ; rorb`, ROLD and RORD on the
// 6309.
defm ROL_i16 : MC6809Rotate<ADc>;
defm ROR_i16 : MC6809Rotate<ADc>;

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete shift instructions (ASLA, ASLB, ASRA, ASRB, LSLA, LSLB, LSRA, LSRB, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

multiclass MC6809ShiftPat<SDNode node, ValueType vtype, RegisterClass reg, string inst> {
  def _Reg : Pat<(vtype (node reg:$src, (i8 imm:$val))), (!cast<Instruction>(inst#"_"#vtype#"_Reg") reg:$src, imm:$val)>;
}

defm LSL_Pat_i8 : MC6809ShiftPat<shl, i8, ACC8_AB, "LSL">;
defm LSL_Pat_i16 : MC6809ShiftPat<shl, i16, ADc, "LSL">;

defm ASR_Pat_i8 : MC6809ShiftPat<sra, i8, ACC8_AB, "ASR">;
defm ASR_Pat_i16 : MC6809ShiftPat<sra, i16, ADc, "ASR">;
defm LSR_Pat_i8 : MC6809ShiftPat<srl, i8, ACC8_AB, "LSR">;
defm LSR_Pat_i16 : MC6809ShiftPat<srl, i16, ADc, "LSR">;

//===----------------------------------------------------------------------===//
// Compare Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809CompareBase<RegisterClass reg, dag operand> : MC6809LogicalInstr {
  // Bug #186 follow-up Phase 2b NOTE (2026-04-28): the CC.C clobber on
  // CMP/CMPB/CMPD/etc. is INTENTIONALLY NOT declared via `let Defs`
  // here, because the explicit `outs CCond:$dst` already represents
  // the new value of CC. Declaring Defs=[NZ,V,C] on top double-counts:
  // regalloc tries to allocate the CCond vreg to $cc and trips on
  // the now-imaginary implicit-def of the same physregs at the same
  // MI ("Some interferences are not with virtual registers" → "ran
  // out of registers" at -O1+). The CCond output IS the honest
  // declaration of CC clobber for these forms.
  //
  // The fused compare-branch / test-branch forms (CompareBranchBase,
  // TestBranchBase) DO have explicit Defs=[NZ,V,C] — they have no
  // CCond output, so the Defs are the only way to declare the CMP
  // clobber. See those classes.
  dag OutOperandList = (outs CCond:$dst);
  dag InOperandList = !con((ins i8imm:$cc, reg:$src), operand);
  let isCompare = true;
}

// reg is the class of the single compared operand of the memory/immediate
// forms; regreg is the class used for BOTH operands of the two-operand _Reg
// form. They differ for i8 so the single-operand forms can exclude the RC
// direct-page bytes (ACC8_CMP) — keeping a compared value out of an RC slot —
// while _Reg stays on the full ACC8, since narrowing its second operand out
// of RC has no such payoff and would reject a value legitimately in ACC8.
class MC6809CompareStepBase<RegisterClass reg> : MC6809LogicalInstr {
  let mayLoad = true;
  dag OutOperandList = (outs CCond:$dst, INDEX16:$ptr_out);
  dag InOperandList = (ins i8imm:$cc, reg:$src, INDEX16:$ptr_in, i8imm:$step);
  let Constraints = "$ptr_out = $ptr_in";
}

multiclass MC6809Compare<ValueType vtype, RegisterClass reg,
                         RegisterClass regreg = reg> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809CompareBase<reg, (ins !cast<Operand>(vtype#"imm"):$imm)>;
  }
  def _Reg : MC6809CompareBase<regreg, (ins regreg:$src2)>;
  // Second compared operand in an index register (see the arithmetic _RegIdx).
  if !eq(vtype, i16) then
    def _RegIdx : MC6809CompareBase<regreg, (ins INDEX16:$src2)>;
  let mayLoad = true in {
    def _Mem : MC6809CompareBase<reg, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // P3b: indirect-indexed compare (`cmp [n,r]`) -- expanded to the indirect-
    // sibling opcode via indirectSiblingOf in expandCompareIdx.
    def _MemIndirect : MC6809CompareBase<reg, (ins INDEX16:$idx, unknown:$offset)>;
    // Static-stack sibling — see MC6809Arithmetic's _Sym member.
    def _Sym : MC6809CompareBase<reg, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
    // Compare against `,r+` / `,-r` (and the 2-byte forms): the pointer
    // steps by the access size, after the access for a positive $step and
    // before it for a negative one (a walking compare, `cmpb ,x+`). Formed
    // pre-RA from a _Mem compare at offset 0 and the pointer's step
    // (MC6809FoldLoadIntoConsumer).
    def _MemStep : MC6809CompareStepBase<reg>;
  }
}


defm Compare_i8 : MC6809Compare<i8, ACC8_CMP, ACC8>;
defm Compare_i16 : MC6809Compare<i16, ACC16>;
defm Compare_ptr: MC6809Compare<i16, INDEX16>;

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete compare instructions (CMPA, CMPB, CMPD, CMPX, CMPY, CMPU, CMPS, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

// Bug #311 Phase 1 step 1.3 WIP (2026-05-20): pattern result reshaped
// to (i8 (anyext (i1 (setcc ...)))) so ConditionalImm's new ACC8 dst
// types cleanly.  Drops the standalone `(i1 (setcc ...))` shape — the
// selector C++ arm (step 1.3 follow-up, not yet landed) handles that
// shape for -O0 direct G_ICMP s1.  See plan
// ~/.claude/plans/jiggly-orbiting-grove.md Phase 1 step 1.3.
multiclass MC6809SetIfCondPat<CondCode CC, int cc, ValueType vtype, RegisterClass reg> {
  def _i8_Imm : Pat<(i8 (anyext (i1 (setcc reg:$src, imm:$val, CC)))), (ConditionalImm cc, (!cast<Instruction>("Compare_"#vtype#"_Imm") cc, reg:$src, imm:$val), 1, 0)>;
  def _i8_Idx_Imm : Pat<(i8 (anyext (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Compare_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, imm:$offset), 1, 0)>;
  def _i8_Unmerge_Idx_Imm : Pat<(i8 (anyext (i1 (setcc reg:$src, (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Compare_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, imm:$offset), 1, 0)>;
  def _i8_Idx_Reg8 : Pat<(i8 (anyext (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Compare_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, ACC8:$offset), 1, 0)>;
  def _i8_Idx_Reg16 : Pat<(i8 (anyext (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Compare_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, ACC16:$offset), 1, 0)>;
  // No reg-reg pattern: selectImpl runs BEFORE the C++ G_ICMP handling, and
  // a tablegen reg-reg pattern would swallow every compare -- including the
  // constant-RHS shapes whose G_CONSTANT hides behind a register-bank COPY
  // that the `imm` matcher cannot see through. The C++ path emits
  // Compare_*_Imm / _Mem / _Reg with the right priority on both CPUs
  // (expandCompareReg provides the plain-6809 reg-reg fallback).
}

multiclass MC6809SetIfCompCondPat<CondCode CC, int ccode> {
  defm _i8 : MC6809SetIfCondPat<CC, ccode, i8, ACC8>;
  defm _i16 : MC6809SetIfCondPat<CC, ccode, i16, ACC16>;
  defm _ptr : MC6809SetIfCondPat<CC, ccode, i16, INDEX16>;
}

defm SetIfCompPat_HI : MC6809SetIfCompCondPat<SETUGT, 2>;
defm SetIfCompPat_HS : MC6809SetIfCompCondPat<SETUGE, 4>;
defm SetIfCompPat_LS : MC6809SetIfCompCondPat<SETULE, 3>;
defm SetIfCompPat_LO : MC6809SetIfCompCondPat<SETULT, 5>;
defm SetIfCompPat_GT : MC6809SetIfCompCondPat<SETGT, 14>;
defm SetIfCompPat_GE : MC6809SetIfCompCondPat<SETGE, 12>;
defm SetIfCompPat_LE : MC6809SetIfCompCondPat<SETLE, 15>;
defm SetIfCompPat_LT : MC6809SetIfCompCondPat<SETLT, 13>;
defm SetIfCompPat_EQ : MC6809SetIfCompCondPat<SETEQ, 7>;
defm SetIfCompPat_NE : MC6809SetIfCompCondPat<SETNE, 6>;

//===----------------------------------------------------------------------===//
// Test Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809TestBase<dag operand> : MC6809LogicalInstr {
  // CCond output represents CC clobber — see MC6809CompareBase note.
  dag OutOperandList = (outs CCond:$dst);
  dag InOperandList = !con((ins i8imm:$cc), operand);
  let isCompare = true;
}

multiclass MC6809Test<RegisterClass reg, list<Register> MemDefs = []> {
  def _Reg : MC6809TestBase<(ins reg:$src)>;
  let mayLoad = true, Defs = MemDefs in {
    def _Mem : MC6809TestBase<(ins INDEX16:$idx, unknown:$offset)>;
  }
}

defm Test_i8 : MC6809Test<ACC8>;

// A byte stepped by one where it lives in a stack slot: `inc n,s` or
// `dec n,s`. Made only by the spiller's fold of an Add_i8_Imm of +1 or -1
// whose value is spilled, so that a byte loop counter kept in memory needs
// no accumulator to be stepped (and leaves D to a 16-bit value the loop
// works on). INC and DEC set N, Z and V and leave C alone.
let mayLoad = true, mayStore = true, Defs = [NZ, V] in
def Step_i8_Mem : MC6809LogicalInstr {
  let InOperandList = (ins INDEX16:$idx, unknown:$offset, i8imm:$step);
}
let Predicates = [IsHD6309] in {
  // Test_i16_Mem expansion (see MC6809InstrInfo.cpp:expandTestMem) uses LDD,
  // since no TST-memory-16 exists on MC6809 or HD6309. AD is clobbered.
  defm Test_i16 : MC6809Test<ACC16, [AD]>;
}

// --- Fused compare-and-branch pseudos (bug #42 fix) ---
// These combine a compare/test with a conditional branch into a single
// instruction so the register allocator cannot insert spill reloads between
// them (which would clobber the CC flags on the 6809, where all loads set NZV).
// CC is internal — not exposed as an output register.
// Expanded post-RA into separate Compare/Test + ConditionalBranchRelative.

class MC6809TestBranchBase<dag operand> : MC6809LogicalInstr {
  // Bug #186 follow-up Phase 2b (2026-04-28): honest CC.C clobber.
  // The TST at the front of the fused test-branch writes
  // CC.{N,Z,V,C}. See MC6809CompareBase for the rationale.
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs);
  dag InOperandList = !con((ins condcode:$cc), operand, (ins label:$tgt));
  let isBranch = true;
  let isTerminator = true;
}

multiclass MC6809TestBranch<RegisterClass reg, list<Register> MemDefs = []> {
  def _Reg : MC6809TestBranchBase<(ins reg:$src)>;
  // The flags the TST (or LDD) sets -- N, Z and V; both leave C alone --
  // and whatever else the memory form clobbers.
  let mayLoad = true, Defs = !listconcat([NZ, V], MemDefs) in {
    def _Mem : MC6809TestBranchBase<(ins INDEX16:$idx, unknown:$offset)>;
  }
}

defm TestBranch_i8 : MC6809TestBranch<ACC8>;
// TestBranch_i16_Mem splits (post-RA) into Test_i16_Mem + LBxx, and
// Test_i16_Mem expands to LDD on both MC6809 and HD6309 — hence AD clobber.
defm TestBranch_i16 : MC6809TestBranch<ACC16, [AD]>;

class MC6809CompareBranchBase<RegisterClass reg, dag operand> : MC6809LogicalInstr {
  // Bug #186 follow-up Phase 2b (2026-04-28): honest CC.C clobber.
  // The CMP at the front of the fused compare-branch writes
  // CC.{N,Z,V,C}. See MC6809CompareBase for the rationale.
  let Defs = [NZ, V, C];
  dag OutOperandList = (outs);
  dag InOperandList = !con((ins condcode:$cc, reg:$src), operand, (ins label:$tgt));
  let isBranch = true;
  let isTerminator = true;
}

// See MC6809Compare above for the reg / regreg split rationale.
multiclass MC6809CompareBranch<ValueType vtype, RegisterClass reg,
                               RegisterClass regreg = reg> {
  def _Imm : MC6809CompareBranchBase<reg, (ins !cast<Operand>(vtype#"imm"):$imm)>;
  def _Reg : MC6809CompareBranchBase<regreg, (ins regreg:$src2)>;
  if !eq(vtype, i16) then
    def _RegIdx : MC6809CompareBranchBase<regreg, (ins INDEX16:$src2)>;
  let mayLoad = true in {
    def _Mem : MC6809CompareBranchBase<reg, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<NAME, "Mem">;
    // P3b: indirect-indexed fused compare-branch (`cmp [n,r]; b<cc>`).
    def _MemIndirect : MC6809CompareBranchBase<reg, (ins INDEX16:$idx, unknown:$offset)>;
    // Static-stack sibling — see MC6809Arithmetic's _Sym member.
    def _Sym : MC6809CompareBranchBase<reg, (ins unknown:$sym)>, StaticStackForm<NAME, "Sym">;
  }
}


defm CompareBranch_i8 : MC6809CompareBranch<i8, ACC8_CMP, ACC8>;
defm CompareBranch_i16 : MC6809CompareBranch<i16, ACC16>;
// Bug #359: index-domain fused compare-branch against an immediate. Selected
// (via selectImpl) for a pointer compared against a constant once
// RegisterBankInfo banks the operand INDEX, so it realises CMPX/CMPY/CMPU
// #imm (including #0 for a null test) instead of moving into D. Only the
// immediate form: register/memory pointer compares are rare and the _Reg /
// _Pull forms have no Push_ptr / index reg-reg compare on base MC6809.
def CompareBranch_ptr_Imm : MC6809CompareBranchBase<INDEX16, (ins i16imm:$imm)>;
// Index-domain fused compare-branch of two pointers. Keeps both pointers in
// index registers so the compare is HD6309 CMPR X,Y (copy-free) or, on base
// 6809, PSHS one + CMPX ,S++ — either way avoiding the bank-cross transfer to
// D that an accumulator-bank reg-reg compare of two pointers would force.
def CompareBranch_ptr_Reg : MC6809CompareBranchBase<INDEX16, (ins INDEX16:$src2)>;
// Index-domain fused compare-branch of a pointer against a memory operand.
// foldMemoryOperandImpl folds a spilled CompareBranch_ptr_Reg operand into this
// form (CMPX/CMPY off,r vs the spill slot) so the compare needs only one index
// register — avoiding the two-index-register pressure of CMPR that otherwise
// reloads both spilled operands through the single IY staging register.
let mayLoad = true in
def CompareBranch_ptr_Mem : MC6809CompareBranchBase<INDEX16, (ins INDEX16:$idx, unknown:$offset)>, StaticStackForm<"CompareBranch_ptr", "Mem">;
// Static-stack sibling — see MC6809Arithmetic's _Sym member.
let mayLoad = true in
def CompareBranch_ptr_Sym : MC6809CompareBranchBase<INDEX16, (ins unknown:$sym)>, StaticStackForm<"CompareBranch_ptr", "Sym">;

// Bug #301 Phase D step 3.1 (2026-05-16 night): native HD6309 i32
// compare-and-branch fused pseudo.  Single MachineInstr covering
// SUBW #low16 + SBCD #high16 + LB<cc> $tgt.  Mirrors the
// MC6809CompareBranchBase shape for i16, just at i32 width.
//
// Why a SINGLE fused MI?  The reverted Phase D step 3 attempt
// (Compare_i32_Imm + ConditionalImm + ConditionalLongBranchRelative)
// triggered Bug A: the CCond vreg has no use after post-RA expansion
// (LBlbc reads physregs, not vregs), so DCE/regalloc deleted
// Compare_i32_Imm as dead — and the resulting LBlbc reads undef
// $n/$z/$v/$c flags.  A single fused pseudo with isTerminator=true
// cannot be DCE'd as dead, and its post-RA expansion emits the SUBW,
// SBCD, and LBlbc adjacent (no scheduler can wedge a flag-clobber
// between them).
//
// Only the _Imm form lands in step 3.1.  _Reg / _Mem / _Pull follow
// in steps 5+6.
let Predicates = [IsHD6309] in {
  // Bug #321 (2026-05-22): override base's Defs=[NZ,V,C] with the
  // wider [NZ,V,C,AQ] to capture the expansion's clobbers.  The
  // post-RA expansion of this terminator emits SUBW + SBCD,
  // writing AW and AD individually.  Without
  // AQ in Defs, regalloc could place an unrelated vreg in $aq
  // across this branch and the successor BBs would read the
  // clobbered value — the Bug #311 pattern.  AQ as super-reg
  // covers AD/AW/AA/AB/AE/AF.
  let Defs = [NZ, V, C, AQ] in
    def CompareBranch_i32_Imm
      : MC6809CompareBranchBase<ACC32, (ins i32imm:$imm)>;
}

// Bug #301 (2026-05-16): native HD6309 i32 compare-and-set fused
// pseudo.  Single MachineInstr covering SUBW #low16 + SBCD #high16
// + per-predicate branch-free CC bit extraction to a 0/1 byte in
// ACC8 $dst.  Mirrors the philosophy of X86's SETcc / AArch64's CSET
// / ARM's MOVCC — every use site re-executes the compare, no
// cross-BB CCond live range.
//
// Used when an i1 result of i32 G_ICMP (non-eq/ne, constant RHS) is
// materialized (not branched/selected).  The CompareBranch_i32_Imm
// fused-branch path above is preferred when available; this is the
// fallback for G_STORE i1, G_TRUNC i1→byte, G_AND/OR/XOR i1,
// G_ZEXT/SEXT i1→wider chains, or any other shape where the i1
// value itself is consumed.
//
// Single fused MI like CompareBranch_i32_Imm — same DCE-immunity
// properties (isCompare=true, can't be DCE'd as dead, SUBW+SBCD+
// extraction emitted contiguously).
let Predicates = [IsHD6309] in {
  def CompareSet_i8_i32_Imm : MC6809Pseudo {
    let isCompare = true;
    dag OutOperandList = (outs ACC8:$dst);
    dag InOperandList  = (ins condcode:$cc, ACC32:$src, i32imm:$imm);
    // Bug #321 (2026-05-22): same AQ clobber as CompareBranch_i32_Imm
    // / EqZero_i32 / SignTest_i32.  Expansion LDQs for spill src,
    // SUBW+SBCD writes AW+AD, then TFR/ANDA/LSRA writes AA — all of
    // these are sub-regs of AQ.  Without AQ in Defs, regalloc could
    // leave an unrelated value live in $aq across this pseudo.
    let Defs = [NZ, V, C, AA, AW];
  }
}

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete test instructions (TSTA, TSTB, TSTD, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

// Bug #311 Phase 1 step 1.3 WIP (2026-05-20): see SetIfCondPat above.
multiclass MC6809TestPat<CondCode CC, int cc, ValueType vtype, RegisterClass reg> {
  def _Reg : Pat<(i8 (anyext (i1 (setcc (vtype 0), reg:$src, CC)))), (ConditionalImm cc, (!cast<Instruction>("Test_"#vtype#"_Reg") cc, reg:$src), 1, 0)>;
  def _Idx_Imm : Pat<(i8 (anyext (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Test_"#vtype#"_Mem") cc, INDEX16:$idx, i16imm:$offset), 1, 0)>;
  def _Unmerge_Idx_Imm : Pat<(i8 (anyext (i1 (setcc (vtype 0), (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Test_"#vtype#"_Mem") cc, INDEX16:$idx, i16imm:$offset), 1, 0)>;
  def _Idx_Reg8 : Pat<(i8 (anyext (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Test_"#vtype#"_Mem") cc, INDEX16:$idx, ACC8:$offset), 1, 0)>;
  def _Idx_Reg16 : Pat<(i8 (anyext (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), CC)))), (ConditionalImm cc, (!cast<Instruction>("Test_"#vtype#"_Mem") cc, INDEX16:$idx, ACC16:$offset), 1, 0)>;
}

multiclass MC6809TestCondPat<CondCode CC, int ccode> {
  defm _i8 : MC6809TestPat<CC, ccode, i8, ACC8>;
  let Predicates = [IsHD6309] in {
    defm _i16 : MC6809TestPat<CC, ccode, i16, ACC16>;
  }
}

// These patterns match `0 CC x` (zero on the LHS — the form -O0 code reaches
// selection with; only the -O1+ combiner canonicalises the constant to the
// RHS), so the emitted condition must be the SWAPPED code: `0 <u x` is
// `x != 0`, `0 >s x` is `x <s 0`, and so on. The condition must also be one
// a TEST can evaluate — the expansion is a load/TST that sets N and Z,
// clears V and leaves C stale, so the C-consuming codes (HI/HS/LO/LS) are
// out: the unsigned orders either collapse to EQ/NE or are vacuously
// true/false (`0 >u x` and `0 <=u x` get no pattern at all). The signed
// codes work because V=0 makes GT/GE/LT/LE degenerate to plain N/Z forms.
// Passing the UNSWAPPED code here produced an undefined-C branch
// (LBlbc_OnlyC after a plain load) for the unsigned orders and a silently
// reversed branch for the signed ones.
defm TestPat_HS : MC6809TestCondPat<SETUGE, 7>;  // 0 >=u x  <=>  x == 0
defm TestPat_LO : MC6809TestCondPat<SETULT, 6>;  // 0 <u x   <=>  x != 0
defm TestPat_GT : MC6809TestCondPat<SETGT, 13>;  // 0 >s x   <=>  x <s 0
defm TestPat_GE : MC6809TestCondPat<SETGE, 15>;  // 0 >=s x  <=>  x <=s 0
defm TestPat_LE : MC6809TestCondPat<SETLE, 12>;  // 0 <=s x  <=>  x >=s 0
defm TestPat_LT : MC6809TestCondPat<SETLT, 14>;  // 0 <s x   <=>  x >s 0
defm TestPat_EQ : MC6809TestCondPat<SETEQ, 7>;   // symmetric
defm TestPat_NE : MC6809TestCondPat<SETNE, 6>;   // symmetric

//===----------------------------------------------------------------------===//
// BitTest Family
//===----------------------------------------------------------------------===//

// --- Pseudo-instructions (register-agnostic, GlobalISel) ---

class MC6809BitTestBase<RegisterClass reg, dag operand> : MC6809LogicalInstr {
  // CCond output represents CC clobber — see MC6809CompareBase note.
  dag OutOperandList = (outs CCond:$dst);
  dag InOperandList = !con((ins i8imm:$cc, reg:$src), operand);
  let isCompare = true;
}

multiclass MC6809BitTest<ValueType vtype, RegisterClass reg> {
  let isAsCheapAsAMove = true in {
    def _Imm : MC6809BitTestBase<reg, (ins !cast<Operand>(vtype#"imm"):$imm)>;
  }
  def _Reg : MC6809BitTestBase<reg, (ins reg:$src2)>;
  let mayLoad = true in {
    def _Mem : MC6809BitTestBase<reg, (ins INDEX16:$idx, unknown:$offset)>;
  }
}

defm BitTest_i8 : MC6809BitTest<i8, ACC8_AB>;
let Predicates = [IsHD6309] in {
  // Was ACC16_D (1-register = {AD}) before the Layer-2 regalloc experiment
  // (bug #118). See `project_regalloc_two_layer_bottleneck.md`: the real
  // D-specific constraint is handled by the post-RA expansion routing
  // through AD, not by pinning the operand class. Using ACC16 here lets
  // the regalloc pick any 16-bit imaginary register and relieves the
  // coalescer's tightening to a 1-register intersection.
  defm BitTest_i16 : MC6809BitTest<i16, ACC16>;
}

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete bit-test instructions (BITA, BITB, BITD, etc.)
// are defined in MC6809InstrInfo.td.

// --- Patterns (connect LLVM IR to pseudo-instructions) ---

//===----------------------------------------------------------------------===//
// Multiply Family
//===----------------------------------------------------------------------===//

// --- 8-bit multiply pseudo-instruction ---
// The 6809 MUL instruction multiplies A by B into D. MUL_D names no operand:
// the selector copies the two factors into $ab and $aa before it and the
// product out of $ad (or one of its bytes) after it. With the registers
// fixed on the instruction, the allocator is free to keep the factors and
// the product in the accumulator, which is where MUL wants them. (An
// earlier form took and gave a tied ADc operand and declared A, B and D
// clobbered as well; a result can never be given a register its own
// instruction clobbers, so every product went by way of a direct-page
// register.)

class MC6809MultiplyD : MC6809LogicalInstr {
  // The same registers as MULx, so the expansion only changes the opcode.
  let Uses = [AA, AB];
  let Defs = [Z, C, AA, AB, AD];
}

def MUL_D : MC6809MultiplyD;

// The 6309's MULD by a constant, in the same style: the selector copies the
// factor into $ad before it and the low half of the product out of $aw
// after it. MULD writes all of Q and clears V and C. The expansion only
// changes the opcode, to MULDi16, whose registers these are.
def MULD_Imm : MC6809LogicalInstr {
  dag InOperandList = (ins i16imm:$val);
  let Uses = [AD];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, AE, AF, AW, AQ];
  let Predicates = [IsHD6309];
}

// The 6309's DIVQ by a constant: Q (D:W) divided by the constant, the
// quotient left in W and the remainder in D. The selector copies the
// dividend's halves into D and W and the results out of them.
def DIVQ_Imm : MC6809LogicalInstr {
  dag InOperandList = (ins i16imm:$val);
  let Uses = [AD, AW];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, AE, AF, AW, AQ];
  let Predicates = [IsHD6309];
}

// The signed 16-bit dividend in W, sign extended into Q and divided: SEXW
// and DIVQ. One instruction until after register allocation, so that
// between the copy to W and the divide there is nothing that has to be
// given a register, and nothing for the scheduler to part them with.
def SDIVQ_Imm : MC6809LogicalInstr {
  dag InOperandList = (ins i16imm:$val);
  let Uses = [AW];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, AE, AF, AW, AQ];
  let Predicates = [IsHD6309];
}

// And by a variable: MULD reads its second factor only from memory, so it
// is kept in a direct-page register (`muld <__rs0`). The allocator puts it
// there, with a copy if it was elsewhere.
def MULD_DP : MC6809LogicalInstr {
  dag InOperandList = (ins Imag16:$factor);
  let Uses = [AD];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, AE, AF, AW, AQ];
  let Predicates = [IsHD6309];
}

// The same with the second factor read where it is in memory (`muld 2,s`):
// a loaded factor folded in (MC6809FoldLoadIntoConsumer), or a spilled one
// read from its slot, instead of staged through a direct-page register.
let mayLoad = 1 in
def MULD_Mem : MC6809LogicalInstr {
  dag InOperandList = (ins INDEX16:$idx, unknown:$offset);
  let Uses = [AD];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, AE, AF, AW, AQ];
  let Predicates = [IsHD6309];
}

// The 6809's 16-bit multiply of two variables, where the function is not
// optimised for size: the first factor in D, the second in a direct-page
// register, the low half of the product left in D. It expands to three
// byte MULs round two bytes on the stack, pushed and popped within it.
def MUL16_DP : MC6809LogicalInstr {
  dag InOperandList = (ins Imag16:$factor);
  let Uses = [AD, SS];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, SS];
}

// And by a constant the shifts and adds do not take (`n * 100`): its bytes
// are immediates, and a zero high byte needs no product.
def MUL16_Imm : MC6809LogicalInstr {
  dag InOperandList = (ins i16imm:$val);
  let Uses = [AD, SS];
  let Defs = [NZ, N, Z, V, C, AA, AB, AD, SS];
}

// --- Concrete instructions (register-specific, assembler/disassembler) ---
// Concrete multiply instructions (MUL, MULD, etc.)
// are defined in MC6809InstrInfo.td.

//===----------------------------------------------------------------------===//
// Fused Compare/Branch Patterns
//===----------------------------------------------------------------------===//

multiclass MC6809CompBraPat<CondCode CC, int cc, ValueType vtype, RegisterClass reg, bit IsIndex = 0> {
  if !eq(IsIndex, 0) then {
    def _Imm : Pat<(brcond (i1 (setcc reg:$src, imm:$val, CC)), bb:$tgt), (!cast<Instruction>("CompareBranch_"#vtype#"_Imm") cc, reg:$src, imm:$val, bb:$tgt)>;
    def _Idx_Imm : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (!cast<Instruction>("CompareBranch_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, i16imm:$offset, bb:$tgt)>;
    def _Unmerge_Idx_Imm : Pat<(brcond (i1 (setcc reg:$src, (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (!cast<Instruction>("CompareBranch_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, imm:$offset, bb:$tgt)>;
    def _Idx_Reg8 : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), CC)), bb:$tgt), (!cast<Instruction>("CompareBranch_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, ACC8:$offset, bb:$tgt)>;
    def _Idx_Reg16 : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), CC)), bb:$tgt), (!cast<Instruction>("CompareBranch_"#vtype#"_Mem") cc, reg:$src, INDEX16:$idx, ACC16:$offset, bb:$tgt)>;
    // No reg-reg pattern -- same reason as MC6809SetIfCondPat above: the
    // C++ G_BRCOND handling (which runs after selectImpl fails) owns the
    // imm/mem/reg-reg priority for fused compare-branches on both CPUs.
  } else {
    // Index/pointer compare-branch. Prefer folding a memory operand into the
    // compare's own addressing mode (CMPX/CMPY off,r) — set up here at ISel so
    // that operand never needs its own index register, keeping later register
    // pressure low. Only when BOTH operands are live registers does it become
    // CompareBranch_ptr_Reg (CMPR X,Y on HD6309, PSHS one + CMPX ,s++ on base
    // 6809 via expandCompareReg) — one form for both CPUs, no _Pull.
    def _Idx_Imm : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (CompareBranch_ptr_Mem cc, reg:$src, INDEX16:$idx, i16imm:$offset, bb:$tgt)>;
    def _Unmerge_Idx_Imm : Pat<(brcond (i1 (setcc reg:$src, (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (CompareBranch_ptr_Mem cc, reg:$src, INDEX16:$idx, imm:$offset, bb:$tgt)>;
    def _Idx_Reg8 : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), CC)), bb:$tgt), (CompareBranch_ptr_Mem cc, reg:$src, INDEX16:$idx, ACC8:$offset, bb:$tgt)>;
    def _Idx_Reg16 : Pat<(brcond (i1 (setcc reg:$src, (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), CC)), bb:$tgt), (CompareBranch_ptr_Mem cc, reg:$src, INDEX16:$idx, ACC16:$offset, bb:$tgt)>;
    def _Reg : Pat<(brcond (i1 (setcc reg:$src, reg:$src2, CC)), bb:$tgt),
                   (CompareBranch_ptr_Reg cc, reg:$src, reg:$src2, bb:$tgt)>;
  }
}

multiclass MC6809CompBraCondPat<CondCode CC, int ccode> {
  defm _i8 : MC6809CompBraPat<CC, ccode, i8, ACC8>;
  defm _i16 : MC6809CompBraPat<CC, ccode, i16, ACC16>;
  // Bug #359: index-domain pointer compare-branch, immediate RHS only.  Once
  // RegisterBankInfo banks the pointer operand INDEX, the _i16 (ACC16) pattern
  // can't match it, so this fires instead and realises CMPX/CMPY #imm.
  // Written directly rather than via MC6809CompBraPat because that multiclass
  // uses vtype for both the value type and the instruction-name suffix and so
  // can't express an i16-typed operand with a ptr-named instruction.
  def _ptr_Imm : Pat<(brcond (i1 (setcc INDEX16:$src, imm:$val, CC)), bb:$tgt),
                     (CompareBranch_ptr_Imm ccode, INDEX16:$src, imm:$val, bb:$tgt)>;
  // Index-domain pointer compare-branch, register RHS: keeps both pointers in
  // the index bank instead of bank-crossing into D. IsIndex=1 selects the
  // CompareBranch_ptr_Reg form (vtype is unused in that path).
  defm _ptr : MC6809CompBraPat<CC, ccode, i16, INDEX16, /*IsIndex=*/1>;
}

defm CompBraPat_HI : MC6809CompBraCondPat<SETUGT, 2>;
defm CompBraPat_HS : MC6809CompBraCondPat<SETUGE, 4>;
defm CompBraPat_LS : MC6809CompBraCondPat<SETULE, 3>;
defm CompBraPat_LO : MC6809CompBraCondPat<SETULT, 5>;
defm CompBraPat_GT : MC6809CompBraCondPat<SETGT, 14>;
defm CompBraPat_GE : MC6809CompBraCondPat<SETGE, 12>;
defm CompBraPat_LE : MC6809CompBraCondPat<SETLE, 15>;
defm CompBraPat_LT : MC6809CompBraCondPat<SETLT, 13>;
defm CompBraPat_EQ : MC6809CompBraCondPat<SETEQ, 7>;
defm CompBraPat_NE : MC6809CompBraCondPat<SETNE, 6>;

//===----------------------------------------------------------------------===//
// Fused Test/Branch Patterns
//===----------------------------------------------------------------------===//

// The _Reg form matches `x CC 0` (zero on the RHS) and the _Idx forms match
// `0 CC x` (zero on the LHS — the -O0 shape; the -O1+ combiner canonicalises
// the constant to the RHS). The two orientations need DIFFERENT condition
// codes, and both must be codes a TEST can evaluate (the expansion is a
// load/TST: N and Z valid, V=0, C stale) — see the MC6809TestPat comment.
// A `-1` sentinel drops the orientation whose zero comparison is vacuously
// true or false (e.g. `x <u 0`), leaving it to the generic compare path.
multiclass MC6809TestBraPat<CondCode CC, int ccReg, int ccZeroLhs, ValueType vtype, RegisterClass reg> {
  if !ne(ccReg, -1) then {
    def _Reg : Pat<(brcond (i1 (setcc reg:$src, (vtype 0), CC)), bb:$tgt), (!cast<Instruction>("TestBranch_"#vtype#"_Reg") ccReg, reg:$src, bb:$tgt)>;
  }
  if !ne(ccZeroLhs, -1) then {
    def _Idx_Imm : Pat<(brcond (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (!cast<Instruction>("TestBranch_"#vtype#"_Mem") ccZeroLhs, INDEX16:$idx, i16imm:$offset, bb:$tgt)>;
    def _Unmerge_Idx_Imm : Pat<(brcond (i1 (setcc (vtype 0), (am_unmerge_indexed_imm_offset INDEX16:$idx, i16imm:$offset), CC)), bb:$tgt), (!cast<Instruction>("TestBranch_"#vtype#"_Mem") ccZeroLhs, INDEX16:$idx, i16imm:$offset, bb:$tgt)>;
    def _Idx_Reg8 : Pat<(brcond (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, ACC8:$offset), CC)), bb:$tgt), (!cast<Instruction>("TestBranch_"#vtype#"_Mem") ccZeroLhs, INDEX16:$idx, ACC8:$offset, bb:$tgt)>;
    def _Idx_Reg16 : Pat<(brcond (i1 (setcc (vtype 0), (am_indexed_imm_offset INDEX16:$idx, ACC16:$offset), CC)), bb:$tgt), (!cast<Instruction>("TestBranch_"#vtype#"_Mem") ccZeroLhs, INDEX16:$idx, ACC16:$offset, bb:$tgt)>;
  }
}

multiclass MC6809TestBraCondPat<CondCode CC, int ccReg, int ccZeroLhs> {
  defm _i8 : MC6809TestBraPat<CC, ccReg, ccZeroLhs, i8, ACC8>;
  defm _i16 : MC6809TestBraPat<CC, ccReg, ccZeroLhs, i16, ACC16>;
}

//                                              x CC 0      0 CC x
defm TestBraPat_HI : MC6809TestBraCondPat<SETUGT,  6,  -1>; // x!=0 | false
defm TestBraPat_HS : MC6809TestBraCondPat<SETUGE, -1,   7>; // true | x==0
defm TestBraPat_LS : MC6809TestBraCondPat<SETULE,  7,  -1>; // x==0 | true
defm TestBraPat_LO : MC6809TestBraCondPat<SETULT, -1,   6>; // false| x!=0
defm TestBraPat_GT : MC6809TestBraCondPat<SETGT,  14,  13>;
defm TestBraPat_GE : MC6809TestBraCondPat<SETGE,  12,  15>;
defm TestBraPat_LE : MC6809TestBraCondPat<SETLE,  15,  12>;
defm TestBraPat_LT : MC6809TestBraCondPat<SETLT,  13,  14>;
defm TestBraPat_EQ : MC6809TestBraCondPat<SETEQ,   7,   7>;
defm TestBraPat_NE : MC6809TestBraCondPat<SETNE,   6,   6>;
