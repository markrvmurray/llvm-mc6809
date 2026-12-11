//===-- MC6809Combine.td - Describe MC6809 combiner -------*- tablegen -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===---------------------------------------------------------------------===//
//
// This file describes which combine operations are included in the MC6809
// combiner.
//
//===---------------------------------------------------------------------===//

def fold_global_offset_matchdata : GIDefMatchData<"std::pair<const MachineOperand*, int64_t>">;
def fold_global_offset : GICombineRule<
  (defs root:$root, fold_global_offset_matchdata:$matchinfo),
  (match (wip_match_opcode G_PTR_ADD):$root,
          [{ return matchFoldGlobalOffset(*${root}, ${matchinfo}); }]),
  (apply [{ applyFoldGlobalOffset(*${root}, ${matchinfo});}])>;

// The same for a direct-page pointer after legalization, which has turned
// its G_PTR_ADD into byte arithmetic: G_INTTOPTR (G_ADD (G_PTRTOINT @x), c).
def fold_global_offset_int : GICombineRule<
  (defs root:$root, fold_global_offset_matchdata:$matchinfo),
  (match (wip_match_opcode G_INTTOPTR):$root,
          [{ return matchFoldGlobalOffsetInt(*${root}, ${matchinfo}); }]),
  (apply [{ applyFoldGlobalOffset(*${root}, ${matchinfo});}])>;

def extract_low_bit_matchdata : GIDefMatchData<"MachineInstr*">;
def extract_low_bit : GICombineRule<
  (defs root:$root, extract_low_bit_matchdata:$matchinfo),
  (match (wip_match_opcode G_TRUNC, G_ICMP):$root,
          [{ return matchExtractLowBit(*${root}, ${matchinfo}); }]),
  (apply [{ applyExtractLowBit(*${root}, ${matchinfo});}])>;

def uaddo_1 : GICombineRule<
  (defs root:$root),
  (match (wip_match_opcode G_UADDO):$root,
          [{ return matchUAddO1(*${root}); }]),
  (apply [{ applyUAddO1(*${root});}])>;

def load_store_to_memcpy_matchdata : GIDefMatchData<"GLoad*">;
def load_store_to_memcpy : GICombineRule<
  (defs root:$root, load_store_to_memcpy_matchdata:$matchinfo),
  (match (wip_match_opcode G_STORE):$root,
          [{ return matchLoadStoreToMemcpy(*${root}, ${matchinfo}); }]),
  (apply [{ applyLoadStoreToMemcpy(*${root}, ${matchinfo});}])>;

def store_to_memset_matchdata : GIDefMatchData<"uint8_t">;
def store_to_memset : GICombineRule<
  (defs root:$root, store_to_memset_matchdata:$matchinfo),
  (match (wip_match_opcode G_STORE):$root,
          [{ return matchStoreToMemset(*${root}, ${matchinfo}); }]),
  (apply [{ applyStoreToMemset(*${root}, ${matchinfo});}])>;

def fold_adde : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_UADDE, G_SADDE):$root,
          [{ return matchFoldAddE(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

def fold_shift : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_SHLE, G_LSHRE):$root,
          [{ return matchFoldShift(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

def shift_unused_carry_in : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_SHLE, G_LSHRE):$root,
          [{ return matchShiftUnusedCarryIn(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFnNoErase(*${root}, ${matchinfo}); }])>;

// The generic extend_through_phis, less its case for loads. The rule moves an
// extension from after a phi to each of the phi's inputs, where it expects
// the extension to fold into them. A constant, a truncation and another
// extension do take it in. The generic rule counts a load as well, for the
// CPUs that have an extending load; this one has none, and the extension
// would be an instruction of its own after every load, inside a loop if the
// load is in one, where it was one instruction after the phi.
def extend_through_phis_where_folded : GICombineRule<
  (defs root:$root, extend_through_phis_matchdata:$matchinfo),
  (match (G_PHI $dst, GIVariadic<>:$srcs):$root,
          [{ return matchExtendThroughPhisWhereFolded(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyExtendThroughPhis(*${root}, ${matchinfo}); }])>;

// The generic rules that make `(p + c1) + c2` into `p + (c1 + c2)`, kept
// off the step of a pointer carried round a loop (see addsToLoopStep).
def mc6809_ptr_add_immed_chain : GICombineRule<
  (defs root:$d, ptr_add_immed_matchdata:$matchinfo),
  (match (G_PTR_ADD $dst, $base, $offset):$d,
         [{ return !addsToLoopStep(*${d}) && Helper.matchPtrAddImmedChain(*${d}, ${matchinfo}); }]),
  (apply [{ Helper.applyPtrAddImmedChain(*${d}, ${matchinfo}); }])>;

def mc6809_reassoc_ptradd : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (G_PTR_ADD $dst, $base, $offset):$root,
    [{ return !addsToLoopStep(*${root}) && Helper.matchReassocPtrAdd(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFnNoErase(*${root}, ${matchinfo}); }])>;

// Custom all_combines without hoist_logic_op_with_same_opcode_hands,
// which causes an infinite loop on MC6809 (bug #10): the transformation
// creates a pattern that re-matches the same rule.
def mc6809_all_combines : GICombineGroup<[integer_reassoc_combines,
    trivial_combines, vector_ops_combines, freeze_combines, cast_combines,
    insert_vec_elt_combines, extract_vec_elt_combines, combines_for_extload,
    combine_extracted_vector_load,
    undef_combines, identity_combines, extend_through_phis_where_folded,
    simplify_add_to_sub, /* hoist_logic_op_with_same_opcode_hands, */ shifts_too_big,
    mc6809_reassoc_ptradd, reassoc_comm_binops, mc6809_ptr_add_immed_chain, cmp_combines,
    shl_ashr_to_sext_inreg, neg_and_one_to_sext_inreg, sext_inreg_of_load,
    width_reduction_combines, select_combines,
    known_bits_simplifications, trunc_shift,
    not_cmp_fold, /* opt_brcond_by_inverting_cond, */
    // opt_brcond_by_inverting_cond rewrites `G_BRCOND %c, bb.T; G_BR
    // bb.F` into `G_BRCOND !%c, bb.F; G_BR bb.T` when bb.T is the
    // layout-successor — it's a branch-prediction optimisation. On
    // MC6809 there is no branch predictor, and the inversion introduces
    // a `G_TRUNC(G_XOR(G_ANYEXT %c, -1))` chain that breaks the
    // CompareBranch fusion paths in the selector's G_BRCOND case. Disabled per
    // bug #158.
    const_combines, xor_of_and_with_same_reg, ptr_add_with_zero,
    shift_immed_chain, shift_of_shifted_logic_chain, load_or_combine,
    div_rem_to_divrem, funnel_shift_combines, bitreverse_shift, commute_shift,
    form_bitfield_extract, constant_fold_binops, constant_fold_fma,
    constant_fold_cast_op, fabs_fneg_fold,
    mulh_combines, redundant_neg_operands,
    and_or_disjoint_mask, fma_combines, fold_binop_into_select,
    intrem_combines, intdiv_combines, fdiv_repeated_divison,
    sub_add_reg, select_to_minmax,
    fsub_to_fneg, commute_constant_to_rhs, match_ands, match_ors,
    simplify_neg_minmax, combine_concat_vector,
    sext_trunc, zext_trunc, prefer_sign_combines, shuffle_combines,
    combine_use_vector_truncate, merge_combines, overflow_combines,
    truncsat_combines, lshr_of_trunc_of_lshr, ctls_combines, add_shift,
    sub_one_from_sub]>;

def narrow_i16_eq_ne_icmp : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_ICMP):$root,
          [{ return matchNarrowI16EqNeICmp(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

// Bug #247: narrow `G_TRUNC s32 (G_MUL s64 X, K)` -> i32 mul when K < 2^32.
def narrow_mul_i64_trunc_to_i32 : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_TRUNC):$root,
          [{ return matchNarrowMulI64TruncToI32(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

// An address read from memory only to be put in D is read as an integer. A
// pointer is an index-register value: read as one, with X taken, it would go
// to U and be moved across, and U would be saved and restored for it.
def load_address_into_accumulator : GICombineRule<
  (defs root:$root),
  (match (wip_match_opcode G_PTRTOINT):$root,
          [{ return matchLoadAddressIntoAccumulator(*${root}); }]),
  (apply [{ applyLoadAddressIntoAccumulator(*${root}); }])>;

// A part of a value loaded only for that part is loaded by itself:
// `ldx 4,s` for the low word of a long, not `ldq 2,s ; tfr w,d ; tfr d,x`.
def load_part_of_value : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_TRUNC, G_UNMERGE_VALUES):$root,
          [{ return matchLoadPartOfValue(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

// On the 6309 a long is one register, Q, and its two words are taken out of
// it and put into it through D. A long read only to be shifted by one bit,
// a word at a time through the carry, is read a word at a time, and the
// result is written a word at a time: `ldd 4,s ; asld ; std 2,x` for the
// low word, with nothing passing through Q.
def load_words_of_long : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_UNMERGE_VALUES):$root,
          [{ return matchLoadWordsOfLong(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

def store_words_of_long : GICombineRule<
  (defs root:$root, build_fn_matchinfo:$matchinfo),
  (match (wip_match_opcode G_STORE):$root,
          [{ return matchStoreWordsOfLong(*${root}, ${matchinfo}); }]),
  (apply [{ Helper.applyBuildFn(*${root}, ${matchinfo}); }])>;

def MC6809Combiner : GICombiner<"MC6809CombinerImpl", [
    mc6809_all_combines,
    // Bug #333: narrow_i16_eq_ne_icmp removed. It rewrote `icmp eq/ne
    // i16, 0` into two byte compares + AND/OR, which is both worse than
    // the native 16-bit zero test (the Z flag already covers all 16
    // bits after a 16-bit load/op) AND miscompiles the inlined scanf
    // integer-accumulation loop under LTO (sscanf("18","%d") -> 8).
    // narrow_i16_eq_ne_icmp,
    narrow_mul_i64_trunc_to_i32,
    fold_global_offset,
    fold_global_offset_int,
    load_address_into_accumulator,
    load_part_of_value,
    load_words_of_long,
    store_words_of_long,
    // extract_low_bit,
    // uaddo_1,
    // load_store_to_memcpy,
    // store_to_memset,
    // fold_adde,
    // fold_shift,
    // shift_unused_carry_in
]>;
