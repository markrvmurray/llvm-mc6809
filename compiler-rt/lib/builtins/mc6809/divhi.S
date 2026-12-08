//===-- divhi.S - 16-bit division for MC6809 ---------------*- ASM -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// 16-bit signed and unsigned division and remainder.
//
// All routines: X = first arg, 2,S = second arg (after return addr).
// Returns: X = result. Clobbers: D. Preserves: Y, U (the 6809 path does not
// touch them).
//
// Algorithm: restoring division (shift-and-subtract) in one shared,
// unrolled core, .Ludivmod, at the end of the file.
//
// HD6309 (`__6309__`): the unsigned variants take a fast path when the
// divisor fits in the signed-DIVD-safe range. Long-division by an
// 8-bit divisor uses two DIVD instructions: ~50 cycles vs ~400 for the
// 16-iteration loop, ~8x speedup. Bug #161 Phase 3.
//
// DIVD semantics on HD6309: D ÷ src8 (both signed) → B = quotient,
// A = remainder; V flag set on overflow. The fast path constrains
// divisor ∈ [2, 127] so:
//   - the first DIVD with D = (0:dividend.hi) sees a non-negative
//     dividend (high bit of A clear) and the quotient never exceeds
//     127 (since 255/2 = 127, fits in i8 signed);
//   - the remainder ≤ divisor-1 ≤ 126 (high bit clear), so the
//     second DIVD with D = (remainder:dividend.lo) is also signed-safe.
// divisor=1 is handled separately (return X unchanged; quotient = a).
// divisor=0 falls through to the loop (undefined behavior; matches
// existing semantics).
//
//===----------------------------------------------------------------------===//

	.section .text,"ax",@progbits

// ============================================================
// __udivhi3 -- unsigned 16-bit division (returns quotient)
// ============================================================
	.globl	__udivhi3
	.type	__udivhi3,@function
	.cfi_sections .debug_frame
__udivhi3:
	.cfi_startproc
#ifdef __6309__
	// HD6309 fast path test — runs before any stack mutation, so
	// divisor (the 2nd arg) sits at S+2..3 and dividend is in X.
	ldd	2,s		// D = divisor (A=hi, B=lo)
	tsta			// divisor.hi == 0 ?
	bne	.Lud_slow	// no → loop path
	tstb
	beq	.Lud_slow	// divisor == 0 → loop (undefined-behavior match)
	bmi	.Lud_slow	// divisor.lo ≥ 128 → loop (signed-DIVD safety;
				//   must test before CMPB which would clobber N)
	cmpb	#1
	beq	.Lud_div_by_1	// divisor == 1 → quotient = dividend
	// divisor ∈ [2, 127], in B. X = dividend.
	pshs	y		// save callee-saved Y
	.cfi_adjust_cfa_offset 2
	.cfi_offset y, -4
	pshs	b		// push divisor8 at S+0
	.cfi_adjust_cfa_offset 1
	// S: 0=divisor8, 1..2=Y, 3..4=ret, 5..6=divisor16
	tfr	x,d		// D = dividend (A=hi, B=lo)
	pshs	b		// save dividend.lo at S+0
	.cfi_adjust_cfa_offset 1
	// S: 0=dividend.lo, 1=divisor8, 2..3=Y, 4..5=ret, 6..7=divisor16
	tfr	a,b		// B = dividend.hi
	clra			// A = 0 → D = (0 : dividend.hi), unsigned 0..255
	divd	1,s		// D / divisor8 → B=q_hi, A=remainder ∈ [0,126]
	pshs	b		// save q_hi at S+0
	.cfi_adjust_cfa_offset 1
	// S: 0=q_hi, 1=dividend.lo, 2=divisor8, 3..4=Y, 5..6=ret, 7..8=divisor16
	ldb	1,s		// B = dividend.lo (A still has remainder, hi-bit clear)
	divd	2,s		// D / divisor8 → B=q_lo, A=final remainder
	lda	,s		// A = q_hi (overwriting remainder)
	tfr	d,x		// X = quotient (A:B = q_hi:q_lo)
	leas	3,s		// pop q_hi, dividend.lo, divisor8
	.cfi_adjust_cfa_offset -3
	puls	y
	.cfi_adjust_cfa_offset -2
	.cfi_restore y
	rts

.Lud_div_by_1:
	rts			// X already = dividend = quotient

.Lud_slow:
#endif
	ldd	2,s		// [divisor][dividend] for the core
	pshs	d
	.cfi_adjust_cfa_offset 2
	pshs	x
	.cfi_adjust_cfa_offset 2
	lbsr	.Ludivmod
	puls	x		// X = quotient
	.cfi_adjust_cfa_offset -2
	leas	2,s
	.cfi_adjust_cfa_offset -2
	rts
	.cfi_endproc

// ============================================================
// __umodhi3 -- unsigned 16-bit remainder
// ============================================================
	.globl	__umodhi3
	.type	__umodhi3,@function
__umodhi3:
	.cfi_startproc
#ifdef __6309__
	// Same divisor-range test as __udivhi3, but return remainder.
	ldd	2,s		// D = divisor
	tsta
	bne	.Lum_slow
	tstb
	beq	.Lum_slow	// divisor == 0 → loop
	bmi	.Lum_slow	// divisor.lo ≥ 128 → loop (test before CMPB)
	cmpb	#1
	beq	.Lum_div_by_1	// divisor == 1 → remainder = 0
	pshs	y
	.cfi_adjust_cfa_offset 2
	.cfi_offset y, -4
	pshs	b		// divisor8 at S+0
	.cfi_adjust_cfa_offset 1
	// S: 0=divisor8, 1..2=Y, 3..4=ret, 5..6=divisor16
	tfr	x,d
	pshs	b		// dividend.lo at S+0
	.cfi_adjust_cfa_offset 1
	// S: 0=dividend.lo, 1=divisor8, 2..3=Y, 4..5=ret, 6..7=divisor16
	tfr	a,b
	clra
	divd	1,s		// (0:hi)/divisor → B=q_hi, A=remainder
	ldb	,s		// B = dividend.lo (A still has remainder, hi-bit clear)
	divd	1,s		// (rem:lo)/divisor → B=q_lo, A=final remainder
	tfr	a,b		// B = remainder
	clra			// A = 0 → D = (0 : remainder)
	tfr	d,x		// X = remainder
	leas	2,s		// pop dividend.lo, divisor8
	.cfi_adjust_cfa_offset -2
	puls	y
	.cfi_adjust_cfa_offset -2
	.cfi_restore y
	rts

.Lum_div_by_1:
	ldx	#0		// remainder = 0
	rts

.Lum_slow:
#endif
	ldd	2,s
	pshs	d
	.cfi_adjust_cfa_offset 2
	pshs	x
	.cfi_adjust_cfa_offset 2
	lbsr	.Ludivmod
	leas	4,s
	.cfi_adjust_cfa_offset -4
	tfr	d,x		// X = remainder
	rts
	.cfi_endproc

// ============================================================
// __divhi3 -- signed 16-bit division (returns quotient)
// Result sign = sign(a) XOR sign(b).
// ============================================================
	.globl	__divhi3
	.type	__divhi3,@function
__divhi3:
	.cfi_startproc
#ifdef __6309__
	// HD6309 fast path: if |b| ∈ [2, 127] use two-DIVD long-division
	// (same constraint as __udivhi3; DIVD is signed so we do abs(a)/abs(b)
	// then fix the quotient sign).
	// Pre-pshs frame: X=a, S+0..1=ret, S+2..3=b.
	tfr	x,d		// D = a: need a.hi to compute sign_q below.
	eora	2,s		// A.bit7 = sign(a) XOR sign(b) = sign_q (other bits irrelevant).
	ldd	2,s		// D = b; N = sign(b).
	bpl	.Lsd6_pos	// b ≥ 0
	negd			// D = |b|  (HD6309 NEGD; V set on -32768)
	bvs	.Lsd6_slow	// b == -32768 → |b| overflows to 0x8000 → slow
	bra	.Lsd6_check
.Lsd6_pos:
	tstd
	beq	.Lsd6_slow	// b == 0 → undefined, slow
.Lsd6_check:
	// D = |b|. Verify A (=|b|.hi) == 0 and B (=|b|.lo) ∈ [2, 127].
	tsta
	bne	.Lsd6_slow	// |b| ≥ 256
	cmpb	#128
	bhs	.Lsd6_slow	// |b| ≥ 128
	cmpb	#1
	beq	.Lsd6_one	// |b| == 1 → quotient = ±a
	// B = |b| ∈ [2, 127]. Hold sign_q in Y (not on stack) to avoid a
	// MAME CC-flag interaction with the `tst ,s` / `leas` sequence.
	// Y is callee-saved; we save old Y, use it as a sign flag, restore.
	pshs	y		// save callee-saved Y. S: 0..1=Y, 2..3=ret, 4..5=b.
	.cfi_adjust_cfa_offset 2
	.cfi_offset y, -4
	pshs	b		// push |b|. S: 0=|b|, 1..2=Y, 3..4=ret, 5..6=b.
	.cfi_adjust_cfa_offset 1
	// Compute sign_q = sign(a) XOR sign(b) → Y (0xFFFF=negative, 0x0000=positive).
	// SEX extends B's sign into A only; B unchanged. Two-step to get 0x0000/0xFFFF:
	//   step1: tfr a,b; sex → A=sign_ext(B.bit7), B=original_B
	//   step2: tfr a,b; sex → A=sign_ext(A.bit7) = same, B=0x00 or 0xFF → D=0x0000 or 0xFFFF
	tfr	x,d		// D = a; A = a.hi.
	eora	5,s		// A.bit7 = sign(a) XOR sign(b); b_orig at S+5.
	tfr	a,b		// B = sign_q byte.
	sex			// A = 0x00 or 0xFF (extended from B.bit7); B = original sign_q byte.
	tfr	a,b		// B = extended sign (0x00 or 0xFF).
	sex			// D = (0x0000) or (0xFFFF).
	tfr	d,y		// Y = sign_q indicator: 0x0000 or 0xFFFF.
	// Compute |a|. TFR does NOT update CC; TSTA sets N = sign(a).
	tfr	x,d		// D = a.
	tsta			// N = a.hi.bit7 = sign(a). (Needed: double-sex above left N from sign_q.)
	bpl	.Lsd6_a_pos
	negd			// D = |a|
.Lsd6_a_pos:
	// D = |a|. Two-DIVD long-division with |b| at S+1.
	pshs	b		// push |a|.lo. S: 0=|a|.lo, 1=|b|, 2..3=Y, 4..5=ret, 6..7=b.
	.cfi_adjust_cfa_offset 1
	tfr	a,b		// B = |a|.hi
	clra
	divd	1,s		// (0:|a|.hi) / |b| → B=q_hi, A=rem; |b| at S+1.
	pshs	b		// push q_hi. S: 0=q_hi, 1=|a|.lo, 2=|b|, 3..4=Y, 5..6=ret, 7..8=b.
	.cfi_adjust_cfa_offset 1
	ldb	1,s		// B = |a|.lo; A = rem from Phase 1.
	divd	2,s		// (rem:|a|.lo) / |b| → B=q_lo, A=final_rem; |b| at S+2.
	lda	,s		// A = q_hi.
	// D = |quotient|. Apply sign from Y.
	leas	2,s		// pop q_hi, |a|.lo. S: 0=|b|, 1..2=Y, 3..4=ret, 5..6=b.
	.cfi_adjust_cfa_offset -2
	cmpy	#0		// sign_q == 0 → positive quotient
	beq	.Lsd6_q_done
	negd			// D = signed quotient.
.Lsd6_q_done:
	tfr	d,x		// X = quotient.
	leas	1,s		// pop |b|. S: 0..1=Y, 2..3=ret, 4..5=b.
	.cfi_adjust_cfa_offset -1
	puls	y
	.cfi_adjust_cfa_offset -2
	.cfi_restore y
	rts

.Lsd6_one:
	// |b| == 1: quotient = a if b=1, or -a if b=-1.
	// No stack mutation in this path.
	ldd	2,s		// reload original b.
	bpl	.Lsd6_one_rts	// b=1 → quotient = a = X.
	tfr	x,d		// b=-1 → quotient = -a.
	negd
	tfr	d,x
.Lsd6_one_rts:
	rts

.Lsd6_slow:
#endif
	// |a| / |b|, the quotient negated when the signs differ.
	tfr	x,d
	eora	2,s		// A bit 7 = sign(a) XOR sign(b)
	pshs	a
	.cfi_adjust_cfa_offset 1
	ldd	3,s		// b
	bpl	1f
	coma
	comb
	addd	#1
1:	pshs	d		// [|b|][sign]
	.cfi_adjust_cfa_offset 2
	tfr	x,d
	tsta
	bpl	2f
	coma
	comb
	addd	#1
2:	pshs	d		// [|a|][|b|][sign]
	.cfi_adjust_cfa_offset 2
	lbsr	.Ludivmod
	puls	d		// D = |quotient|
	.cfi_adjust_cfa_offset -2
	leas	2,s
	.cfi_adjust_cfa_offset -2
	tst	,s+		// the sign
	.cfi_adjust_cfa_offset -1
	bpl	3f
	coma
	comb
	addd	#1
3:	tfr	d,x
	rts
	.cfi_endproc

// ============================================================
// __modhi3 -- signed 16-bit remainder
// Remainder sign = sign of dividend (a).
// ============================================================
	.globl	__modhi3
	.type	__modhi3,@function
__modhi3:
	.cfi_startproc
#ifdef __6309__
	// Same fast path as __divhi3 but return remainder.
	// sign_r = sign(a); no need to XOR with sign(b).
	// Pre-pshs frame: X=a, S+0..1=ret, S+2..3=b.
	ldd	2,s		// D = b; N = sign(b).
	bpl	.Lsm6_pos
	negd			// D = |b|
	bvs	.Lsm6_slow
	bra	.Lsm6_check
.Lsm6_pos:
	tstd
	beq	.Lsm6_slow
.Lsm6_check:
	tsta
	bne	.Lsm6_slow
	cmpb	#128
	bhs	.Lsm6_slow
	cmpb	#1
	beq	.Lsm6_one	// |b| == 1 → remainder = 0
	// B = |b| ∈ [2, 127]. Hold sign_r in Y to avoid tst ,s / leas MAME bug.
	pshs	y		// save old Y. S: 0..1=Y, 2..3=ret, 4..5=b.
	.cfi_adjust_cfa_offset 2
	.cfi_offset y, -4
	pshs	b		// push |b|. S: 0=|b|, 1..2=Y, 3..4=ret, 5..6=b.
	.cfi_adjust_cfa_offset 1
	// sign_r = sign(a) → Y (0xFFFF or 0x0000). Same two-step SEX.
	tfr	x,d		// D = a; A = a.hi; N = sign(a).
	tfr	a,b		// B = a.hi.
	sex			// A = 0x00 or 0xFF.
	tfr	a,b		// B = extended sign.
	sex			// D = 0x0000 or 0xFFFF.
	tfr	d,y		// Y = sign_r indicator.
	// Compute |a|. Use TSTA to set N = sign(a) (double-sex may have left N wrong).
	tfr	x,d		// D = a.
	tsta			// N = a.hi.bit7 = sign(a).
	bpl	.Lsm6_a_pos
	negd			// D = |a|
.Lsm6_a_pos:
	// D = |a|. Two-DIVD long-division with |b| at S+1.
	pshs	b		// push |a|.lo. S: 0=|a|.lo, 1=|b|, 2..3=Y, 4..5=ret, 6..7=b.
	.cfi_adjust_cfa_offset 1
	tfr	a,b
	clra
	divd	1,s		// (0:|a|.hi) / |b| → B=q_hi, A=rem; |b| at S+1.
	ldb	,s		// B = |a|.lo; A = rem.
	divd	1,s		// (rem:|a|.lo) / |b| → B=q_lo, A=|remainder|; |b| at S+1.
	// A = |remainder|. Apply sign from Y.
	tfr	a,b		// B = |remainder|.
	leas	1,s		// pop |a|.lo. S: 0=|b|, 1..2=Y, 3..4=ret, 5..6=b.
	.cfi_adjust_cfa_offset -1
	cmpy	#0		// sign_r == 0 → positive remainder
	beq	.Lsm6_r_done
	negb			// B = -|remainder|
.Lsm6_r_done:
	sex			// sign-extend B into D.
	tfr	d,x		// X = i16 remainder.
	leas	1,s		// pop |b|. S: 0..1=Y, 2..3=ret, 4..5=b.
	.cfi_adjust_cfa_offset -1
	puls	y
	.cfi_adjust_cfa_offset -2
	.cfi_restore y
	rts

.Lsm6_one:
	ldx	#0		// |b|=1 → remainder = 0.
	rts

.Lsm6_slow:
#endif
	// |a| % |b|, negated when a is negative (the remainder takes the
	// dividend's sign).
	tfr	x,d
	pshs	a		// sign(a)
	.cfi_adjust_cfa_offset 1
	ldd	3,s		// b
	bpl	1f
	coma
	comb
	addd	#1
1:	pshs	d		// [|b|][sign]
	.cfi_adjust_cfa_offset 2
	tfr	x,d
	tsta
	bpl	2f
	coma
	comb
	addd	#1
2:	pshs	d		// [|a|][|b|][sign]
	.cfi_adjust_cfa_offset 2
	lbsr	.Ludivmod	// D = |remainder|
	leas	4,s
	.cfi_adjust_cfa_offset -4
	tst	,s+
	.cfi_adjust_cfa_offset -1
	bpl	3f
	coma
	comb
	addd	#1
3:	tfr	d,x
	rts
	.cfi_endproc

// ============================================================
// Unsigned 16-bit division core (MC6809).
// Frame on entry: 0,s = return, 2,s = dividend (becomes the quotient),
// 4,s = divisor. Returns the quotient at 2,s and the remainder in D.
// Clobbers D and CC only.
//
// Restoring division, fully unrolled: the remainder stays in D and the
// quotient is shifted in memory, so there is no counter and no EXG
// (the old loop spent 16 of its ~50 cycles a step exchanging D and Y).
// About 33 cycles a step instead of 50.
//
// When the divisor is 256 or more, or the dividend under 256, the first
// eight steps can only give zero quotient bits and leave the dividend's
// high byte as the remainder, so they are skipped. A divisor of 32768 or
// more gives a quotient of 0 or 1, found with one compare; below that the
// remainder stays under 32768, and shifted left it still fits in 16 bits.
// A zero divisor (undefined) gives a quotient of 0xFFFF.
// ============================================================
	.type	.Ludivmod,@function
.Ludivmod:
	.cfi_startproc
	ldd	4,s
	bmi	.Lcore_big	// divisor >= 32768
	tsta
	bne	.Lcore_half	// divisor >= 256: the quotient fits in a byte
	clra
	clrb
	tst	2,s
	bne	.Lcore_it1	// dividend >= 256: all sixteen steps
.Lcore_half:
	clra
	ldb	2,s		// remainder = the dividend's high byte
	pshs	b
	.cfi_adjust_cfa_offset 1
	ldb	4,s		// (the dividend's low byte, at 3,s before the push)
	stb	3,s		// quotient = low byte << 8
	clr	4,s
	puls	b
	.cfi_adjust_cfa_offset -1
	lbra	.Lcore_it9
.Lcore_big:
	ldd	2,s
	clr	2,s		// quotient 0...
	clr	3,s
	cmpd	4,s
	blo	.Lcore_ret	// ...remainder = dividend
	subd	4,s
	inc	3,s		// ...or 1, remainder = dividend - divisor
.Lcore_ret:
	rts
.Lcore_it1:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb1
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb1:
.Lcore_it2:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb2
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb2:
.Lcore_it3:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb3
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb3:
.Lcore_it4:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb4
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb4:
.Lcore_it5:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb5
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb5:
.Lcore_it6:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb6
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb6:
.Lcore_it7:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb7
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb7:
.Lcore_it8:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb8
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb8:
.Lcore_it9:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb9
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb9:
.Lcore_it10:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb10
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb10:
.Lcore_it11:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb11
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb11:
.Lcore_it12:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb12
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb12:
.Lcore_it13:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb13
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb13:
.Lcore_it14:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb14
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb14:
.Lcore_it15:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb15
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb15:
.Lcore_it16:
	lsl	3,s		// shift the quotient (the dividend's bits) left...
	rol	2,s
	rolb			// ...and its top bit into the remainder
	rola
	cmpd	4,s		// remainder >= divisor?
	blo	.Lcore_nb16
	subd	4,s
	inc	3,s		// quotient bit
.Lcore_nb16:
	rts
	.cfi_endproc
	.size	.Ludivmod, .-.Ludivmod
