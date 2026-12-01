; RUN: llc -global-isel -global-isel-abort=1 -O2 -mtriple=mc6809 %s -o - | FileCheck %s
;
; Bug #360: an i16 add/sub of an immediate is byte-decomposed by the
; legalizer (addb #lo; adca #hi) instead of using the native 16-bit ADDD.
; MC6809FoldAddSub16 refolds that byte carry-chain back into a single
; Add_i16_Imm (-> ADDD) on selected SSA MIR at -O1+. A `- C` reaches the
; backend as `+ (-C)`.

define i16 @dec1(i16 %x) {
; CHECK-LABEL: dec1:
; CHECK:       {{addd #-1|leax -1,x}}
; CHECK-NOT:   adca
  %r = add i16 %x, -1
  ret i16 %r
}

define i16 @sub7(i16 %x) {
; CHECK-LABEL: sub7:
; CHECK:       {{addd #-7|leax -7,x}}
; CHECK-NOT:   adca
  %r = sub i16 %x, 7
  ret i16 %r
}

; reg/reg form: the second operand spills to the stack, so the fold targets
; Add_i16_Mem / Sub_i16_Mem (ADDD/SUBD <mem>) instead of the addb/adca chain.
define i16 @add_rr(i16 %a, i16 %b) {
; CHECK-LABEL: add_rr:
; CHECK:       addd {{[0-9]+}},s
; CHECK-NOT:   adca
  %r = add i16 %a, %b
  ret i16 %r
}

define i16 @sub_rr(i16 %a, i16 %b) {
; CHECK-LABEL: sub_rr:
; CHECK:       subd {{[0-9]+}},s
; CHECK-NOT:   sbcb
  %r = sub i16 %a, %b
  ret i16 %r
}

; CC guard: usub-sat branches on the subtract's borrow ($c), so the chain's
; flags are consumed and the fold before register allocation declines it
; (there the flag-set could move past the branch). The byte pair survives to
; the late pass, which fuses it in place on finished code: SUBD leaves the
; same C, and the branch comes straight after it.
declare i16 @llvm.usub.sat.i16(i16, i16)
define i16 @usat16(i16 %a, i16 %b) {
; CHECK-LABEL: usat16:
; CHECK:       subd {{[0-9]+}},s
; CHECK-NEXT:  bhs
  %r = call i16 @llvm.usub.sat.i16(i16 %a, i16 %b)
  ret i16 %r
}

; Part 2 (compare elision): the loop test `addd #-1; cmpd #0; bne` collapses
; to `addd #-1; bne` — ADDD already set Z, and BNE (NE) tests only Z, so the
; CMPD #0 is redundant and dropped (MC6809LateOptimization).
define void @dec_loop(ptr %p, i16 %n) {
; CHECK-LABEL: dec_loop:
; A counter in U is the exception: LEAU sets no flags, so `leau -1,u` keeps
; its `cmpu #0`.
; CHECK:       {{addd #-1|leay -1,y|leau -1,u}}
; CHECK-NOT:   cmp{{[dy]}} #0
; CHECK:       bne
entry:
  br label %loop
loop:
  %i = phi i16 [ %n, %entry ], [ %d, %loop ]
  store volatile i16 %i, ptr %p
  %d = add i16 %i, -1
  %c = icmp ne i16 %d, 0
  br i1 %c, label %loop, label %exit
exit:
  ret void
}

; Carry-propagation guard: the fold before register allocation must not
; touch a wider (i32) add. Its low 16 bits' carry-out feeds the high half,
; and an ADDD made there would not thread the imaginary carry register the
; next byte consumes. (The first cut of the pass got this wrong and
; miscompiled codegen-add32.s.) On finished code the carry is the real C:
; the late pass fuses the low half into ADDD, whose carry the high half's
; ADCB then reads, and the high half stays in bytes, the 6809 having no
; 16-bit add with carry.
define i32 @add32(i32 %a, i32 %b) {
; CHECK-LABEL: add32:
; CHECK:       addd {{[0-9]+}},s
; CHECK:       adcb {{[0-9]+}},s
; CHECK-NEXT:  adca {{[0-9]+}},s
  %r = add i32 %a, %b
  ret i32 %r
}
