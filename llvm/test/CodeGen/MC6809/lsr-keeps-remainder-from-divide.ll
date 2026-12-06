; RUN: opt -mtriple=mc6809 -mcpu=hd6309 -passes=loop-reduce -S < %s | FileCheck %s --check-prefix=HD6309
; RUN: opt -mtriple=mc6809 -mcpu=mc6809 -passes=loop-reduce -S < %s | FileCheck %s --check-prefix=MC6809
;
; SCEV writes `i urem 10` as `i - 10 * (i udiv 10)`, and the loop strength
; reducer's solution for `val + i % 10` steps `val + i` as a byte and
; subtracts ten times the quotient from it. Its cost leaves out the divide,
; multiply and subtract it expands. On the 6309, DIVQ leaves the remainder
; as well as the quotient, so that expansion only adds a multiply and a
; subtract: the solution, which the baseline beats, is dropped and the loop
; keeps its remainder. The 6809 has no divide; its remainder is a quotient
; multiplied back anyway, and the solution, on a byte, is kept.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; HD6309-LABEL: @fill(
; HD6309:       urem i16 %i, 10
; HD6309-NOT:   udiv
; HD6309-NOT:   mul

; MC6809-LABEL: @fill(
; MC6809:       udiv i16 %i, 10
; MC6809:       mul i8
; MC6809:       sub i8 %lsr.iv
define ptr @fill(i16 %len, ptr %src, i8 %val) {
entry:
  br label %cond

cond:
  %i = phi i16 [ 0, %entry ], [ %inc, %body ]
  %done = icmp eq i16 %i, %len
  br i1 %done, label %exit, label %body

body:
  %rem = urem i16 %i, 10
  %t = trunc nuw nsw i16 %rem to i8
  %v = add nuw nsw i8 %val, %t
  %p = getelementptr i8, ptr %src, i16 %i
  store i8 %v, ptr %p, align 1
  %inc = add nuw nsw i16 %i, 1
  br label %cond

exit:
  %end = getelementptr inbounds nuw i8, ptr %src, i16 %len
  store i8 0, ptr %end, align 1
  ret ptr %src
}
