; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s
;
; A search backwards for a byte. The byte comes in as an argument and the
; loop only reads it, so it sits in B all the way round, and D is not free
; for the count: the loop is as short of accumulators as one that makes its
; bytes itself. The count is stepped in an index register. Kept in the
; accumulator bank it went to a direct-page register and was stepped through
; D, and the byte was loaded again from its argument slot every pass.

; CHECK-LABEL: mr:
; CHECK:       .LBB0_{{[0-9]+}}:
; CHECK-NEXT:  cmpb ,-{{[xu]}}
; CHECK-NEXT:  beq
; CHECK-NEXT:  leay -1,y
; CHECK-NEXT:  bne

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

define ptr @mr(ptr %s, i16 %c, i16 %n) {
entry:
  %0 = trunc i16 %c to i8
  %tobool.not6 = icmp eq i16 %n, 0
  br i1 %tobool.not6, label %cleanup, label %while.body.lr.ph

while.body.lr.ph:
  %add.ptr = getelementptr inbounds nuw i8, ptr %s, i16 %n
  br label %while.body

while.cond:
  %dec = add i16 %n.addr.07, -1
  %tobool.not = icmp eq i16 %dec, 0
  br i1 %tobool.not, label %cleanup, label %while.body

while.body:
  %p.08 = phi ptr [ %add.ptr, %while.body.lr.ph ], [ %incdec.ptr, %while.cond ]
  %n.addr.07 = phi i16 [ %n, %while.body.lr.ph ], [ %dec, %while.cond ]
  %incdec.ptr = getelementptr inbounds i8, ptr %p.08, i16 -1
  %1 = load i8, ptr %incdec.ptr, align 1
  %cmp = icmp eq i8 %1, %0
  br i1 %cmp, label %while.body.cleanup_crit_edge, label %while.cond

while.body.cleanup_crit_edge:
  br label %cleanup

cleanup:
  %retval.0 = phi ptr [ %incdec.ptr, %while.body.cleanup_crit_edge ], [ null, %entry ], [ null, %while.cond ]
  ret ptr %retval.0
}
