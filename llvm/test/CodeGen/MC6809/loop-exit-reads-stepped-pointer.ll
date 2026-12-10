; RUN: llc -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s

; A pointer stepped in a loop and wanted from its last step on after it
; (`p + 1` after `while (*(p += 4))`) is one register. InstCombine writes
; the use after the loop as a step from where the pointer was before its
; last one (`gep %a, 5`), and the combiner did the same to a use written on
; the stepped pointer: one add fewer to either, though the step is still
; made for the loop's own sake. The pointer as it was then had to be kept
; beside the stepped one, a copy every time round:
;
;     tfr u,x ; leau 4,u ; ldy ,u ; bne ; (after) leax 5,x
;
; Such a use reads the stepped pointer, and an add of a constant to an add
; that has other readers is left on it.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: after:
; CHECK:       .LBB0_1:
; CHECK-NEXT:    leax 4,x
; CHECK-NEXT:    ldd ,x
; CHECK-NEXT:    bne .LBB0_1
; CHECK-NEXT:    leax 1,x
; CHECK-NEXT:    rts
define ptr @after(ptr %p) {
entry:
  br label %loop
loop:
  %a = phi ptr [ %p, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %a, i16 4
  %v = load i16, ptr %q, align 1
  %end = icmp eq i16 %v, 0
  br i1 %end, label %out, label %loop
out:
  %r = getelementptr inbounds i8, ptr %q, i16 1
  ret ptr %r
}

; A byte at a time the access steps the pointer, and the use after the loop
; is the pointer as the last access left it.
; CHECK-LABEL: byte_after:
; CHECK:         leax 1,x
; CHECK-NEXT:  .LBB1_1:
; CHECK-NEXT:    ldb ,x+
; CHECK-NEXT:    bne .LBB1_1
; CHECK-NEXT:    rts
define ptr @byte_after(ptr %p) {
entry:
  br label %loop
loop:
  %a = phi ptr [ %p, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %a, i16 1
  %v = load i8, ptr %q, align 1
  %end = icmp eq i8 %v, 0
  br i1 %end, label %out, label %loop
out:
  %r = getelementptr inbounds i8, ptr %q, i16 1
  ret ptr %r
}

; The pointer as it was before its last step, wanted after a loop that
; reads it only to step it: stepped back once after the loop, not copied
; every time round.
; CHECK-LABEL: unstepped_after:
; CHECK:       .LBB2_1:
; CHECK-NEXT:    leax 4,x
; CHECK-NEXT:    ldd ,x
; CHECK-NEXT:    bne .LBB2_1
; CHECK-NEXT:    leax -4,x
; CHECK-NEXT:    rts
define ptr @unstepped_after(ptr %p) {
entry:
  br label %loop
loop:
  %a = phi ptr [ %p, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %a, i16 4
  %v = load i16, ptr %q, align 1
  %end = icmp eq i16 %v, 0
  br i1 %end, label %out, label %loop
out:
  ret ptr %a
}

; A member read after the loop, two bytes on from the last step.
; CHECK-LABEL: field_after:
; CHECK:       .LBB3_1:
; CHECK-NEXT:    leax 6,x
; CHECK-NEXT:    ldb ,x
; CHECK-NEXT:    bne .LBB3_1
; CHECK-NEXT:    ldx 2,x
; CHECK-NEXT:    rts
define ptr @field_after(ptr %p) {
entry:
  br label %loop
loop:
  %a = phi ptr [ %p, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %a, i16 6
  %v = load i8, ptr %q, align 1
  %end = icmp eq i8 %v, 0
  br i1 %end, label %out, label %loop
out:
  %f = getelementptr inbounds i8, ptr %q, i16 2
  %r = load ptr, ptr %f, align 1
  ret ptr %r
}
