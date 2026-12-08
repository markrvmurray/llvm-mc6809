; RUN: llc -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s
;
; `do ... while (*a++ == *b++);` The second byte is not loaded: the compare
; reads it from memory, and the compare is made with the branch, at the end
; of the block, after both pointers have been stepped. Read through the
; pointer as it was, the compare needs that kept beside the stepped one, a
; third pointer where there are two registers for them (it went to the
; frame: `cmpb [2,s]`). It reads through the stepped pointer, one back, and
; a step followed by a read one back is the read stepping the pointer.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: differ:
; CHECK:       .LBB0_1:
; CHECK:         ldb ,x+
; CHECK-NEXT:    cmpb ,u+
; CHECK-NEXT:    beq .LBB0_1
; CHECK-NOT:     [
; CHECK:       .Lfunc_end0:
define i16 @differ(ptr %a, ptr %b) {
entry:
  br label %loop

loop:
  %pa = phi ptr [ %a, %entry ], [ %qa, %loop ]
  %pb = phi ptr [ %b, %entry ], [ %qb, %loop ]
  %n = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %inc = add i16 %n, 1
  %ca = load i8, ptr %pa, align 1
  %qa = getelementptr inbounds i8, ptr %pa, i16 1
  %cb = load i8, ptr %pb, align 1
  %qb = getelementptr inbounds i8, ptr %pb, i16 1
  %same = icmp eq i8 %ca, %cb
  br i1 %same, label %loop, label %done

done:
  ret i16 %n
}
