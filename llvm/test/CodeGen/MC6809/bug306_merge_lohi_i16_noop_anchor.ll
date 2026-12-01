; RUN: llc -global-isel -global-isel-abort=1 -O0 -mtriple=mc6809 -mcpu=mc6809 < %s | FileCheck %s
;
; At -O0, an i1 PHI value zero-extended to i16 and stored to memory passes
; through MERGE_LOHI_i16 with the low byte already in B, the high byte in A
; and D the destination, so the merge expands to no instruction at all. The
; `clra` that zeroes the high byte for the zero extension then has no reader
; but the store of D after it, and that must be enough to keep it: without
; it the store writes whatever A held.
;
; The expansion once put a `tfr d,d` in the merge's place to keep the clear
; alive. It is not needed, and must not come back: the clear is followed
; directly by the store.
;
; This IR is a `match = cond1 || cond2` short-circuit OR, which gives a
; `phi i1` at the merge block that is zero-extended to i16 and stored.

target triple = "mc6809-unknown-unknown"

declare i16 @strcmp(ptr, ptr)

define i16 @bug306_short_circuit_or(ptr %a, ptr %b, ptr %match) {
entry:
  %call = call i16 @strcmp(ptr %a, ptr %b)
  %cmp = icmp eq i16 %call, 0
  br i1 %cmp, label %lor.end, label %lor.rhs

lor.rhs:
  %cmp1 = icmp eq ptr %a, null
  br label %lor.end

lor.end:
  %phi = phi i1 [ true, %entry ], [ %cmp1, %lor.rhs ]
  %z = zext i1 %phi to i16
  store i16 %z, ptr %match, align 1
  ret i16 %z
}

; CHECK-LABEL: bug306_short_circuit_or:
; CHECK:       clra
; CHECK-NEXT:  std ,y
