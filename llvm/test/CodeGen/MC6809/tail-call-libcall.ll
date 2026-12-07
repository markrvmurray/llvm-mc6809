; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s --check-prefix=O0
;
; A library call the legalizer makes for an operation whose result is the
; function's own is in tail position like a call the source wrote, and is a
; jump under the same rule: the operands must already be where the routine
; takes its arguments. Without optimisation it stays a call.

; O0-NOT: lbra

; The dividend is in X and the divisor on the stack, for the function and
; for the routine alike.
; CHECK-LABEL: divide:
; CHECK-NOT:   ,s
; CHECK:       lbra __divhi3
define i16 @divide(i16 %a, i16 %b) {
  %q = sdiv i16 %a, %b
  ret i16 %q
}

; CHECK-LABEL: remainder:
; CHECK-NOT:   ,s
; CHECK:       lbra __umodhi3
define i16 @remainder(i16 %a, i16 %b) {
  %r = urem i16 %a, %b
  ret i16 %r
}

; A multiply is a call only where size comes first.
; CHECK-LABEL: multiply:
; CHECK-NOT:   ,s
; CHECK:       lbra __mulhi3
define i16 @multiply(i16 %a, i16 %b) minsize optsize {
  %p = mul i16 %a, %b
  ret i16 %p
}

; The copy returns nothing the function keeps; destination, source and
; length are in place.
; CHECK-LABEL: copy:
; CHECK-NOT:   ,s
; CHECK:       lbra memcpy
define void @copy(ptr %d, ptr %s, i16 %n) {
  tail call void @llvm.memcpy.p0.p0.i16(ptr %d, ptr %s, i16 %n, i1 false)
  ret void
}

; --- Ordinary calls ---

; The operands are in each other's places.
; CHECK-LABEL: divide_exchanged:
; CHECK:       lbsr __divhi3
; CHECK-NOT:   lbra
define i16 @divide_exchanged(i16 %a, i16 %b) {
  %q = sdiv i16 %b, %a
  ret i16 %q
}

; The quotient is not the result.
; CHECK-LABEL: divide_then_add:
; CHECK:       lbsr __divhi3
; CHECK-NOT:   lbra
define i16 @divide_then_add(i16 %a, i16 %b) {
  %q = sdiv i16 %a, %b
  %r = add i16 %q, 1
  ret i16 %r
}

declare void @llvm.memcpy.p0.p0.i16(ptr, ptr, i16, i1)
