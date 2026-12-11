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

; What the function promises about its result's value (that it is defined,
; that it lies in a range) changes nothing about how the result is handed
; back, so the routine is still jumped to.
; CHECK-LABEL: divide_defined:
; CHECK-NOT:   ,s
; CHECK:       lbra __divhi3
define noundef i16 @divide_defined(i16 noundef %a, i16 noundef %b) {
  %q = sdiv i16 %a, %b
  ret i16 %q
}

; CHECK-LABEL: remainder_in_range:
; CHECK-NOT:   ,s
; CHECK:       lbra __umodhi3
define range(i16 0, 100) i16 @remainder_in_range(i16 %a, i16 %b) {
  %r = urem i16 %a, %b
  ret i16 %r
}

; CHECK-LABEL: count_in_range:
; CHECK:       lbra __ctzhi2
define noundef range(i16 0, 17) i16 @count_in_range(i16 noundef %a) {
  %c = tail call range(i16 0, 17) i16 @llvm.cttz.i16(i16 %a, i1 true)
  ret i16 %c
}

; The operands are in each other's places: the one in X is written over
; the one on the stack, which goes to X.
; CHECK-LABEL: divide_exchanged:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  ldd 2,s
; CHECK-NEXT:  stx 2,s
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  lbra __divhi3
define i16 @divide_exchanged(i16 %a, i16 %b) {
  %q = sdiv i16 %b, %a
  ret i16 %q
}

; --- Ordinary calls ---

; The same after another call. A library call has no call in the source
; whose arguments could be judged, so an argument is written over only in a
; function that makes no other call.
; CHECK-LABEL: divide_exchanged_after_call:
; CHECK:       lbsr __divhi3
; CHECK-NOT:   lbra
define i16 @divide_exchanged_after_call(i16 %a, i16 %b) {
  call void @gv()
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
declare i16 @llvm.cttz.i16(i16, i1)

declare void @gv()
