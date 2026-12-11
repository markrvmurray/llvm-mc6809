; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; A result of more than two bytes is written through a pointer the caller
; passes in X, ahead of the written arguments. A function that ends in a call
; whose result is its own, of the same type, hands the callee the pointer it
; was given: the callee writes the result where this function's caller wants
; it, and the call is a jump.

declare i32 @gl(ptr, ptr, i16)
declare i64 @gll(i64)
declare float @gf(float, i16)
declare double @gd(double)
declare i16 @g1(i16)

; The pointer is still in X and the three arguments are in place.
; CHECK-LABEL: long_result:
; CHECK-NOT:   ,s
; CHECK:       lbra gl
define i32 @long_result(ptr %s, ptr %e, i16 %b) {
  %r = tail call i32 @gl(ptr %s, ptr %e, i16 %b)
  ret i32 %r
}

; CHECK-LABEL: long_long_result:
; CHECK-NOT:   ,s
; CHECK:       lbra gll
define i64 @long_long_result(i64 %a) {
  %r = tail call i64 @gll(i64 %a)
  ret i64 %r
}

; CHECK-LABEL: float_result:
; CHECK-NOT:   ,s
; CHECK:       lbra gf
define float @float_result(float %a, i16 %n) {
  %r = tail call float @gf(float %a, i16 %n)
  ret float %r
}

; CHECK-LABEL: double_result:
; CHECK-NOT:   ,s
; CHECK:       lbra gd
define double @double_result(double %a) {
  %r = tail call double @gd(double %a)
  ret double %r
}

; The pointer is kept across the first call and is back in X for the jump.
; CHECK-LABEL: pointer_kept:
; CHECK:       lbsr g1
; CHECK:       {{tfr [uy],x|leax ,[uy]}}
; CHECK-NEXT:  puls {{[uy]}}
; CHECK-NEXT:  lbra gll
define i64 @pointer_kept(i64 %a) {
  %c = call i16 @g1(i16 7)
  %r = tail call i64 @gll(i64 %a)
  ret i64 %r
}

; A function with a large result of its own may end in a call with a small
; one, when it returns no particular value: the callee's argument goes in X,
; where the pointer was.
; CHECK-LABEL: small_from_large:
; CHECK:       ldx 2,s
; CHECK-NEXT:  lbra g1
define i32 @small_from_large(i16 %a) {
  %r = tail call i16 @g1(i16 %a)
  ret i32 undef
}

; The argument is changed and written over the caller's own, and the
; result pointer passed on in X.
; CHECK-LABEL: long_long_changed:
; CHECK-NOT:   lbsr
; CHECK:       lbra gll
define i64 @long_long_changed(i64 %a) {
  %b = add i64 %a, 1
  %r = tail call i64 @gll(i64 %b)
  ret i64 %r
}

; --- Ordinary calls ---

; This function returns nothing and was handed no pointer: the callee's
; result needs a buffer in this function's frame.
; CHECK-LABEL: result_dropped:
; CHECK:       lbsr gll
; CHECK-NOT:   lbra
define void @result_dropped(i64 %a) {
  %r = tail call i64 @gll(i64 %a)
  ret void
}

; The callee would write eight bytes where this function's caller made room
; for four.
; CHECK-LABEL: result_of_another_type:
; CHECK:       lbsr gll
; CHECK-NOT:   lbra
define i32 @result_of_another_type(i16 %x, i64 %a) {
  %r = tail call i64 @gll(i64 %a)
  ret i32 undef
}
