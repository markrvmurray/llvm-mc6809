; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; llvm.scmp and llvm.ucmp, the three-way compares.  The optimiser makes one of
; `(a > b) - (a < b)` at -O1 and above, so ordinary C reaches them, and the
; legalizer had no rule for them: the compiler stopped with "unable to legalize
; instruction: G_SCMP".  They are lowered to the two compares and a subtract,
; at every operand width.

; CHECK-LABEL: scmp8:
; CHECK:       {{rts|puls .*pc}}
define i16 @scmp8(i8 %a, i8 %b) {
  %r = call i16 @llvm.scmp.i16.i8(i8 %a, i8 %b)
  ret i16 %r
}

; CHECK-LABEL: ucmp8:
; CHECK:       {{rts|puls .*pc}}
define i16 @ucmp8(i8 %a, i8 %b) {
  %r = call i16 @llvm.ucmp.i16.i8(i8 %a, i8 %b)
  ret i16 %r
}

; CHECK-LABEL: scmp16:
; CHECK:       {{rts|puls .*pc}}
define i16 @scmp16(i16 %a, i16 %b) {
  %r = call i16 @llvm.scmp.i16.i16(i16 %a, i16 %b)
  ret i16 %r
}

; CHECK-LABEL: ucmp16:
; CHECK:       {{rts|puls .*pc}}
define i16 @ucmp16(i16 %a, i16 %b) {
  %r = call i16 @llvm.ucmp.i16.i16(i16 %a, i16 %b)
  ret i16 %r
}

; CHECK-LABEL: scmp32:
; CHECK:       {{rts|puls .*pc}}
define i16 @scmp32(i32 %a, i32 %b) {
  %r = call i16 @llvm.scmp.i16.i32(i32 %a, i32 %b)
  ret i16 %r
}

; CHECK-LABEL: ucmp32:
; CHECK:       {{rts|puls .*pc}}
define i16 @ucmp32(i32 %a, i32 %b) {
  %r = call i16 @llvm.ucmp.i16.i32(i32 %a, i32 %b)
  ret i16 %r
}

; CHECK-LABEL: scmp64:
; CHECK:       {{rts|puls .*pc}}
define i16 @scmp64(i64 %a, i64 %b) {
  %r = call i16 @llvm.scmp.i16.i64(i64 %a, i64 %b)
  ret i16 %r
}

; CHECK-LABEL: ucmp64:
; CHECK:       {{rts|puls .*pc}}
define i16 @ucmp64(i64 %a, i64 %b) {
  %r = call i16 @llvm.ucmp.i16.i64(i64 %a, i64 %b)
  ret i16 %r
}

; A byte result, as a comparison function returning signed char would have.
; CHECK-LABEL: scmp16_i8:
; CHECK:       {{rts|puls .*pc}}
define i8 @scmp16_i8(i16 %a, i16 %b) {
  %r = call i8 @llvm.scmp.i8.i16(i16 %a, i16 %b)
  ret i8 %r
}
