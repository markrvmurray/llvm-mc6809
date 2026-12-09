; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309

; A part of a value that is loaded only for that part is loaded by itself.
; On the 6309, where a long is one register, the low word of a long
; argument was `ldq 2,s ; tfr w,d ; tfr d,x`; on either processor a byte of
; a word came through D, and a part not on a word boundary through a shift.

; CHECK-LABEL: low_half:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx 4,s
; CHECK-NEXT:    rts
define i16 @low_half(i32 %v) {
  %l = trunc i32 %v to i16
  ret i16 %l
}

; CHECK-LABEL: high_half:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx 2,s
; CHECK-NEXT:    rts
define i16 @high_half(i32 %v) {
  %h = lshr i32 %v, 16
  %t = trunc i32 %h to i16
  ret i16 %t
}

; CHECK-LABEL: low_half_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx 2,x
; CHECK-NEXT:    rts
define i16 @low_half_mem(ptr %p) {
  %v = load i32, ptr %p
  %l = trunc i32 %v to i16
  ret i16 %l
}

; CHECK-LABEL: high_half_mem:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx ,x
; CHECK-NEXT:    rts
define i16 @high_half_mem(ptr %p) {
  %v = load i32, ptr %p
  %h = lshr i32 %v, 16
  %t = trunc i32 %h to i16
  ret i16 %t
}

; A byte in the middle of a long: memory is big-endian, so bits 8-15 are
; at offset 2.
; CHECK-LABEL: byte1_of_long:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 2,x
; CHECK-NEXT:    rts
define i8 @byte1_of_long(ptr %p) {
  %v = load i32, ptr %p
  %h = lshr i32 %v, 8
  %t = trunc i32 %h to i8
  ret i8 %t
}

; CHECK-LABEL: low_byte_of_word:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 1,x
; CHECK-NEXT:    rts
define i8 @low_byte_of_word(ptr %p) {
  %v = load i16, ptr %p
  %t = trunc i16 %v to i8
  ret i8 %t
}

; A word that straddles the two halves of a long.
; CHECK-LABEL: mid_word:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx 1,x
; CHECK-NEXT:    rts
define i16 @mid_word(ptr %p) {
  %v = load i32, ptr %p
  %h = lshr i32 %v, 8
  %t = trunc i32 %h to i16
  ret i16 %t
}

; The top word of a long long; this was a call of __lshrdi3.
; CHECK-LABEL: high_of_longlong:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx ,x
; CHECK-NEXT:    rts
define i16 @high_of_longlong(ptr %p) {
  %v = load i64, ptr %p
  %h = lshr i64 %v, 48
  %t = trunc i64 %h to i16
  ret i16 %t
}

; An arithmetic shift keeps the value's own bits just the same.
; CHECK-LABEL: high_half_signed:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx ,x
; CHECK-NEXT:    rts
define i16 @high_half_signed(ptr %p) {
  %v = load i32, ptr %p
  %h = ashr i32 %v, 16
  %t = trunc i32 %h to i16
  ret i16 %t
}

; Negative: both halves are used, so the long is loaded once. (The 6809
; loads a long as its two words in any case.)
; CHECK-LABEL: both_halves:
; H6309:         ldq ,x
; M6809:         ldd 2,x
; M6809:         eora ,x
define i16 @both_halves(ptr %p) {
  %v = load i32, ptr %p
  %h = lshr i32 %v, 16
  %t = trunc i32 %h to i16
  %l = trunc i32 %v to i16
  %x = xor i16 %t, %l
  ret i16 %x
}

; Negative: a volatile load reads all it was written to read.
; CHECK-LABEL: volatile_long:
; H6309:         ldq ,x
; M6809:         ld{{[dxyu]}} ,x
define i16 @volatile_long(ptr %p) {
  %v = load volatile i32, ptr %p
  %l = trunc i32 %v to i16
  ret i16 %l
}

; Negative: the shift takes in bits that are not the value's.
; CHECK-LABEL: shifted_past_the_top:
; CHECK-NOT:     ldx 3,x
; CHECK:         rts
define i16 @shifted_past_the_top(ptr %p) {
  %v = load i32, ptr %p
  %h = lshr i32 %v, 24
  %t = trunc i32 %h to i16
  ret i16 %t
}

declare i32 @lf()

; The low word of a long returned in memory, used as it is and
; sign-extended as well. The narrow load stands inside the call sequence,
; where the result has to be read, and the extension is combined into it
; there; the extension proper, which branches, is made after the sequence.
; (The machine verifier refuses a call sequence split over blocks.)
; CHECK-LABEL: low_word_of_result_extended:
; CHECK:         lbsr lf
; CHECK-NEXT:    ldd {{[0-9]+}},s
; CHECK-NOT:     ldq
; CHECK:         addd #1
define i16 @low_word_of_result_extended(ptr %p) {
  %v = call i32 @lf()
  %t = trunc i32 %v to i16
  %e = sext i16 %t to i32
  store i32 %e, ptr %p
  %r = add i16 %t, 1
  ret i16 %r
}
