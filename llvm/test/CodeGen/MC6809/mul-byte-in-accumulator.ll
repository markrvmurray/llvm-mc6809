; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; A byte times a byte is one MUL, with the factors in A and B and the product
; in D. The product must be free to stay in the accumulator: none of these
; goes by way of a direct-page register.

; A factor that arrives in B stays there; the other is loaded into A.
define i16 @times5(i8 zeroext %a) {
; CHECK-LABEL: times5:
; CHECK:       lda #5
; CHECK-NEXT:  mul
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  rts
  %x = zext i8 %a to i16
  %m = mul i16 %x, 5
  ret i16 %m
}

define i16 @wide(i8 zeroext %a, i8 zeroext %b) {
; CHECK-LABEL: wide:
; CHECK:       lda 2,s
; CHECK-NEXT:  mul
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  rts
  %x = zext i8 %a to i16
  %y = zext i8 %b to i16
  %m = mul i16 %x, %y
  ret i16 %m
}

; The low byte of the product is B, where a byte is returned.
define i8 @low(i8 %a, i8 %b) {
; CHECK-LABEL: low:
; CHECK:       lda 2,s
; CHECK-NEXT:  mul
; CHECK-NEXT:  rts
  %m = mul i8 %a, %b
  ret i8 %m
}

; The high byte is A.
define i8 @high(i8 zeroext %a, i8 zeroext %b) {
; CHECK-LABEL: high:
; CHECK:       lda 2,s
; CHECK-NEXT:  mul
; CHECK-NEXT:  tfr a,b
; CHECK-NEXT:  rts
  %x = zext i8 %a to i16
  %y = zext i8 %b to i16
  %m = mul i16 %x, %y
  %h = lshr i16 %m, 8
  %t = trunc i16 %h to i8
  ret i8 %t
}

; Two products: the first has to leave D for the second, and that is all.
define i16 @two(i8 zeroext %a, i8 zeroext %b, i8 zeroext %c, i8 zeroext %d) {
; CHECK-LABEL: two:
; CHECK:       lda 2,s
; CHECK-NEXT:  mul
; CHECK-NEXT:  std <__rs0
; CHECK-NEXT:  ldb 3,s
; CHECK-NEXT:  lda 4,s
; CHECK-NEXT:  mul
; CHECK-NEXT:  addd <__rs0
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  rts
  %w = zext i8 %a to i16
  %x = zext i8 %b to i16
  %y = zext i8 %c to i16
  %z = zext i8 %d to i16
  %m = mul i16 %w, %x
  %n = mul i16 %y, %z
  %s = add i16 %n, %m
  ret i16 %s
}
