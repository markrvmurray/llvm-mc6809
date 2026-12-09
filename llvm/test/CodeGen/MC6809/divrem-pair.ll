; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s --check-prefix=HD
; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s --check-prefix=M09

; A quotient and a remainder of the same operands are one G_SDIVREM or
; G_UDIVREM after the combiner. On the 6309, by a constant DIVQ takes, that
; is one DIVQ, whose W is the quotient and D the remainder. Otherwise the
; quotient is made as it would be alone and the remainder is x - q * y: one
; divide, never two.

define i16 @sboth(i16 %x, ptr %r) {
; HD-LABEL: sboth:
; HD: divq #100
; HD-NOT: divq
  %q = sdiv i16 %x, 100
  %m = srem i16 %x, 100
  store i16 %m, ptr %r
  ret i16 %q
}

define i16 @uboth(i16 %x, ptr %r) {
; HD-LABEL: uboth:
; HD: divq #10
; HD-NOT: divq
  %m = urem i16 %x, 10
  %q = udiv i16 %x, 10
  store i16 %m, ptr %r
  ret i16 %q
}

define i16 @vboth(i16 %x, i16 %y, ptr %r) {
; HD-LABEL: vboth:
; HD: lbsr __divhi3
; HD-NOT: __modhi3
; HD: muld
; M09-LABEL: vboth:
; M09: lbsr __divhi3
; M09-NOT: __modhi3
  %q = sdiv i16 %x, %y
  %m = srem i16 %x, %y
  store i16 %m, ptr %r
  ret i16 %q
}

define i32 @lboth(i32 %x, i32 %y, ptr %r) {
; HD-LABEL: lboth:
; HD: lbsr __udivsi3
; HD-NOT: __umodsi3
; M09-LABEL: lboth:
; M09: lbsr __udivsi3
; M09-NOT: __umodsi3
  %q = udiv i32 %x, %y
  %m = urem i32 %x, %y
  store i32 %m, ptr %r
  ret i32 %q
}
