; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309

; A long shifted right by 31 is its sign: every bit of the result a copy of
; it, or the one bit at the bottom. Both come from the top byte alone. It
; is how a compare is turned into a number without a branch (the C
; library's isinf and isnan end with one), and each was a call to
; __ashrsi3 or __lshrsi3 with the long passed in memory.

define i32 @sign_of(i32 %x) {
; CHECK-LABEL: sign_of:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 2,s
; CHECK-NEXT:    sex
; CHECK-NOT:     lbsr
; M6809:         std 2,x
; M6809-NEXT:    std ,x
; H6309:         stq ,x
; CHECK-NEXT:    rts
  %s = ashr i32 %x, 31
  ret i32 %s
}

define i32 @top_bit(i32 %x) {
; CHECK-LABEL: top_bit:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 2,s
; CHECK-NEXT:    lsrb
; CHECK-NOT:     lbsr
; CHECK:         rts
  %s = lshr i32 %x, 31
  ret i32 %s
}

define i16 @is_negative(i32 %x) {
; CHECK-LABEL: is_negative:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 2,s
; CHECK-NEXT:    lsrb
; CHECK-NOT:     lbsr
; CHECK:         tfr d,x
; CHECK-NEXT:    rts
  %s = lshr i32 %x, 31
  %t = trunc i32 %s to i16
  ret i16 %t
}

; Any other amount that is not a whole number of bytes is still the
; library's.
define i32 @by_thirty(i32 %x) {
; CHECK-LABEL: by_thirty:
; CHECK:         lbsr __ashrsi3
  %s = ashr i32 %x, 30
  ret i32 %s
}
