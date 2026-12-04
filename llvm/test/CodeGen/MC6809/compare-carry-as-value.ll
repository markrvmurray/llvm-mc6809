; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s

; An unsigned comparison's result as a value is the carry after the compare,
; or its opposite: `ldb #0 ; rolb` or `ldb #1 ; sbcb #0`, with no branch.

; CHECK-LABEL: lo16:
; CHECK:       cmpx 2,s
; CHECK-NEXT:  ldb #0
; CHECK-NEXT:  rolb
; CHECK-NOT:   blo
define i16 @lo16(i16 %a, i16 %b) {
  %c = icmp ult i16 %a, %b
  %r = zext i1 %c to i16
  ret i16 %r
}

; CHECK-LABEL: hs16:
; CHECK:       cmpx 2,s
; CHECK-NEXT:  ldb #1
; CHECK-NEXT:  sbcb #0
; CHECK-NOT:   bhs
define i16 @hs16(i16 %a, i16 %b) {
  %c = icmp uge i16 %a, %b
  %r = zext i1 %c to i16
  ret i16 %r
}

; CHECK-LABEL: lo8:
; CHECK:       cmpb 2,s
; CHECK-NEXT:  ldb #0
; CHECK-NEXT:  rolb
define i8 @lo8(i8 %a, i8 %b) {
  %c = icmp ult i8 %a, %b
  %r = zext i1 %c to i8
  ret i8 %r
}

; A signed comparison is not the carry: the diamond stays.
; CHECK-LABEL: lt16:
; CHECK:       blt
define i16 @lt16(i16 %a, i16 %b) {
  %c = icmp slt i16 %a, %b
  %r = zext i1 %c to i16
  ret i16 %r
}
