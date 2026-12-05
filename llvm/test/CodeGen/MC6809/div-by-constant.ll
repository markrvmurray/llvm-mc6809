; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=H6309
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=M6809
; RUN: sed 's/^define i16 @sdiv7(i16 %x) {/define i16 @sdiv7(i16 %x) optsize {/' %s | llc -mtriple=mc6809 -O2 | FileCheck %s --check-prefix=M6809S
; RUN: llc -mtriple=mc6809 -O2 -mc6809-reciprocal-divides=1 < %s | FileCheck %s --check-prefix=BUDGET1

; On the 6309 a 16-bit divide or remainder by a constant is one DIVQ: the
; dividend in Q (its sign, or zero, in D), the quotient left in W and the
; remainder in D. The 6809 multiplies by the reciprocal, from byte MULs,
; except where the function is optimised for size, where it calls, and only
; for a few divides in each function: past the budget the rest are calls.

; H6309-LABEL: sdiv7:
; H6309:       sexw
; H6309:       divq #7
; H6309-NEXT:  tfr w,x
; M6809-LABEL: sdiv7:
; M6809-NOT:   __divhi3
; M6809:       mul
; M6809S-LABEL: sdiv7:
; M6809S:       __divhi3
define i16 @sdiv7(i16 %x) {
  %r = sdiv i16 %x, 7
  ret i16 %r
}

; H6309-LABEL: urem10:
; H6309:       clrd
; H6309-NEXT:  divq #10
; H6309-NEXT:  tfr d,x
define i16 @urem10(i16 %x) {
  %r = urem i16 %x, 10
  ret i16 %r
}

; A divisor DIVQ cannot take as a signed one is not DIVQ (here the quotient
; is 0 or 1, and a compare).
; H6309-LABEL: udivbig:
; H6309-NOT:   divq
; H6309:       rts
define i16 @udivbig(i16 %x) {
  %r = udiv i16 %x, 40000
  ret i16 %r
}

; So does a variable divisor: it could be zero, and DIVQ would trap.
; H6309-LABEL: udivvar:
; H6309:       __udivhi3
define i16 @udivvar(i16 %x, i16 %y) {
  %r = udiv i16 %x, %y
  ret i16 %r
}

; With a budget of one, one of two divides is a multiply by the reciprocal
; and the other a call.
; BUDGET1-LABEL: twodivs:
; BUDGET1:       mul
; BUDGET1:       __udivhi3
; BUDGET1-NOT:   __udivhi3
; BUDGET1:       rts
define i16 @twodivs(i16 %x, i16 %y) {
  %a = udiv i16 %x, 10
  %b = udiv i16 %y, 10
  %r = add i16 %a, %b
  ret i16 %r
}
