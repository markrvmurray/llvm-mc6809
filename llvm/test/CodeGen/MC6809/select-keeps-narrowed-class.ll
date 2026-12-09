; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; Instructions are selected from the bottom of a block up. The OR with a
; byte in memory narrows its accumulator operand to the registers that OR
; has (A and B); the compare that writes that operand, selected after it,
; used to set the register's class outright to every 8-bit register, and
; the machine verifier refused the function ("Expected a ACC8_AB_SP
; register, but got a ACC8 register").

; CHECK-LABEL: or_flag_with_byte:
; CHECK:         cmpx #5
; CHECK:         ldb #1
; CHECK:         orb [2,s]
; CHECK-NEXT:    andb #1
; CHECK-NEXT:    rts
define i8 @or_flag_with_byte(i16 %a, ptr %p) {
  %c = icmp eq i16 %a, 5
  %z = zext i1 %c to i8
  %v = load i8, ptr %p
  %r = or i8 %v, %z
  %m = and i8 %r, 1
  ret i8 %m
}

; CHECK-LABEL: flag_or_byte:
; CHECK:         cmpx #5
; CHECK:         clrb
; CHECK-NEXT:    orb [2,s]
; CHECK-NEXT:    rts
define i8 @flag_or_byte(i16 %a, ptr %p) {
  %c = icmp eq i16 %a, 5
  %z = zext i1 %c to i8
  %v = load i8, ptr %p
  %r = or i8 %z, %v
  ret i8 %r
}
