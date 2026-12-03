; RUN: llc -mtriple=mc6809 -O2 -dp-avail=16 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,BARE,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -dp-avail=16 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,BARE,H6309
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -dp-avail=16 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,OS9
; RUN: llc -mtriple=mc6809 -O2 -dp-avail=1 -verify-machineinstrs < %s | FileCheck %s --check-prefix=ONE
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=NONE

; Direct-page allocation: with bytes of direct page on offer (-dp-avail, the
; driver's -mlto-dp), the compiler moves into them the global variables that
; gain most, as if each had been declared __attribute__((directpage)).
;
; It takes a variable only if it is this module's alone and every use of it
; is a whole read or write of an integer or a pointer. Whether the variable
; starts as zero or as a value makes no difference; start-up clears the one
; and copies the other.
;
;   static unsigned char counter;        taken
;   static unsigned int  total = 5;      taken
;   static unsigned long big;            taken: two words on the 6809, one Q on the 6309
;   static unsigned char table[4];       an array: left
;   static unsigned char escaped;        its address is passed on: left
;   static unsigned int  halved;         read a byte at a time: left
;   unsigned char shared;                other modules may use it: left
;   static const unsigned char rom = 9;  constant: left
;   static unsigned char placed;         given a section by its author: left

@counter = internal global i8 0, align 1
@total = internal global i16 5, align 1
@big = internal global i32 0, align 1
@table = internal global [4 x i8] zeroinitializer, align 1
@escaped = internal global i8 0, align 1
@halved = internal global i16 0, align 1
@shared = global i8 0, align 1
@rom = internal constant i8 9, align 1
@placed = internal global i8 0, section ".mine", align 1

declare void @sink(ptr)

define i16 @main() {
; CHECK-LABEL: main:
; BARE-DAG:    <mc6809_8(counter)
; BARE-DAG:    <mc6809_8(total)
; OS9-DAG:     <mc6809_os9_data8(counter)
; OS9-DAG:     <mc6809_os9_data8(total)
; H6309-DAG:   ldq <mc6809_8(big)
; H6309-DAG:   stq <mc6809_8(big)
; M6809-DAG:   <mc6809_8(big)
; M6809-DAG:   <mc6809_8(big+2)
; CHECK-NOT:   _8(table
; CHECK-NOT:   _8(escaped
; CHECK-NOT:   _8(halved
; CHECK-NOT:   _8(shared
; CHECK-NOT:   _8(rom
; CHECK-NOT:   _8(placed
; CHECK-NOT:   __dp_base_addr
; CHECK:       .section .dp.bss
; CHECK:       .section .dp.data
entry:
  %c = load i8, ptr @counter, align 1
  %c1 = add i8 %c, 1
  store i8 %c1, ptr @counter, align 1
  %t = load i16, ptr @total, align 1
  %t1 = add i16 %t, 3
  store i16 %t1, ptr @total, align 1
  %b = load i32, ptr @big, align 1
  %b1 = add i32 %b, 1
  store i32 %b1, ptr @big, align 1
  %i = and i8 %c1, 3
  %ix = zext i8 %i to i16
  %p = getelementptr inbounds [4 x i8], ptr @table, i16 0, i16 %ix
  %e = load i8, ptr %p, align 1
  %e1 = add i8 %e, %c1
  store i8 %e1, ptr %p, align 1
  call void @sink(ptr @escaped)
  %h = load i8, ptr @halved, align 1
  %s = load i8, ptr @shared, align 1
  %r = load i8, ptr @rom, align 1
  %x = add i8 %h, %s
  %y = add i8 %x, %r
  store i8 %y, ptr @placed, align 1
  %z = zext i8 %y to i16
  %ret = add i16 %z, %t1
  ret i16 %ret
}

; One byte on offer: the byte gets it, and the word, which would not fit,
; does not get half.
; ONE-DAG:  <mc6809_8(counter)
; ONE-NOT:  <mc6809_8(total)

; None on offer: nothing moves.
; NONE-NOT: mc6809_8(
; NONE-NOT: .dp.
