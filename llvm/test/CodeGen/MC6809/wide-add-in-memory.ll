; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; A 32- or 64-bit add or subtract on a value in memory is done a word at a
; time: each word is loaded, operated on and stored before the next is
; touched, with the carry going from one to the next. Nothing is kept in a
; direct-page register or spilled a byte at a time, and D is never saved.

; CHECK-LABEL: dec32:
; CHECK:       ldd 2,x
; CHECK-NEXT:  addd #-1
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  ldd ,x
; CHECK-NEXT:  adcb #-1
; CHECK-NEXT:  adca #-1
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  rts
define void @dec32(ptr %p) {
  %v = load i32, ptr %p, align 1
  %d = add i32 %v, -1
  store i32 %d, ptr %p, align 1
  ret void
}

; The operand comes from the argument slots, which the stores cannot reach.
; CHECK-LABEL: add32:
; CHECK:       ldd 2,x
; CHECK-NEXT:  addd 4,s
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  ldd ,x
; CHECK-NEXT:  adcb 3,s
; CHECK-NEXT:  adca 2,s
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  rts
define void @add32(ptr %p, i32 %v) {
  %a = load i32, ptr %p, align 1
  %s = add i32 %a, %v
  store i32 %s, ptr %p, align 1
  ret void
}

; CHECK-LABEL: sub32:
; CHECK:       ldd 2,x
; CHECK-NEXT:  subd 4,s
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  ldd ,x
; CHECK-NEXT:  sbcb 3,s
; CHECK-NEXT:  sbca 2,s
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  rts
define void @sub32(ptr %p, i32 %v) {
  %a = load i32, ptr %p, align 1
  %s = sub i32 %a, %v
  store i32 %s, ptr %p, align 1
  ret void
}

; Four words.
; CHECK-LABEL: inc64:
; CHECK:       ldd 6,x
; CHECK-NEXT:  addd #1
; CHECK-NEXT:  std 6,x
; CHECK-NEXT:  ldd 4,x
; CHECK-NEXT:  adcb #0
; CHECK-NEXT:  adca #0
; CHECK-NEXT:  std 4,x
; CHECK-NEXT:  ldd 2,x
; CHECK-NEXT:  adcb #0
; CHECK-NEXT:  adca #0
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  ldd ,x
; CHECK-NEXT:  adcb #0
; CHECK-NEXT:  adca #0
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  rts
define void @inc64(ptr %p) {
  %v = load i64, ptr %p, align 1
  %d = add i64 %v, 1
  store i64 %d, ptr %p, align 1
  ret void
}

; The other operand is read through a second pointer, which may point at
; the first: every word of it is read before any word of the result is
; stored, so no load is moved below a store.
; CHECK-LABEL: add_through_pointers:
; CHECK:       ldd 2,u
; CHECK:       ldd ,u
; CHECK-NOT:   ,u
; CHECK:       std 2,x
; CHECK-NOT:   ,u
; CHECK:       std ,x
define void @add_through_pointers(ptr %p, ptr %q) {
  %a = load i32, ptr %p, align 1
  %b = load i32, ptr %q, align 1
  %s = add i32 %a, %b
  store i32 %s, ptr %p, align 1
  ret void
}

; A volatile word is stored where the source says, after the whole sum.
; CHECK-LABEL: add_volatile:
; CHECK:       adcb
; CHECK-NEXT:  adca
; CHECK:       std 2,x
; CHECK:       std ,x
define void @add_volatile(ptr %p) {
  %a = load volatile i32, ptr %p, align 1
  %s = add i32 %a, 7
  store volatile i32 %s, ptr %p, align 1
  ret void
}
