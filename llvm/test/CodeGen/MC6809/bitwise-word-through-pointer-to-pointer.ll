; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,OS9
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309

; A 16-bit AND, OR or XOR whose operand is read through a pointer that is
; itself read from memory: `a & **pp`. The 6309 has `andd [n,r]`. The 6809
; has no 16-bit bitwise instruction, does the two bytes one at a time, and
; so has nothing to give an indirect operand to: it used to load the pointer
; into Y behind the allocator's back, which lost the caller's Y, and the
; frame pointer where Y is that.

; Y is not touched in a function that has no other use for it.
; CHECK-LABEL: and_through:
; M6809-NOT:   y
; M6809:       andb
; M6809-NEXT:  anda
; M6809-NOT:   y
; M6809:       puls {{.*}}pc
; H6309:       andd [
define i16 @and_through(i16 %a, ptr %pp) {
  %p = load ptr, ptr %pp
  %v = load i16, ptr %p
  %r = and i16 %a, %v
  ret i16 %r
}

; CHECK-LABEL: or_through:
; M6809-NOT:   y
; M6809:       orb
; M6809-NEXT:  ora
; M6809-NOT:   y
; M6809:       puls {{.*}}pc
; H6309:       ord [
define i16 @or_through(i16 %a) {
  %pp = call ptr @get()
  %p = load ptr, ptr %pp
  %v = load i16, ptr %p
  %r = or i16 %v, %a
  ret i16 %r
}

; CHECK-LABEL: xor_through:
; M6809-NOT:   y
; M6809:       eorb
; M6809-NEXT:  eora
; M6809-NOT:   y
; M6809:       puls {{.*}}pc
; H6309:       eord [6,
define i16 @xor_through(i16 %a, ptr %pp) {
  %q = getelementptr ptr, ptr %pp, i16 3
  %p = load ptr, ptr %q
  %v = load i16, ptr %p
  %r = xor i16 %v, %a
  ret i16 %r
}

; With a frame pointer on OS-9 Y is the frame pointer: set once, and not
; written again before it is pulled.
; CHECK-LABEL: and_through_framed:
; OS9:         pshs y
; OS9-NEXT:    leay ,s
; OS9-NOT:     ldy
; OS9-NOT:     leay
; OS9:         andb
; OS9-NEXT:    anda
; OS9-NOT:     ldy
; OS9-NOT:     leay
; OS9:         puls y,pc
define i16 @and_through_framed(i16 %a, ptr %pp) "frame-pointer"="all" {
  %p = load ptr, ptr %pp
  %v = load i16, ptr %p
  %r = and i16 %a, %v
  ret i16 %r
}

declare ptr @get()
