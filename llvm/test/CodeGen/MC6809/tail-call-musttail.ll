; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -mc6809-tail-calls=0 < %s | FileCheck %s
;
; `musttail` is honoured wherever the call can be made as a jump, with or
; without optimisation, and whatever the switch for ordinary tail calls says.

declare i16 @g3(i16, i16, i16)

; CHECK-LABEL: must:
; CHECK-NOT:   lbsr
; CHECK:       lbra g3
define i16 @must(i16 %a, i16 %b, i16 %c) {
  %r = musttail call i16 @g3(i16 %a, i16 %b, i16 %c)
  ret i16 %r
}

; Arguments exchanged: each is written over the other's slot, after both
; are read.
; CHECK-LABEL: must_exchange:
; CHECK-NOT:   lbsr
; CHECK:       lbra g3
define i16 @must_exchange(i16 %a, i16 %b, i16 %c) {
  %r = musttail call i16 @g3(i16 %a, i16 %c, i16 %b)
  ret i16 %r
}

declare void @gv()

; Through a pointer that had to be kept over a call. Left to itself the
; compiler makes this an ordinary call, which is shorter; asked, it jumps.
; CHECK-LABEL: must_indirect:
; CHECK-NOT:   jsr
; CHECK:       tfr d,pc
define void @must_indirect(ptr %f) {
  call void @gv()
  musttail call void %f(ptr %f)
  ret void
}
