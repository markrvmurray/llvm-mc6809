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
