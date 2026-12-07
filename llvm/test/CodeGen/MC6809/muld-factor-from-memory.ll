; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; The 6309's MULD reads its second factor from memory. A factor loaded only
; for the multiply is read where it is (`muld 2,s`, `muld 6,u`), and the
; other factor goes in D, instead of the loaded one in D and the other
; stored to a direct-page register for `muld <__rs0`.

; CHECK-LABEL: mul_arg:
; CHECK:       tfr x,d
; CHECK-NEXT:  muld 2,s
; CHECK-NEXT:  tfr w,x
define i16 @mul_arg(i16 %a, i16 %b) {
  %m = mul i16 %a, %b
  ret i16 %m
}

; The loaded factor is the first operand: the factors are exchanged.
; CHECK-LABEL: mul_loaded_first:
; CHECK:       tfr x,d
; CHECK-NEXT:  muld 6,{{[xyu]}}
; CHECK-NEXT:  tfr w,x
define i16 @mul_loaded_first(i16 %a, ptr %p) {
  %q = getelementptr inbounds i16, ptr %p, i16 3
  %v = load i16, ptr %q, align 1
  %m = mul i16 %v, %a
  ret i16 %m
}
