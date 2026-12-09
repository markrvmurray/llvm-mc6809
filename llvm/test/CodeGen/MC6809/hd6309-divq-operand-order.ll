; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -stop-after=instruction-select < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=ASM

; DIVQ takes its dividend in D (high half) and W (low half). The scheduler
; keeps both copies by the divide, in the order they are selected: W first,
; so that a dividend just computed in D is moved out of it (tfr d,w) before
; D is cleared, and not saved in a direct-page register and loaded again.

; CHECK-LABEL: name: by_seven
; CHECK:       $aw = COPY
; CHECK-NEXT:  $ad = COPY
; CHECK-NEXT:  DIVQ_Imm 7
define i16 @by_seven(i16 %a) {
  %q = udiv i16 %a, 7
  ret i16 %q
}

; ASM-LABEL: product_by_seven:
; ASM:       mul
; ASM-NEXT:  tfr d,w
; ASM-NEXT:  clrd
; ASM-NEXT:  divq #7
define i16 @product_by_seven(i8 %a, i8 %b) {
  %x = zext i8 %a to i16
  %y = zext i8 %b to i16
  %m = mul i16 %x, %y
  %q = udiv i16 %m, 7
  ret i16 %q
}
