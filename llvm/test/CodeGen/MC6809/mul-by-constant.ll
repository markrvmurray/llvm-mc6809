; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s --check-prefix=M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s --check-prefix=H6309
; RUN: sed 's/^define i16 @mvar(i16 %x, i16 %y) {/define i16 @mvar(i16 %x, i16 %y) optsize {/' %s | llc -mtriple=mc6809 -O2 | FileCheck %s --check-prefix=M6809S

; A 16-bit multiply by a small constant is shifts and adds on the 6809:
; x * 10 is ((x << 2) + x) << 1, x * 7 is (x << 3) - x. A large factor
; stays a call. The 6309 multiplies by any constant with one MULD.

; M6809-LABEL: m10:
; M6809-NOT:   __mulhi3
; M6809:       aslb
; M6809-NEXT:  rola
; M6809-NEXT:  aslb
; M6809-NEXT:  rola
; M6809:       addd
; M6809:       aslb
; M6809-NEXT:  rola
; M6809:       rts
; H6309-LABEL: m10:
; H6309-NOT:   __mulhi3
; H6309:       muld #10
; H6309-NEXT:  tfr w,x
define i16 @m10(i16 %x) {
  %r = mul i16 %x, 10
  ret i16 %r
}

; M6809-LABEL: m7:
; M6809-NOT:   __mulhi3
; M6809:       subd
; M6809:       rts
define i16 @m7(i16 %x) {
  %r = mul i16 %x, 7
  ret i16 %r
}

; Past the shifts and adds, the 6809's three byte MULs in line, with the
; constant's bytes as immediates; a zero high byte needs no product.
; M6809-LABEL: m100:
; M6809-NOT:   __mulhi3
; M6809:       pshs d
; M6809-NEXT:  ldb #100
; M6809-NEXT:  mul
; M6809-NEXT:  stb ,s
; M6809-NEXT:  lda 1,s
; M6809-NEXT:  ldb #100
; M6809-NEXT:  mul
; M6809-NEXT:  adda ,s++
; H6309-LABEL: m100:
; H6309:       muld #100
define i16 @m100(i16 %x) {
  %r = mul i16 %x, 100
  ret i16 %r
}

; A product of two variables: on the 6809 three byte MULs in line, the
; second factor in a direct-page register; on the 6309 MULD, reading the
; second factor where it arrives, on the stack.
; M6809-LABEL: mvar:
; M6809-NOT:   __mulhi3
; M6809:       pshs d
; M6809-NEXT:  ldb <__rs[[R:[0-9]]]lo
; M6809-NEXT:  mul
; M6809-NEXT:  stb ,s
; M6809-NEXT:  lda 1,s
; M6809-NEXT:  ldb <__rs[[R]]hi
; M6809-NEXT:  mul
; M6809-NEXT:  addb ,s
; M6809-NEXT:  stb ,s
; M6809-NEXT:  lda 1,s
; M6809-NEXT:  ldb <__rs[[R]]lo
; M6809-NEXT:  mul
; M6809-NEXT:  adda ,s++
; Optimised for size, the call stays.
; M6809S-LABEL: mvar:
; M6809S:       __mulhi3
; H6309-LABEL: mvar:
; H6309-NOT:   __mulhi3
; H6309:       tfr x,d
; H6309-NEXT:  muld 2,s
; H6309-NEXT:  tfr w,x
define i16 @mvar(i16 %x, i16 %y) {
  %r = mul i16 %y, %x
  ret i16 %r
}
