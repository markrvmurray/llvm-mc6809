; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309

; Two 16-bit values are live together beside the pointer in X: one more than
; the index registers have room for. The one used least stays in the
; accumulator bank and the other is kept in an index register, so neither is
; shuttled through a direct-page register or the stack to free D.
;
; On the 6309 D and W hold both, and neither is moved to an index register
; (which the function would have to save and restore).

define void @fill(ptr %p, i16 %a, i16 %b) {
; CHECK-LABEL: fill:
; CHECK-NOT:     __rs
; M6809:         ldd 4,s
; M6809-NEXT:    ldu 6,s
; M6809-NEXT:    std ,x
; M6809-NEXT:    stu 2,x
; M6809-NEXT:    stu 4,x
; M6809-NEXT:    stu 6,x
; H6309-NOT:     pshs
; H6309:         ldd 2,s
; H6309-NEXT:    ldw 4,s
; H6309-NEXT:    std ,x
; H6309-NEXT:    stw 2,x
; H6309-NEXT:    stw 4,x
; H6309-NEXT:    stw 6,x
; H6309-NEXT:    rts
; CHECK:       .Lfunc_end0:
entry:
  store i16 %a, ptr %p, align 1
  %q = getelementptr inbounds i8, ptr %p, i16 2
  store i16 %b, ptr %q, align 1
  %r = getelementptr inbounds i8, ptr %p, i16 4
  store i16 %b, ptr %r, align 1
  %s = getelementptr inbounds i8, ptr %p, i16 6
  store i16 %b, ptr %s, align 1
  ret void
}

; The old value is handed back while the new one is stored.
define i16 @exchange(ptr %p, i16 %new) {
; CHECK-LABEL: exchange:
; CHECK-NOT:     __rs
; H6309-NOT:     pshs
; H6309:         ldd 2,s
; H6309-NEXT:    ldw ,x
; H6309-NEXT:    std ,x
; H6309-NEXT:    tfr w,x
; H6309-NEXT:    rts
; CHECK:       .Lfunc_end1:
entry:
  %old = load i16, ptr %p, align 1
  store i16 %new, ptr %p, align 1
  ret i16 %old
}
