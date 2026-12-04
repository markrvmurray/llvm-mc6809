; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; A 32-bit add of a value kept in direct-page registers. Each byte of the
; second operand was extracted into A or B, spilled to the stack and read
; back; the operations now read the bytes where they are, the low pair as
; one `addd`, and the function needs no frame.
;   void u_alias(uint32_t *a, uint32_t *b) { *a += *b; }
; (*b is read before *a is written: the two may overlap.)

; CHECK-LABEL: u_alias:
; CHECK-NOT:   leas
; CHECK:       ldd 2,x
; CHECK-NEXT:  addd <__rs{{[0-9]}}
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  ldd ,x
; CHECK-NEXT:  adcb <__rs{{[0-9]}}lo
; CHECK-NEXT:  adca <__rs{{[0-9]}}hi
; CHECK-NEXT:  std ,x
; CHECK-NOT:   ,s
; CHECK:       puls u,pc
define void @u_alias(ptr %a, ptr %b) {
  %vb = load i32, ptr %b, align 1
  %va = load i32, ptr %a, align 1
  %s = add i32 %va, %vb
  store i32 %s, ptr %a, align 1
  ret void
}
