; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; A 16-bit value that is only loaded, stored, compared or stepped is banked
; as an index value; with X taken it went to U, which then had to be saved.
; When D is free wherever the value lives, it is kept in D and U is not
; saved.

%struct.s = type { i8, i16 }
@gv = global i16 0

; CHECK-LABEL: inc_field16:
; CHECK-NOT:   pshs
; CHECK:       ldd 1,x
; CHECK-NEXT:  addd #1
; CHECK-NEXT:  std 1,x
; CHECK-NEXT:  rts
define void @inc_field16(ptr %p) {
  %f = getelementptr inbounds nuw i8, ptr %p, i16 1
  %v = load i16, ptr %f, align 1
  %w = add i16 %v, 1
  store i16 %w, ptr %f, align 1
  ret void
}

; CHECK-LABEL: store2:
; CHECK-NOT:   pshs
; CHECK:       ldd 2,s
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  std 2,x
; CHECK-NEXT:  std gv
; CHECK-NEXT:  rts
define void @store2(ptr %p, i16 %v) {
  store i16 %v, ptr %p, align 1
  %q = getelementptr inbounds nuw i8, ptr %p, i16 2
  store i16 %v, ptr %q, align 1
  store i16 %v, ptr @gv, align 1
  ret void
}

; The value lives across a call, which D does not survive: it stays in a
; saved index register.
declare void @f()
; CHECK-LABEL: across_call:
; CHECK:       pshs
; CHECK:       lbsr f
; CHECK-NEXT:  st{{[uy]}} ,{{[uy]}}
define void @across_call(ptr %p, ptr %q) {
  %v = load i16, ptr %q, align 1
  call void @f()
  store i16 %v, ptr %p, align 1
  ret void
}
