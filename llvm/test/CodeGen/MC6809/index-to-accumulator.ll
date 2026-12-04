; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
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

; Three stacked arguments for a call: one passes through a direct-page
; register while D is free, and the constant goes in D as well.
declare i16 @g(ptr, i16, i16, ptr)
; CHECK-LABEL: three_args:
; CHECK-NOT:   pshs u
; CHECK:       lbsr g
; CHECK-NOT:   puls u
define i16 @three_args(ptr %s, i16 %a, i16 %b) {
  %r = call i16 @g(ptr %s, i16 %b, i16 %a, ptr null)
  ret i16 %r
}

; A 32-bit argument passed on: the low half is loaded into a direct-page
; register while D holds the high half. With U saved, a later pass carries
; that half in U; moving the constant out of U would leave D to be pushed
; and pulled round it instead, costlier than the save (wctomb's shape).
@err = external global i16
declare i16 @h(ptr, i32, ptr)
; M6809-LABEL: wide_arg:
; M6809:       pshs u
; M6809:       ldu
; M6809:       tfr u,d
define i16 @wide_arg(ptr %s, i32 %w) {
  %r = call i16 @h(ptr %s, i32 %w, ptr null)
  %c = icmp eq i16 %r, -1
  br i1 %c, label %t, label %e
t:
  store i16 138, ptr @err, align 1
  br label %e
e:
  ret i16 %r
}
