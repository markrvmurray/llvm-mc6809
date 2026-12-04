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

; A 32-bit argument passed on, half of it through a direct-page register.
; Loaded first and stored after, the halves were live together, D was busy
; at the direct-page access, and U was kept to carry it. With each load
; moved down to its store, D is free there, so the constant goes in D, U is
; not saved, and D is never pushed round the access (wctomb's shape).
@err = external global i16
declare i16 @h(ptr, i32, ptr)
; CHECK-LABEL: wide_arg:
; CHECK-NOT:   pshs
; CHECK:       lbsr h
; CHECK-NOT:   puls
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

; Two arguments passed on to a call (itoa's shape). Both loaded before
; either was stored, they took D and U; each load is moved down to its
; store, and D carries both.
declare ptr @itoa_impl(i16, ptr, i16)
; CHECK-LABEL: pass_two:
; CHECK-NOT:   pshs
; CHECK:       ldd {{[0-9]+}},s
; CHECK-NEXT:  std ,s
; CHECK-NEXT:  ldd {{[0-9]+}},s
; CHECK-NEXT:  std 2,s
; CHECK-NEXT:  lbsr itoa_impl
; CHECK-NOT:   puls
define ptr @pass_two(i16 %v, ptr %s, i16 %b) {
  %r = call ptr @itoa_impl(i16 %v, ptr %s, i16 %b)
  ret ptr %r
}
