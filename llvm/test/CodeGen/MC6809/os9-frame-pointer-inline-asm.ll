; RUN: not llc -global-isel -global-isel-abort=1 -mtriple=mc6809-unknown-os9 -O2 < %s 2>&1 | FileCheck %s

; On OS-9 a function's frame pointer, where it has one, is Y. Inline
; assembly that is given a value in Y, or says that it destroys Y, would
; leave such a function unable to find its frame: it is refused. In a
; function without a frame pointer Y is a register like another.

target triple = "mc6809-unknown-os9"

declare void @take(ptr)

; CHECK:     error: {{.*}}inline assembly that uses Y in a function with a frame pointer on OS-9, where Y is the frame pointer
; CHECK:     error: {{.*}}inline assembly that uses Y in a function with a frame pointer on OS-9, where Y is the frame pointer
; CHECK-NOT: error:
define void @given_in_y(i16 %n) {
  %buf = alloca i8, i16 %n
  call void asm sideeffect "leay 1,y", "{y}"(i16 %n)
  call void @take(ptr %buf)
  ret void
}

define void @destroys_y(i16 %n) {
  %buf = alloca i8, i16 %n
  call void asm sideeffect "ldy #0", "~{y}"()
  call void @take(ptr %buf)
  ret void
}

define void @given_in_x(i16 %n) {
  %buf = alloca i8, i16 %n
  call void asm sideeffect "leax 1,x", "{x}"(i16 %n)
  call void @take(ptr %buf)
  ret void
}

define void @no_frame_pointer(i16 %n) {
  call void asm sideeffect "leay 1,y", "{y}"(i16 %n)
  ret void
}
