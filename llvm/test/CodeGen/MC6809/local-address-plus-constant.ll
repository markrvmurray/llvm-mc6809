; RUN: llc -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s

; The address of a place inside a local (`&buf[7]`, `p.name`) is one LEA off
; the stack pointer, `leax 7,s`: the place's offset goes with the local's.
; It was the local's address and then an add (`leax ,s ; leax 7,x`), and a
; local with two such places had its address kept in U for both.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare void @use(ptr)
declare void @use2(ptr, ptr)

; CHECK-LABEL: inside:
; CHECK:         leas -16,s
; CHECK-NEXT:    leax 7,s
; CHECK-NEXT:    lbsr use
; CHECK-NEXT:    leas 16,s
; CHECK-NEXT:    rts
define void @inside() {
entry:
  %buf = alloca [16 x i8], align 1
  %p = getelementptr inbounds i8, ptr %buf, i16 7
  call void @use(ptr %p)
  ret void
}

; A struct with two members passed on: each address is made from S where it
; is wanted, no register holds the struct's address across the first call,
; and so none is saved.
; CHECK-LABEL: members:
; CHECK:         leas -16,s
; CHECK-NEXT:    stx ,s
; CHECK-NEXT:    leax 2,s
; CHECK-NEXT:    lbsr use
; CHECK-NEXT:    leax 14,s
; CHECK-NEXT:    lbsr use
; CHECK-NEXT:    leas 16,s
; CHECK-NEXT:    rts
define void @members(i16 %k) {
entry:
  %p = alloca [16 x i8], align 1
  store i16 %k, ptr %p, align 1
  %name = getelementptr inbounds nuw i8, ptr %p, i16 2
  call void @use(ptr nonnull %name)
  %z = getelementptr inbounds nuw i8, ptr %p, i16 14
  call void @use(ptr nonnull %z)
  ret void
}

; Two places at once, the second passed on the stack: the local is below the
; two bytes of the outgoing argument, so the places are at 3+2 and 9+2.
; CHECK-LABEL: two_places:
; CHECK-NOT:     lea{{[xyu]}} ,s
; CHECK-NOT:     addd
; CHECK-DAG:     leax 5,s
; CHECK-DAG:     lea{{[yu]}} 11,s
; CHECK:         lbsr use2
define void @two_places() {
entry:
  %buf = alloca [16 x i8], align 1
  %p = getelementptr inbounds i8, ptr %buf, i16 3
  %q = getelementptr inbounds i8, ptr %buf, i16 9
  call void @use2(ptr %p, ptr %q)
  ret void
}

; In a large frame, where an offset from S is two bytes more than a small
; one from a register, a local whose own address is wanted as well has the
; place reached from that: `leau 8,u`, not `leax 308,s`.
; CHECK-LABEL: large_frame:
; CHECK:         leau 300,s
; CHECK:         lbsr use
; CHECK-NEXT:    leau 8,u
; CHECK-NOT:     308,s
; CHECK:         lbsr use
define void @large_frame() {
entry:
  %buf = alloca [16 x i8], align 1
  %pad = alloca [300 x i8], align 1
  call void @use(ptr %pad)
  call void @use(ptr %buf)
  %p = getelementptr inbounds i8, ptr %buf, i16 8
  call void @use(ptr %p)
  ret void
}
