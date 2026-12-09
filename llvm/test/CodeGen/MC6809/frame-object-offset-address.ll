; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s --check-prefix=O0

; A load, a store or an arithmetic operand at a constant offset into a frame
; object is addressed from the frame (`ldx 4,s`), as the start of the object
; is. The object's address used to be made in an index register first, and
; for a local that took U and its save and restore.

declare void @g(ptr)

; CHECK-LABEL: store_and_load:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    leas -8,s
; CHECK-NEXT:    stx 2,s
; CHECK-NEXT:    ldx 4,s
; CHECK-NEXT:    leas 8,s
; CHECK-NEXT:    rts
; O0-LABEL: store_and_load:
; O0-NOT:      pshs
; O0:          std 2,s
; O0-NEXT:     ldd 4,s
define i16 @store_and_load(i16 %x) {
  %a = alloca [4 x i16]
  %p = getelementptr i16, ptr %a, i16 1
  store volatile i16 %x, ptr %p
  %q = getelementptr i16, ptr %a, i16 2
  %v = load volatile i16, ptr %q
  ret i16 %v
}

; The object's address is still wanted for the call; the load after it
; needs no register kept across the call.
; CHECK-LABEL: load_after_call:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    leas -8,s
; CHECK-NEXT:    leax ,s
; CHECK-NEXT:    lbsr g
; CHECK-NEXT:    ldx 2,s
; CHECK-NEXT:    leas 8,s
; CHECK-NEXT:    rts
define i16 @load_after_call() {
  %a = alloca [4 x i16]
  call void @g(ptr %a)
  %p = getelementptr i16, ptr %a, i16 1
  %v = load i16, ptr %p
  ret i16 %v
}

; An operand of an add.
; CHECK-LABEL: add_operand:
; CHECK:         lbsr g
; CHECK-NOT:     lea{{[xyu]}}
; CHECK:         addd 4,s
define i16 @add_operand(i16 %x) {
  %a = alloca [4 x i16]
  call void @g(ptr %a)
  %p = getelementptr i16, ptr %a, i16 2
  %v = load i16, ptr %p
  %r = add i16 %v, %x
  ret i16 %r
}

; Negative: a large frame. An offset from S past 127 takes two more bytes
; at every access, and a register pointing at the object reaches it with
; none, so the address is still made once.
; CHECK-LABEL: large_frame:
; CHECK:         lea[[P:[yu]]] ,s
; CHECK:         lbsr g
; CHECK-NEXT:    ldx 2,[[P]]
define i16 @large_frame() {
  %pad = alloca [200 x i8]
  %a = alloca [4 x i16]
  call void @g(ptr %pad)
  call void @g(ptr %a)
  %p = getelementptr i16, ptr %a, i16 1
  %v = load i16, ptr %p
  ret i16 %v
}
