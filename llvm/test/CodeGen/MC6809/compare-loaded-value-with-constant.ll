; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; A value loaded from memory and compared with a constant, the result kept
; as a value, is loaded and compared with an immediate; against zero the
; load's own flags answer. The constant used to be loaded and memory
; compared with it: `clrb ; cmpb ,x`, and for a local `cmpb 3,u` with U
; set up, saved and restored to reach it.

; CHECK-LABEL: byte_is_zero:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb ,x
; CHECK-NEXT:    beq
define i1 @byte_is_zero(ptr %p) {
  %v = load i8, ptr %p
  %c = icmp eq i8 %v, 0
  ret i1 %c
}

; CHECK-LABEL: byte_is_five:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb 3,x
; CHECK-NEXT:    cmpb #5
; CHECK-NEXT:    beq
define i1 @byte_is_five(ptr %p) {
  %q = getelementptr i8, ptr %p, i16 3
  %v = load i8, ptr %q
  %c = icmp eq i8 %v, 5
  ret i1 %c
}

declare void @g(ptr)

; CHECK-LABEL: local_byte_is_zero:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    leas -4,s
; CHECK-NEXT:    leax ,s
; CHECK-NEXT:    lbsr g
; CHECK-NEXT:    ldb 3,s
; CHECK-NEXT:    beq
define i1 @local_byte_is_zero() {
  %a = alloca [4 x i8]
  call void @g(ptr %a)
  %q = getelementptr i8, ptr %a, i16 3
  %v = load i8, ptr %q
  %c = icmp eq i8 %v, 0
  ret i1 %c
}

; Two loaded values still compare one in a register with the other in
; memory.
; CHECK-LABEL: two_bytes_equal:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldb [2,s]
; CHECK-NEXT:    cmpb ,x
define i1 @two_bytes_equal(ptr %p, ptr %q) {
  %v = load i8, ptr %p
  %w = load i8, ptr %q
  %c = icmp eq i8 %v, %w
  ret i1 %c
}
