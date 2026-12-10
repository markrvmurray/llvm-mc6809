; RUN: llc -O2 -filetype=obj -o %t.plain.o %s
; RUN: opt -passes=debugify %s | llc -O2 -filetype=obj -o %t.debug.o
; RUN: llvm-objdump -d -r %t.plain.o | grep -v "file format" > %t.plain.txt
; RUN: llvm-objdump -d -r %t.debug.o | grep -v "file format" > %t.debug.txt
; RUN: diff %t.plain.txt %t.debug.txt
; RUN: llc -O2 -asm-verbose=false < %s | FileCheck %s

; Debug information must not change the code. Each value here is given a
; debug value (debugify) and the code compared with the code without.
;
; A sign extension from 32 bits to 64 is a compare and a branch. Written
; inside the sequence that sets up a call, it is made after the call
; instead, when nothing in the sequence uses it. The search for the end of
; the sequence ran on to the end of any later call's sequence, so an
; extension that was inside none moved below the next call in its block,
; unless something used it first, and a debug value counted as a use: the
; extension was made above the call with debug information and below it
; without. It moves only out of a sequence it is in, and only instructions
; count as uses.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare void @g(ptr)

; CHECK-LABEL: f:
; CHECK:         negb
; CHECK-NEXT:    stb ,s
; CHECK-NEXT:    lbsr g
; CHECK-NEXT:    ldb ,s
define i64 @f(i32 %a, ptr %p) {
entry:
  %w = sext i32 %a to i64
  call void @g(ptr %p)
  ret i64 %w
}
