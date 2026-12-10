; RUN: llc -O2 -filetype=obj -o %t.plain.o %s
; RUN: opt -passes=debugify %s | llc -O2 -filetype=obj -o %t.debug.o
; RUN: llvm-objdump -d -r %t.plain.o | grep -v "file format" > %t.plain.txt
; RUN: llvm-objdump -d -r %t.debug.o | grep -v "file format" > %t.debug.txt
; RUN: diff %t.plain.txt %t.debug.txt
; RUN: llc -O2 -asm-verbose=false < %s | FileCheck %s

; Debug information must not change the code. Each value here is given a
; debug value (debugify) and the code compared with the code without.
;
; An add whose carry is branched on is moved down to its branch, past what
; stands between them, so that the carry goes from one to the other in C.
; A debug value of the sum counted as a user that could not move, and the
; add stayed: the carry was made into a byte (`ldb #0 ; adcb #0`), kept in
; the frame, and tested at the branch.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare {i16, i1} @llvm.uadd.with.overflow.i16(i16, i16)
declare void @g(i16)

; CHECK-LABEL: f:
; CHECK:         std ,u
; CHECK-NEXT:    tfr x,d
; CHECK-NEXT:    addd 6,s
; CHECK-NEXT:    bhs .LBB0_2
define i16 @f(i16 %a, i16 %b, ptr %p) {
entry:
  %r = call {i16, i1} @llvm.uadd.with.overflow.i16(i16 %a, i16 %b)
  %s = extractvalue {i16, i1} %r, 0
  %c = extractvalue {i16, i1} %r, 1
  %v = load i16, ptr %p, align 1
  %w = xor i16 %v, 1
  store i16 %w, ptr %p, align 1
  br i1 %c, label %over, label %done

over:
  call void @g(i16 %s)
  br label %done

done:
  ret i16 %s
}
