; RUN: llc -O2 -filetype=obj -o %t.plain.o %s
; RUN: opt -passes=debugify %s | llc -O2 -filetype=obj -o %t.debug.o
; RUN: llvm-objdump -d -r %t.plain.o | grep -v "file format" > %t.plain.txt
; RUN: llvm-objdump -d -r %t.debug.o | grep -v "file format" > %t.debug.txt
; RUN: diff %t.plain.txt %t.debug.txt
; RUN: llc -O2 -asm-verbose=false < %s | FileCheck %s

; Debug information must not change the code. Each value here is given a
; debug value (debugify) and the code compared with the code without.
;
; The byte is read by the instruction that adds it, through a pointer
; stepped by that read (`addb ,y+`). A debug value of the pointer, between
; the load and the step, counted as a reader of the register, and the read
; and the step stayed apart.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: hash:
; CHECK:         addb ,y+
define i32 @hash(ptr %key, i16 %len) {
entry:
  %none = icmp eq i16 %len, 0
  br i1 %none, label %done, label %loop

loop:
  %h = phi i32 [ %sum, %loop ], [ 0, %entry ]
  %p = phi ptr [ %q, %loop ], [ %key, %entry ]
  %n = phi i16 [ %dec, %loop ], [ %len, %entry ]
  %dec = add i16 %n, -1
  %mul = mul i32 %h, 33
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %c = load i8, ptr %p, align 1
  %wide = zext i8 %c to i32
  %sum = add i32 %mul, %wide
  %last = icmp eq i16 %dec, 0
  br i1 %last, label %done, label %loop

done:
  %r = phi i32 [ 0, %entry ], [ %sum, %loop ]
  ret i32 %r
}
