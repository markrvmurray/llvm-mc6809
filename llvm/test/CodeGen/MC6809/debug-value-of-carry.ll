; RUN: llc -O2 -verify-machineinstrs -filetype=obj -o %t.plain.o %s
; RUN: opt -passes=debugify %s | llc -O2 -verify-machineinstrs -filetype=obj -o %t.debug.o
; RUN: llvm-objdump -d -r %t.plain.o | grep -v "file format" > %t.plain.txt
; RUN: llvm-objdump -d -r %t.debug.o | grep -v "file format" > %t.debug.txt
; RUN: diff %t.plain.txt %t.debug.txt
; RUN: llc -O2 -asm-verbose=false < %s | FileCheck %s

; Debug information must not change the code, nor stop the compiler. Each
; value here is given a debug value (debugify) and the code compared with
; the code without.
;
; The carry out of the add goes to the branch in C, not in a register, and
; the register that stands for it in the compiler may appear in no explicit
; operand. A debug value of the carry (`_Bool c = __builtin_add_overflow(a,
; b, &s);` with `-g`) named it, and the compiler stopped: "PHANTOM_CARRY
; physreg in EXPLICIT operand". Such a debug value has no location.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare {i32, i1} @llvm.uadd.with.overflow.i32(i32, i32)
declare void @g()

; CHECK-LABEL: f:
; CHECK:         adca
; CHECK-NEXT:    sta ,s
; CHECK-NEXT:    bhs .LBB0_2
define i32 @f(i32 %a, i32 %b) {
entry:
  %r = call {i32, i1} @llvm.uadd.with.overflow.i32(i32 %a, i32 %b)
  %c = extractvalue {i32, i1} %r, 1
  %s = extractvalue {i32, i1} %r, 0
  br i1 %c, label %over, label %done

over:
  call void @g()
  br label %done

done:
  ret i32 %s
}
