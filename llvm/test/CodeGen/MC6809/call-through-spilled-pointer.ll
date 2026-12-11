; RUN: llc -mtriple=mc6809 -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s

; A pointer that is called through and has gone to the frame is called where
; it is, `jsr [,s]`: the register allocator's spiller folds the slot into the
; call. Reloaded instead, it wants an index register at the call, with X
; holding an argument and Y the string: the reload took U from the stream,
; which then went to the frame as well, and U was saved for nothing.
;
; A loop like puts': the stream is passed to each call, and the call goes
; through a pointer read from the stream once. One register is left for the
; two. Built for size the stream has it, here and after the loop; the pointer
; is the only thing in the frame.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@out = external global ptr

; CHECK-LABEL: each:
; CHECK:         pshs u,y,d
; CHECK:         ldu out
; CHECK-NEXT:    ldx 3,u
; CHECK-NEXT:    stx ,s
; CHECK:         ldb ,y+
; CHECK:         {{tfr u,x|leax ,u}}
; CHECK-NEXT:    jsr [,s]
; CHECK-NOT:     ,s
; CHECK:         orb 2,u
; CHECK-NEXT:    stb 2,u
; CHECK-NOT:     ,s
; CHECK:         leas 2,s
; CHECK-NEXT:    puls u,y,pc
define i16 @each(ptr %s) minsize optsize {
entry:
  %f = load ptr, ptr @out, align 1
  %putp = getelementptr inbounds i8, ptr %f, i16 3
  %put = load ptr, ptr %putp, align 1
  br label %loop
loop:
  %p = phi ptr [ %s, %entry ], [ %q, %body ]
  %c = load i8, ptr %p, align 1
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %end = icmp eq i8 %c, 0
  br i1 %end, label %done, label %body
body:
  %r = call i16 %put(i8 %c, ptr %f)
  %bad = icmp slt i16 %r, 0
  br i1 %bad, label %fail, label %loop
done:
  ret i16 0
fail:
  %flp = getelementptr inbounds i8, ptr %f, i16 2
  %fl = load i8, ptr %flp, align 1
  %fl2 = or i8 %fl, 4
  store i8 %fl2, ptr %flp, align 1
  ret i16 -1
}
