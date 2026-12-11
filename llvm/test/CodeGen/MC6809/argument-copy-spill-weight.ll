; RUN: llc -mtriple=mc6809 -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s

; A value that is only handed to a register (an argument on its way to a
; call) is little slower for being kept in the frame: `ldx ,s` loads it
; straight into the register, a cycle more than `leax ,u`. Such a copy counts
; for nothing when the register allocator weighs who gets a register.
;
; A loop like puts': the stream is passed to each call, and the call goes
; through a pointer read from the stream once. One register is left for the
; two. The pointer has it, and the stream is loaded from the frame:
;
; CHECK-LABEL: each:
; CHECK:         ldu 3,x
; CHECK:         ldb ,y+
; CHECK:         ldx ,s
; CHECK-NEXT:    jsr ,u
;
; The same built for size and speed both (-Os):
;
; CHECK-LABEL: each_size:
; CHECK:         ldu 3,x
; CHECK:         ldb ,y+
; CHECK:         ldx ,s
; CHECK-NEXT:    jsr ,u
;
; Where nothing but size is asked for (-Oz) the copy weighs what any use
; does: the value in the frame is a byte more at such a use, and a store to
; put it there. The stream has the register, and the call is through the
; frame:
;
; CHECK-LABEL: each_minsize:
; CHECK:         ldu out
; CHECK:         ldb ,y+
; CHECK:         leax ,u
; CHECK-NEXT:    jsr [,s]

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@out = external global ptr

define i16 @each(ptr %s) {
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

define i16 @each_size(ptr %s) optsize {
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

define i16 @each_minsize(ptr %s) minsize optsize {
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
