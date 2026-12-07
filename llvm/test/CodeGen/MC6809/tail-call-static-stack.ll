; RUN: llc -mtriple=mc6809 -O2 -mc6809-static-stack-dp-avail=0 %s -o - | FileCheck %s

; A static frame is taken only by a function that makes no calls. A call made
; as a jump is still a call for this purpose: the function that ends in one
; keeps the dynamic frame it would have with an ordinary call.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"

declare i16 @sink(i16)

; CHECK-LABEL: ender:
; CHECK-NOT:     _sstk
; CHECK:         lbra sink
define internal i16 @ender(ptr %p, i16 %n) noinline norecurse {
entry:
  %a = alloca [8 x i16]
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %i.next, %loop ]
  %s = phi i16 [ 0, %entry ], [ %s.next, %loop ]
  %m = and i16 %i, 7
  %slot = getelementptr [8 x i16], ptr %a, i16 0, i16 %m
  %src = getelementptr i16, ptr %p, i16 %i
  %v = load i16, ptr %src
  store volatile i16 %v, ptr %slot
  %w = load volatile i16, ptr %slot
  %s.next = add i16 %s, %w
  %i.next = add i16 %i, 1
  %done = icmp eq i16 %i.next, %n
  br i1 %done, label %exit, label %loop
exit:
  %r = tail call i16 @sink(i16 %s.next)
  ret i16 %r
}

define i16 @main(ptr %p, i16 %n) norecurse {
  %r = call i16 @ender(ptr %p, i16 %n)
  ret i16 %r
}
