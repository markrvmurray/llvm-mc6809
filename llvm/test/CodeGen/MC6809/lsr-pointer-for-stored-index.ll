; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s

; A loop storing a value computed from its index into a stack array. The
; loop strength reducer's own solution steps a pointer and a count:
; `sta ,x+ ; ... ; leay -1,y ; bne`. Judged against a baseline that rates
; the address `buf + i` as if it were a stepped pointer, it used to be
; dropped, keeping code that rebuilds the address from i in D every pass
; with D saved round it. Two things keep it now: the 6809 cost model
; counts such an address add as costing a register while the loop fits in
; four, and a solution is not dropped for a baseline that is not the loop
; as it is, unless it also takes more instructions.

; CHECK-LABEL: fill:
; CHECK:       .LBB0_1:
; CHECK:       sta ,x+
; CHECK:       leay -1,y
; CHECK-NEXT:  bne .LBB0_1
declare void @use(ptr)
define void @fill() {
entry:
  %buf = alloca [192 x i8], align 1
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %a = add i16 %i, 10
  %t = trunc i16 %a to i8
  %v = and i8 %t, 63
  %p = getelementptr i8, ptr %buf, i16 %i
  store i8 %v, ptr %p, align 1
  %inc = add nuw nsw i16 %i, 1
  %done = icmp eq i16 %inc, 192
  br i1 %done, label %exit, label %loop
exit:
  call void @use(ptr %buf)
  ret void
}
