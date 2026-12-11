; RUN: llc -O2 -stop-after=instruction-select %s -o - | FileCheck %s

; A word argument that came in X, compared with an accumulator value by a
; fused compare-and-branch. With no call between its arrival and the compare
; it is given the accumulator class outright. With a call between them it
; keeps the index class, where U or Y can hold it across the call, and is
; copied to the accumulator class for the compare: kept in the accumulators,
; it was saved and restored round every call.

; CHECK-LABEL: name: across_call
; CHECK:       %[[N:[0-9]+]]:index16 = COPY $ix
; CHECK:       %[[A:[0-9]+]]:acc16 = COPY %[[N]]
; CHECK-NEXT:  CompareBranch_i16_Reg 13, %{{[0-9]+}}, %[[A]]

; CHECK-LABEL: name: no_call
; CHECK:       %[[M:[0-9]+]]:acc16 = COPY $ix
; CHECK-NOT:   COPY %[[M]]
; CHECK:       CompareBranch_i16_Reg 13, %{{[0-9]+}}, %[[M]]

target datalayout = "e-m:e-p:16:8-p1:8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:8-Fi8-n8:16"
target triple = "mc6809"
declare void @g()
define i16 @across_call(i16 %n) {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %i1, %loop ]
  call void @g()
  %i1 = add i16 %i, 1
  %c = icmp slt i16 %i1, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %i1
}
define i16 @no_call(i16 %n) {
entry:
  br label %loop
loop:
  %i = phi i16 [ 0, %entry ], [ %i1, %loop ]
  %i1 = add i16 %i, 3
  %c = icmp slt i16 %i1, %n
  br i1 %c, label %loop, label %exit
exit:
  ret i16 %i1
}
