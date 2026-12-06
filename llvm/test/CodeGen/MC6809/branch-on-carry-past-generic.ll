; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -mc6809-enable-sink-carry-producers=false < %s | FileCheck %s

; A branch on an add's carry-out, with a second add between them. The
; block is selected bottom-up: when the branch is selected, the second add
; is still generic and declares no flags, but it becomes an add that sets
; the carry. The branch must not test the live carry, which by then is the
; second add's (it took the loop's exit at once); the carry it means is
; kept apart at its add and tested. (Moving the add down to the branch
; first, as is done by default, avoids the case; it is turned off here.)

; CHECK-LABEL: two_counters:
; CHECK:       adca #0
; CHECK-NEXT:  ldb #0
; CHECK-NEXT:  adcb #0
; CHECK-NOT:   {{bhs|bcc|blo|bcs}} .LBB0_1
; CHECK:       {{beq|bne}} .LBB0_1
declare { i16, i1 } @llvm.uadd.with.overflow.i16(i16, i16)
define void @two_counters(ptr %pa, ptr %pb) {
entry:
  br label %loop
loop:
  %a = phi i16 [ -4, %entry ], [ %a.next, %loop ]
  %b = phi i16 [ 256, %entry ], [ %b.next, %loop ]
  %r = call { i16, i1 } @llvm.uadd.with.overflow.i16(i16 %a, i16 1)
  %a.next = extractvalue { i16, i1 } %r, 0
  %done = extractvalue { i16, i1 } %r, 1
  %b.next = add i16 %b, -1
  store volatile i16 %b.next, ptr %pb
  br i1 %done, label %exit, label %loop
exit:
  store i16 %a.next, ptr %pa
  ret void
}
