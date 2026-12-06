; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; A loop latch stepping two counters, branching on the first one's carry
; (its exit test, x + 1 == 0). The first counter's add is moved down past
; the second's to just before the branch, with the byte add with carry
; whose carry the branch reads, so the branch tests C directly.

; CHECK-LABEL: two_counters:
; CHECK:       leay -1,y
; CHECK:       adda #1
; CHECK-NEXT:  adcb #0
; CHECK-NEXT:  bhs .LBB0_1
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
