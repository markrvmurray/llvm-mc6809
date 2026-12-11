; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; A comparison whose result is used in another block is copied into that
; block by the pass that prepares IR for selection: keeping the flags' worth
; of a result in a register costs more than comparing again. A floating-point
; comparison is a call, and the copy was a second call with the same
; operands. Here the result is tested in the first block and printed in the
; second, as an inlined checking function leaves it; the compare routine is
; called once.

declare void @report(i16)

define i16 @differs(double %a, double %b, i1 %want) {
; CHECK-LABEL: differs:
; CHECK:         __eqdf2
; CHECK-NOT:     __eqdf2
; CHECK-NOT:     __nedf2
; CHECK:         report
; CHECK-NOT:     __eqdf2
; CHECK-NOT:     __nedf2
; CHECK:       .Lfunc_end0:
entry:
  %eq = fcmp oeq double %a, %b
  %bad = xor i1 %want, %eq
  br i1 %bad, label %tell, label %out

tell:
  %value = zext i1 %eq to i16
  call void @report(i16 %value)
  br label %out

out:
  %r = phi i16 [ 1, %tell ], [ 0, %entry ]
  ret i16 %r
}

; The same for single precision, with the result used inverted as well.
define i16 @differs_either_way(float %a, float %b, i1 %want) {
; CHECK-LABEL: differs_either_way:
; CHECK:         __{{eq|ne}}sf2
; CHECK-NOT:     __eqsf2
; CHECK-NOT:     __nesf2
; CHECK:       .Lfunc_end1:
entry:
  %eq = fcmp oeq float %a, %b
  %bad = xor i1 %want, %eq
  br i1 %bad, label %tell, label %next

tell:
  %value = zext i1 %eq to i16
  call void @report(i16 %value)
  br label %next

next:
  %ne = xor i1 %eq, true
  %worse = xor i1 %want, %ne
  br i1 %worse, label %out, label %tell2

tell2:
  %value2 = zext i1 %ne to i16
  call void @report(i16 %value2)
  br label %out

out:
  ret i16 0
}
