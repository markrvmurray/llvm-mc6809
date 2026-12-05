; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-narrow-logic < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s --check-prefix=ASM

; Logic carried round a loop on values that fit in a signed byte is done in
; bytes, and extended once, after the loop.

; timingsafe_memcmp's loop: lt and gt are 0 or -1.
define i16 @compare(ptr %p, ptr %q, i16 %n) {
; CHECK-LABEL: define i16 @compare(
; CHECK:       loop:
; CHECK:         %done.b = phi i8 [ %done.next.b, %loop ], [ 0, %entry ]
; CHECK:         %res.b = phi i8 [ %res.next.b, %loop ], [ 0, %entry ]
; CHECK:         %not.b = xor i8 %done.b, -1
; CHECK:         %and.b = and i8 %cmp.b, %not.b
; CHECK:         %res.next.b = or i8 %and.b, %res.b
; CHECK:         %either.b = or i8 %lt.b, %gt.b
; CHECK:         %done.next.b = or i8 %either.b, %done.b
; CHECK:       exit:
; CHECK-NEXT:    %res.next.x = sext i8 %res.next.b to i16
; CHECK-NEXT:    ret i16 %res.next.x
;
; ASM-LABEL: compare:
; ASM:       .LBB0_1:
; ASM-NOT:     sex
; ASM:         bne .LBB0_1
; ASM-NEXT:  ; %bb.2:
; ASM-NEXT:    ldb
; ASM-NEXT:    sex
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %i.next, %loop ]
  %done = phi i16 [ 0, %entry ], [ %done.next, %loop ]
  %res = phi i16 [ 0, %entry ], [ %res.next, %loop ]
  %pa = getelementptr i8, ptr %p, i16 %i
  %pb = getelementptr i8, ptr %q, i16 %i
  %a = load i8, ptr %pa
  %b = load i8, ptr %pb
  %c.lt = icmp ult i8 %a, %b
  %lt = sext i1 %c.lt to i16
  %c.gt = icmp ult i8 %b, %a
  %gt = sext i1 %c.gt to i16
  %cmp = sub nsw i16 %lt, %gt
  %not = xor i16 %done, -1
  %and = and i16 %cmp, %not
  %res.next = or i16 %and, %res
  %either = or i16 %lt, %gt
  %done.next = or i16 %either, %done
  %i.next = add i16 %i, 1
  %end = icmp eq i16 %i.next, %n
  br i1 %end, label %exit, label %loop

exit:
  %r = phi i16 [ %res.next, %loop ]
  ret i16 %r
}

; Straight-line logic is left alone: there is nothing carried round a loop.
define i16 @straight(i1 %x, ptr %p) {
; CHECK-LABEL: define i16 @straight(
; CHECK:         %f = phi i16
; CHECK:         %g = or i16 %f, %s
;
entry:
  br i1 %x, label %a, label %b

a:
  br label %b

b:
  %f = phi i16 [ 1, %a ], [ 0, %entry ]
  %v = load i8, ptr %p
  %s = sext i8 %v to i16
  %g = or i16 %f, %s
  ret i16 %g
}

; A zero-extended byte does not fit in a signed byte.
define i16 @unsigned_input(ptr %p, i16 %n) {
; CHECK-LABEL: define i16 @unsigned_input(
; CHECK:         %acc = phi i16
; CHECK:         %acc.next = or i16 %acc, %z
;
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %i.next, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %acc.next, %loop ]
  %pa = getelementptr i8, ptr %p, i16 %i
  %a = load i8, ptr %pa
  %z = zext i8 %a to i16
  %acc.next = or i16 %acc, %z
  %i.next = add i16 %i, 1
  %end = icmp eq i16 %i.next, %n
  br i1 %end, label %exit, label %loop

exit:
  ret i16 %acc.next
}

; A sign-extended byte does.
define i16 @signed_input(ptr %p, i16 %n) {
; CHECK-LABEL: define i16 @signed_input(
; CHECK:         %acc.b = phi i8
; CHECK:         %acc.next.b = or i8 %acc.b, %s.b
; CHECK:       exit:
; CHECK-NEXT:    %acc.next.x = sext i8 %acc.next.b to i16
;
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %i.next, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %acc.next, %loop ]
  %pa = getelementptr i8, ptr %p, i16 %i
  %a = load i8, ptr %pa
  %s = sext i8 %a to i16
  %acc.next = or i16 %acc, %s
  %i.next = add i16 %i, 1
  %end = icmp eq i16 %i.next, %n
  br i1 %end, label %exit, label %loop

exit:
  ret i16 %acc.next
}

; Used in 16 bits on every iteration, the byte would be extended on every
; iteration, costing what it saves: left alone.
define void @used_in_loop(ptr %p, ptr %out, i16 %n) {
; CHECK-LABEL: define void @used_in_loop(
; CHECK:         %acc = phi i16
; CHECK:         %acc.next = or i16 %acc, %s
;
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %i.next, %loop ]
  %acc = phi i16 [ 0, %entry ], [ %acc.next, %loop ]
  %pa = getelementptr i8, ptr %p, i16 %i
  %a = load i8, ptr %pa
  %s = sext i8 %a to i16
  %acc.next = or i16 %acc, %s
  %po = getelementptr i16, ptr %out, i16 %i
  store i16 %acc.next, ptr %po
  %i.next = add i16 %i, 1
  %end = icmp eq i16 %i.next, %n
  br i1 %end, label %exit, label %loop

exit:
  ret void
}
