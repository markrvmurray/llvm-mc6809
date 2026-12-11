; RUN: llc -mtriple=mc6809 -O2 -start-before=mc6809-compare-after-step \
; RUN:   -stop-after=mc6809-compare-after-step < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -asm-verbose=false -verify-machineinstrs < %s \
; RUN:   | FileCheck %s --check-prefix=ASM

; A loop that steps its count and tests it at the bottom reaches the backend
; comparing the count as it was before the step, with the step taken off the
; constant. The count before and the count after are then both wanted at the
; compare, in a register each (`tfr d,y ; leay 10,y ; cmpd #330` and, back
; at the top, `tfr y,d`). The compare is made of the stepped count instead.

@table = external global [350 x i8]

declare void @use(i16)
declare void @take(ptr)

; A search of a table of ten-byte records, as it leaves the optimiser: the
; whole compiler, from the loop passes on.
;
; ASM-LABEL: search:
; ASM:       .LBB0_1:
; ASM-NEXT:    cmpd 8,x
; ASM-NEXT:    beq
; ASM-NEXT:    leax 10,x
; ASM-NEXT:    leay 10,y
; ASM-NEXT:    cmpy #340
; ASM-NEXT:    blt .LBB0_1
; ASM:       .Lfunc_end0:
define i16 @search(i16 %want) optsize {
entry:
  br label %body

latch:
  %at.next = add nuw nsw i16 %at, 10
  %more = icmp samesign ult i16 %at, 340
  br i1 %more, label %body, label %missing

body:
  %at = phi i16 [ 0, %entry ], [ %at.next, %latch ]
  %record = getelementptr inbounds nuw i8, ptr @table, i16 %at
  %member = getelementptr inbounds nuw i8, ptr %record, i16 8
  %v = load i16, ptr %member, align 1
  %hit = icmp eq i16 %v, %want
  br i1 %hit, label %found, label %latch

found:
  tail call void @take(ptr %record)
  ret i16 0

missing:
  ret i16 -1
}

; The pass alone, from here on.
;
; CHECK-LABEL: define void @signed(
; CHECK:         %next = add nsw i16 %i, 10
; CHECK-NEXT:    %more = icmp slt i16 %next, 340
define void @signed(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ -10, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nsw i16 %i, 10
  %more = icmp slt i16 %i, 330
  br i1 %more, label %loop, label %done

done:
  ret void
}

; An unsigned order needs the step not to wrap unsigned.
;
; CHECK-LABEL: define void @unsigned(
; CHECK:         %more = icmp ult i16 %next, 350
define void @unsigned(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nuw i16 %i, 10
  %more = icmp ult i16 %i, 340
  br i1 %more, label %loop, label %done

done:
  ret void
}

; CHECK-LABEL: define void @unsigned_may_wrap(
; CHECK:         %more = icmp ult i16 %i, 340
define void @unsigned_may_wrap(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nsw i16 %i, 10
  %more = icmp ult i16 %i, 340
  br i1 %more, label %loop, label %done

done:
  ret void
}

; Two values known to be of one sign are in the same order either way, so
; the signed step serves: the compare becomes a signed one.
;
; CHECK-LABEL: define void @same_sign(
; CHECK:         %more = icmp slt i16 %next, 350
define void @same_sign(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nsw i16 %i, 10
  %more = icmp samesign ult i16 %i, 340
  br i1 %more, label %loop, label %done

done:
  ret void
}

; Equality holds whatever wraps, and the step is moved up to the compare.
;
; CHECK-LABEL: define void @equal(
; CHECK:         %next = add i16 %i, 7
; CHECK-NEXT:    %last = icmp eq i16 %next, 77
define void @equal(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %last = icmp eq i16 %i, 70
  %next = add i16 %i, 7
  br i1 %last, label %done, label %loop

done:
  ret void
}

; Not where the new constant would wrap: 125 + 10 is no signed byte.
;
; CHECK-LABEL: define void @constant_wraps(
; CHECK:         %more = icmp slt i8 %i, 125
define void @constant_wraps(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i8 [ -100, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nsw i8 %i, 10
  %more = icmp slt i8 %i, 125
  br i1 %more, label %loop, label %done

done:
  ret void
}

; A compare with zero stays: the flags of what made the count answer it.
;
; CHECK-LABEL: define void @with_zero(
; CHECK:         %more = icmp ne i16 %i, 0
define void @with_zero(ptr %p, i16 %n) {
entry:
  br label %loop

loop:
  %i = phi i16 [ %n, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add i16 %i, -1
  %more = icmp ne i16 %i, 0
  br i1 %more, label %loop, label %done

done:
  ret void
}

; The count before the step is wanted by something else as well, and is kept
; whichever is compared.
;
; CHECK-LABEL: define void @used_again(
; CHECK:         %more = icmp slt i16 %i, 330
define void @used_again(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i16 [ -10, %entry ], [ %next, %loop ]
  %next = add nsw i16 %i, 10
  %more = icmp slt i16 %i, 330
  call void @use(i16 %i)
  br i1 %more, label %loop, label %done

done:
  ret void
}

; A long count is in memory before the step and after it: nothing to save.
;
; CHECK-LABEL: define void @long_count(
; CHECK:         %more = icmp slt i32 %i, 330
define void @long_count(ptr %p) {
entry:
  br label %loop

loop:
  %i = phi i32 [ -10, %entry ], [ %next, %loop ]
  %q = phi ptr [ %p, %entry ], [ %q.next, %loop ]
  store i8 0, ptr %q, align 1
  %q.next = getelementptr inbounds i8, ptr %q, i16 3
  %next = add nsw i32 %i, 10
  %more = icmp slt i32 %i, 330
  br i1 %more, label %loop, label %done

done:
  ret void
}
