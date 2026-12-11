; RUN: llc -O2 -stop-after=mc6809-step-after-access < %s | FileCheck %s
; RUN: llc -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s --check-prefix=ASM
; RUN: llc -O2 -asm-verbose=false -mc6809-enable-step-after-access=false < %s \
; RUN:   | FileCheck %s --check-prefix=BEFORE
;
; The 6809 steps a pointer after the access through it (`ldb ,x+`), never
; before. A loop tested at the bottom, and any pointer InstCombine has had
; its hands on, steps first and then reads: `leax 1,x ; ldb ,x`. The pointer
; that goes round such a loop is made the stepped one, so that the read
; steps it.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare void @use(ptr)

; `if (*s) do ... while (*++s);` The read ahead of the loop takes the first
; step, the read in the loop every other: no instruction steps the pointer
; anywhere.
;
; CHECK-LABEL: define i16 @count(
; CHECK:       entry:
; CHECK-NEXT:    %first = load i8, ptr %s
; CHECK-NEXT:    {{.*}} = icmp
; CHECK-NEXT:    [[START:%.*]] = getelementptr i8, ptr %s, i16 1
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %loop.preheader ], [ [[NEXT:%.*]], %loop ]
; CHECK:         %next = load i8, ptr [[P]]
; CHECK:         [[NEXT]] = getelementptr i8, ptr [[P]], i16 1
;
; ASM-LABEL: count:
; ASM:         lda ,x+
; ASM-NOT:     leax
; ASM:       .LBB0_2:
; ASM-NOT:     leax
; ASM:         lda ,x+
; ASM-NEXT:    bne .LBB0_2
;
; BEFORE-LABEL: count:
; BEFORE:         lda ,x
; BEFORE:       .LBB0_2:
; BEFORE-NEXT:    leax 1,x
; BEFORE:         lda ,x
; BEFORE-NEXT:    bne .LBB0_2
define i16 @count(ptr %s, i8 %c) {
entry:
  %first = load i8, ptr %s, align 1
  %empty = icmp eq i8 %first, 0
  br i1 %empty, label %done, label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  %ch = phi i8 [ %first, %entry ], [ %next, %loop ]
  %hit = icmp eq i8 %ch, %c
  %one = zext i1 %hit to i16
  %n.next = add i16 %n, %one
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %next = load i8, ptr %q, align 1
  %end = icmp eq i8 %next, 0
  br i1 %end, label %done, label %loop

done:
  %r = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  ret i16 %r
}

; Words, with nothing read ahead of the loop: the first step is an
; instruction before it, and the loop's is in its add. The loop cannot be
; left before its step, so the instruction is the one the first time round
; would have run.
;
; CHECK-LABEL: define i16 @sum(
; CHECK:       entry:
; CHECK-NEXT:    [[START:%.*]] = getelementptr i8, ptr %s, i16 2
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %entry ], [ [[NEXT:%.*]], %loop ]
; CHECK:         %v = load i16, ptr [[P]]
; CHECK:         [[NEXT]] = getelementptr i8, ptr [[P]], i16 2
;
; ASM-LABEL: sum:
; ASM:         leax 2,x
; ASM:       .LBB1_1:
; ASM-NEXT:    addd ,x++
;
; BEFORE-LABEL: sum:
; BEFORE:       .LBB1_1:
; BEFORE-NEXT:    leax 2,x
; BEFORE-NEXT:    addd ,x
define i16 @sum(ptr %s, i16 %len) {
entry:
  br label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  %left = phi i16 [ %len, %entry ], [ %left.next, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 2
  %v = load i16, ptr %q, align 1
  %n.next = add i16 %n, %v
  %left.next = add i16 %left, -1
  %end = icmp eq i16 %left.next, 0
  br i1 %end, label %done, label %loop

done:
  ret i16 %n.next
}

; Two strings compared in step. The second byte is read by the compare the
; block branches on, which comes after both steps: it reads through its
; stepped pointer, one back, and that is `cmpb ,u+`. Without that the
; pointer as it was is kept in a third register (`tfr u,y ; leau 1,u ; cmpb
; ,y`), and a loop with a count in it has nowhere to put the count.
;
; The compare ahead of the loop reads through its stepped pointer in the same
; way, which makes it the same code as the loop's own: the two are one, and
; the loop is entered at its compare.
;
; CHECK-LABEL: define i1 @same(
; CHECK:       loop:
; CHECK-NEXT:    [[PB:%.*]] = phi ptr
; CHECK-NEXT:    [[PA:%.*]] = phi ptr
; CHECK:       next:
; CHECK-NEXT:    %a1 = load i8, ptr [[PA]]
; CHECK-NEXT:    %b1 = load i8, ptr [[PB]]
;
; ASM-LABEL: same:
; ASM:         ldu 4,s
; ASM-NEXT:  .LBB2_1:
; ASM-NEXT:    ldb ,x+
; ASM-NEXT:    cmpb ,u+
; ASM-NEXT:    bne
; ASM-NEXT:    tstb
; ASM-NEXT:    bne .LBB2_1
; ASM-NOT:     lea
; ASM-NOT:     cmpb
; ASM:       .Lfunc_end2:
;
; BEFORE-LABEL: same:
; BEFORE:         ldb ,x
; BEFORE-NEXT:    cmpb ,u
; BEFORE:         leax 1,x
; BEFORE-NEXT:    leau 1,u
define i1 @same(ptr %a, ptr %b) {
entry:
  %a0 = load i8, ptr %a, align 1
  %b0 = load i8, ptr %b, align 1
  %ne0 = icmp ne i8 %a0, %b0
  br i1 %ne0, label %no, label %loop

loop:
  %pa = phi ptr [ %a, %entry ], [ %qa, %next ]
  %pb = phi ptr [ %b, %entry ], [ %qb, %next ]
  %ca = phi i8 [ %a0, %entry ], [ %a1, %next ]
  %end = icmp eq i8 %ca, 0
  br i1 %end, label %yes, label %next

next:
  %qa = getelementptr inbounds i8, ptr %pa, i16 1
  %qb = getelementptr inbounds i8, ptr %pb, i16 1
  %a1 = load i8, ptr %qa, align 1
  %b1 = load i8, ptr %qb, align 1
  %ne = icmp ne i8 %a1, %b1
  br i1 %ne, label %no, label %loop

yes:
  ret i1 true

no:
  ret i1 false
}

; The pointer is read before its step as well as after: both are wanted at
; once, and it is left alone.
;
; CHECK-LABEL: define i16 @both(
; CHECK:       loop:
; CHECK-NEXT:    %p = phi ptr [ %s, %entry ], [ %q, %loop ]
; CHECK:         %q = getelementptr i8, ptr %p, i16 1
define i16 @both(ptr %s, i16 %len) {
entry:
  br label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  %left = phi i16 [ %len, %entry ], [ %left.next, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %u = load i8, ptr %p, align 1
  %v = load i8, ptr %q, align 1
  %w = xor i8 %u, %v
  %x = zext i8 %w to i16
  %n.next = add i16 %n, %x
  %left.next = add i16 %left, -1
  %end = icmp eq i16 %left.next, 0
  br i1 %end, label %done, label %loop

done:
  ret i16 %n.next
}

; Records of four bytes: no access steps its pointer by four.
;
; CHECK-LABEL: define i16 @records(
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %loop ], [ %s, %entry ]
; CHECK:         [[Q]] = getelementptr i8, ptr [[P]], i16 4
; CHECK-NEXT:    %v = load i16, ptr [[Q]]
define i16 @records(ptr %s, i16 %len) {
entry:
  br label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  %left = phi i16 [ %len, %entry ], [ %left.next, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 4
  %v = load i16, ptr %q, align 1
  %n.next = add i16 %n, %v
  %left.next = add i16 %left, -1
  %end = icmp eq i16 %left.next, 0
  br i1 %end, label %done, label %loop

done:
  ret i16 %n.next
}

; Read every time round in one block and, some times, in a later one: there
; is no place to step it that comes after the last read and has a read to
; step it.
;
; CHECK-LABEL: define i16 @later(
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %latch ], [ %s, %entry ]
; CHECK:         [[Q]] = getelementptr i8, ptr [[P]], i16 1
; CHECK-NEXT:    %v = load i8, ptr [[Q]]
define i16 @later(ptr %s, i16 %len) {
entry:
  br label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %latch ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %latch ]
  %left = phi i16 [ %len, %entry ], [ %left.next, %latch ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %v = load i8, ptr %q, align 1
  %odd = icmp slt i8 %v, 0
  br i1 %odd, label %note, label %latch

note:
  call void @use(ptr %q)
  br label %latch

latch:
  %x = zext i8 %v to i16
  %n.next = add i16 %n, %x
  %left.next = add i16 %left, -1
  %end = icmp eq i16 %left.next, 0
  br i1 %end, label %done, label %loop

done:
  ret i16 %n.next
}

; A walk gone round again by an outer loop from where it stopped. The step
; that ended the last walk is the first step of the next: the pointer comes
; back to the outer loop stepped, and is not stepped back there
; (`leax -1,x`) to be stepped on again (`leax 1,x`). The first walk of all
; starts with the step the read in the entry block takes.
;
; CHECK-LABEL: define i16 @again(
; CHECK:       entry:
; CHECK-NEXT:    %c0 = load i8, ptr %s
; CHECK-NEXT:    {{.*}} = icmp
; CHECK-NEXT:    [[FIRST:%.*]] = getelementptr i8, ptr %s, i16 1
; CHECK:       outer:
; CHECK-NEXT:    [[START:%.*]] = phi ptr [ [[NEXT:%.*]], %plus ], [ [[FIRST]], %outer.preheader ]
; CHECK:       walk:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %outer ], [ [[NEXT]], %walk ]
; CHECK:         %c = load i8, ptr [[P]]
; CHECK:         [[NEXT]] = getelementptr i8, ptr [[P]], i16 1
;
; ASM-LABEL: again:
; ASM-NOT:     leax {{-?1}},x
; ASM:         ldb ,x+
; ASM-NOT:     leax {{-?1}},x
; ASM:         ldb ,x+
; ASM-NOT:     leax {{-?1}},x
; ASM:       .Lfunc_end6:
define i16 @again(ptr %s) {
entry:
  %c0 = load i8, ptr %s, align 1
  %bad = icmp eq i8 %c0, 0
  br i1 %bad, label %out, label %outer

outer:
  %from = phi ptr [ %s, %entry ], [ %q, %plus ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %plus ]
  br label %walk

walk:
  %p = phi ptr [ %q, %walk ], [ %from, %outer ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %c = load i8, ptr %q, align 1
  switch i8 %c, label %walk [
    i8 0, label %done
    i8 43, label %plus
  ]

plus:
  %n.next = add i16 %n, 1
  br label %outer

done:
  ret i16 %n

out:
  ret i16 -1
}

; The loop can be left before the pointer's step, on its first compare, and
; nothing ahead of it reads through the pointer: a step made ahead of the
; loop would be an instruction run for nothing each time it is left at
; once, which for two strings compared is most times. Left as it is.
;
; CHECK-LABEL: define i1 @early(
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %next ], [ %a, %entry ]
; CHECK:       next:
; CHECK-NEXT:    [[Q]] = getelementptr i8, ptr [[P]], i16 1
;
; ASM-LABEL: early:
; ASM:       .LBB7_1:
; ASM-NEXT:    cmpb ,u+
; ASM-NEXT:    bne
; ASM-NEXT:    leax 1,x
; ASM-NEXT:    ldb ,x
define i1 @early(ptr %a, ptr %b, i8 %c0) {
entry:
  br label %loop

loop:
  %pa = phi ptr [ %a, %entry ], [ %qa, %next ]
  %pb = phi ptr [ %b, %entry ], [ %qb, %next ]
  %c = phi i8 [ %c0, %entry ], [ %c1, %next ]
  %d = load i8, ptr %pb, align 1
  %same = icmp eq i8 %c, %d
  br i1 %same, label %next, label %no

next:
  %qa = getelementptr inbounds i8, ptr %pa, i16 1
  %qb = getelementptr inbounds i8, ptr %pb, i16 1
  %c1 = load i8, ptr %qa, align 1
  %end = icmp eq i8 %c1, 0
  br i1 %end, label %yes, label %loop

yes:
  ret i1 true

no:
  ret i1 false
}

; Where size is all that counts, a step moved ahead of the loop saves no
; byte: only a step that costs nothing is made.
;
; CHECK-LABEL: define i16 @sum_small(
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %loop ], [ %s, %entry ]
; CHECK:         [[Q]] = getelementptr i8, ptr [[P]], i16 2
; CHECK-NEXT:    %v = load i16, ptr [[Q]]
define i16 @sum_small(ptr %s, i16 %len) minsize optsize {
entry:
  br label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %loop ]
  %left = phi i16 [ %len, %entry ], [ %left.next, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 2
  %v = load i16, ptr %q, align 1
  %n.next = add i16 %n, %v
  %left.next = add i16 %left, -1
  %end = icmp eq i16 %left.next, 0
  br i1 %end, label %done, label %loop

done:
  ret i16 %n.next
}

; The pointer is read on another way through the function as well, one that
; cannot come after the read ahead of the loop: that read still takes the
; first step.
;
; CHECK-LABEL: define i16 @elsewhere(
; CHECK:       guard:
; CHECK-NEXT:    %first = load i8, ptr %s
; CHECK-NEXT:    {{.*}} = icmp
; CHECK-NEXT:    [[START:%.*]] = getelementptr i8, ptr %s, i16 1
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %loop.preheader ], [ [[NEXT:%.*]], %loop ]
;
; ASM-LABEL: elsewhere:
; ASM:         ldb ,x
; ASM:         lda ,x+
; ASM-NOT:     leax
; ASM:         lda ,x+
; ASM-NOT:     leax
; ASM:       .Lfunc_end9:
define i16 @elsewhere(ptr %s, i8 %c, i1 %peek) {
entry:
  br i1 %peek, label %look, label %guard

look:
  %v = load i8, ptr %s, align 1
  %w = zext i8 %v to i16
  ret i16 %w

guard:
  %first = load i8, ptr %s, align 1
  %empty = icmp eq i8 %first, 0
  br i1 %empty, label %done, label %loop

loop:
  %p = phi ptr [ %s, %guard ], [ %q, %loop ]
  %n = phi i16 [ 0, %guard ], [ %n.next, %loop ]
  %ch = phi i8 [ %first, %guard ], [ %next, %loop ]
  %hit = icmp eq i8 %ch, %c
  %one = zext i1 %hit to i16
  %n.next = add i16 %n, %one
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %next = load i8, ptr %q, align 1
  %end = icmp eq i8 %next, 0
  br i1 %end, label %done, label %loop

done:
  %r = phi i16 [ 0, %guard ], [ %n.next, %loop ]
  ret i16 %r
}

; The walk is the inner loop, started again from the same place each time
; round the outer one, and the read that can take its first step is ahead
; of both. The stepped start is then wanted the whole of the outer loop.
; That is worth a register or a slot for the step it saves each time round
; the inner loop...
;
; CHECK-LABEL: define ptr @spans(
; CHECK:       ahead:
; CHECK-NEXT:    %m0 = load i8, ptr %set
; CHECK-NEXT:    {{.*}} = icmp
; CHECK-NEXT:    [[START:%.*]] = getelementptr i8, ptr %set, i16 1
; CHECK:       probe:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %each ], [ [[NEXT:%.*]], %more ]
define ptr @spans(ptr %s, ptr %set) {
entry:
  %c0 = load i8, ptr %s, align 1
  %none = icmp eq i8 %c0, 0
  br i1 %none, label %out, label %ahead

ahead:
  %m0 = load i8, ptr %set, align 1
  %empty = icmp eq i8 %m0, 0
  br i1 %empty, label %out, label %each

each:
  %c = phi i8 [ %c0, %ahead ], [ %c1, %found ]
  %at = phi ptr [ %s, %ahead ], [ %at.next, %found ]
  br label %probe

probe:
  %p = phi ptr [ %set, %each ], [ %q, %more ]
  %m = phi i8 [ %m0, %each ], [ %m1, %more ]
  %hit = icmp eq i8 %c, %m
  br i1 %hit, label %found, label %more

more:
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %m1 = load i8, ptr %q, align 1
  %end = icmp eq i8 %m1, 0
  br i1 %end, label %out, label %probe

found:
  %at.next = getelementptr inbounds i8, ptr %at, i16 1
  %c1 = load i8, ptr %at.next, align 1
  %done = icmp eq i8 %c1, 0
  br i1 %done, label %out, label %each

out:
  %r = phi ptr [ %s, %entry ], [ %s, %ahead ], [ %at, %more ], [ %at.next, %found ]
  ret ptr %r
}

; ...but not where size is all that counts: the slot and the instructions
; to fill it are more bytes than the step.
;
; CHECK-LABEL: define ptr @spans_small(
; CHECK:       probe:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %more ], [ %set, %each ]
; CHECK:       more:
; CHECK-NEXT:    [[Q]] = getelementptr i8, ptr [[P]], i16 1
define ptr @spans_small(ptr %s, ptr %set) minsize optsize {
entry:
  %c0 = load i8, ptr %s, align 1
  %none = icmp eq i8 %c0, 0
  br i1 %none, label %out, label %ahead

ahead:
  %m0 = load i8, ptr %set, align 1
  %empty = icmp eq i8 %m0, 0
  br i1 %empty, label %out, label %each

each:
  %c = phi i8 [ %c0, %ahead ], [ %c1, %found ]
  %at = phi ptr [ %s, %ahead ], [ %at.next, %found ]
  br label %probe

probe:
  %p = phi ptr [ %set, %each ], [ %q, %more ]
  %m = phi i8 [ %m0, %each ], [ %m1, %more ]
  %hit = icmp eq i8 %c, %m
  br i1 %hit, label %found, label %more

more:
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %m1 = load i8, ptr %q, align 1
  %end = icmp eq i8 %m1, 0
  br i1 %end, label %out, label %probe

found:
  %at.next = getelementptr inbounds i8, ptr %at, i16 1
  %c1 = load i8, ptr %at.next, align 1
  %done = icmp eq i8 %c1, 0
  br i1 %done, label %out, label %each

out:
  %r = phi ptr [ %s, %entry ], [ %s, %ahead ], [ %at, %more ], [ %at.next, %found ]
  ret ptr %r
}

; The pointer is wanted after the loop as it was when last read through,
; which is one step back from where the read left it: `leax -1,x` on the
; way out. For the instruction saved each time round that is a good
; exchange...
;
; CHECK-LABEL: define ptr @last(
; CHECK:       entry:
; CHECK-NEXT:    %first = load i8, ptr %s
; CHECK-NEXT:    {{.*}} = icmp
; CHECK-NEXT:    [[START:%.*]] = getelementptr i8, ptr %s, i16 1
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %loop.preheader ], [ [[NEXT:%.*]], %loop ]
; CHECK-NEXT:    %next = load i8, ptr [[P]]
define ptr @last(ptr %s) {
entry:
  %first = load i8, ptr %s, align 1
  %empty = icmp eq i8 %first, 0
  br i1 %empty, label %done, label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %next = load i8, ptr %q, align 1
  %end = icmp eq i8 %next, 0
  br i1 %end, label %done, label %loop

done:
  %r = phi ptr [ null, %entry ], [ %q, %loop ]
  ret ptr %r
}

; ...and where size is all that counts it is none.
;
; CHECK-LABEL: define ptr @last_small(
; CHECK:       loop:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[Q:%.*]], %loop ], [ %s, %loop.preheader ]
; CHECK-NEXT:    [[Q]] = getelementptr{{.*}} i8, ptr [[P]], i16 1
; CHECK-NEXT:    %next = load i8, ptr [[Q]]
define ptr @last_small(ptr %s) minsize optsize {
entry:
  %first = load i8, ptr %s, align 1
  %empty = icmp eq i8 %first, 0
  br i1 %empty, label %done, label %loop

loop:
  %p = phi ptr [ %s, %entry ], [ %q, %loop ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %next = load i8, ptr %q, align 1
  %end = icmp eq i8 %next, 0
  br i1 %end, label %done, label %loop

done:
  %r = phi ptr [ null, %entry ], [ %q, %loop ]
  ret ptr %r
}

; The same where size is all that counts: nothing is added anywhere, and
; the use of the stepped pointer after the loop is the next walk's start,
; which wants it as the step left it.
;
; CHECK-LABEL: define i16 @again_small(
; CHECK:       outer:
; CHECK-NEXT:    [[START:%.*]] = phi ptr [ [[NEXT:%.*]], %plus ], [ [[FIRST:%.*]], %outer.preheader ]
; CHECK:       walk:
; CHECK-NEXT:    [[P:%.*]] = phi ptr [ [[START]], %outer ], [ [[NEXT]], %walk ]
define i16 @again_small(ptr %s) minsize optsize {
entry:
  %c0 = load i8, ptr %s, align 1
  %bad = icmp eq i8 %c0, 0
  br i1 %bad, label %out, label %outer

outer:
  %from = phi ptr [ %s, %entry ], [ %q, %plus ]
  %n = phi i16 [ 0, %entry ], [ %n.next, %plus ]
  br label %walk

walk:
  %p = phi ptr [ %q, %walk ], [ %from, %outer ]
  %q = getelementptr inbounds i8, ptr %p, i16 1
  %c = load i8, ptr %q, align 1
  switch i8 %c, label %walk [
    i8 0, label %done
    i8 43, label %plus
  ]

plus:
  %n.next = add i16 %n, 1
  br label %outer

done:
  ret i16 %n

out:
  ret i16 -1
}
