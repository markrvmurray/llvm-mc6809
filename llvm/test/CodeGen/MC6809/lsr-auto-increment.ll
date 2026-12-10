; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce \
; RUN:   -lsr-preferred-addressing-mode=none < %s | FileCheck %s --check-prefix=INDEXED
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=ASM
;
; The loop strength reducer is told that the target's memory accesses can
; step their pointer (`,x+`, `,x++`), and exactly which ones can.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; Two strings read at the same index, the index wanted afterwards and one
; past it noted on the way, as a loop that tests at the bottom has it. Each
; string gets a pointer of its own; read at base plus index, each is a
; `leax d,x` every time round, through the accumulator the bytes are
; compared in. The reducer does not look for the pointers unless told of the
; mode (the second run). And the loop as written is no reason to turn them
; down: it has no pointers to step, so its two addresses are rated as the
; adds they are, not as accesses that step for nothing.
;
; The clean-up after the reducer writes each pointer as one stepped before
; its read; it is put back to be stepped by the read, the first step taken
; by the read ahead of the loop, so that no instruction steps either.
;
; CHECK-LABEL: define i16 @common(
; CHECK:       body:
; CHECK-NEXT:    [[PL:%.*]] = phi ptr
; CHECK-NEXT:    [[PR:%.*]] = phi ptr
; CHECK:         %a = load i8, ptr [[PL]]
; CHECK:         %b = load i8, ptr [[PR]]
;
; INDEXED-LABEL: define i16 @common(
; INDEXED-NOT:     phi ptr
; INDEXED:         %a = load i8
;
; ASM-LABEL: common:
; ASM-NOT:   lea{{[xyu]}}
; ASM:       ldb ,x+
; ASM-NOT:   lea{{[xyu]}}
; ASM:       lda ,u+
; ASM-NOT:   lea{{[xyu]}}
; ASM:       ldb ,x+
; ASM-NOT:   lea{{[xyu]}}
; ASM:       lda ,u+
; ASM-NOT:   lea{{[xyu]}}
; ASM:       .Lfunc_end0:
define i16 @common(ptr %l, ptr %r) {
entry:
  %a0 = load i8, ptr %l, align 1
  %b0 = load i8, ptr %r, align 1
  %same0 = icmp eq i8 %a0, %b0
  br i1 %same0, label %body, label %end

body:
  %c = phi i8 [ %a, %inc ], [ %a0, %entry ]
  %z = phi i16 [ %z.next, %inc ], [ 1, %entry ]
  %dp = phi i16 [ %dp.next, %inc ], [ 0, %entry ]
  %i = phi i16 [ %i.next, %inc ], [ 0, %entry ]
  %nul = icmp eq i8 %c, 0
  br i1 %nul, label %equal, label %classify

classify:
  %d = add i8 %c, -58
  %nondigit = icmp ult i8 %d, -10
  br i1 %nondigit, label %mark, label %digit

mark:
  %after = add i16 %i, 1
  br label %inc

digit:
  %zero = icmp eq i8 %c, 48
  br i1 %zero, label %inc, label %nonzero

nonzero:
  br label %inc

inc:
  %dp.next = phi i16 [ %after, %mark ], [ %dp, %nonzero ], [ %dp, %digit ]
  %z.next = phi i16 [ 1, %mark ], [ 0, %nonzero ], [ %z, %digit ]
  %i.next = add i16 %i, 1
  %pl = getelementptr inbounds nuw i8, ptr %l, i16 %i.next
  %a = load i8, ptr %pl, align 1
  %pr = getelementptr inbounds nuw i8, ptr %r, i16 %i.next
  %b = load i8, ptr %pr, align 1
  %same = icmp eq i8 %a, %b
  br i1 %same, label %body, label %end

equal:
  ret i16 0

end:
  %i.end = phi i16 [ 0, %entry ], [ %i.next, %inc ]
  %dp.end = phi i16 [ 0, %entry ], [ %dp.next, %inc ]
  %z.end = phi i16 [ 1, %entry ], [ %z.next, %inc ]
  %a.end = phi i8 [ %a0, %entry ], [ %a, %inc ]
  %b.end = phi i8 [ %b0, %entry ], [ %b, %inc ]
  %t0 = add i16 %i.end, %dp.end
  %t1 = add i16 %t0, %z.end
  %ae = zext i8 %a.end to i16
  %be = zext i8 %b.end to i16
  %t2 = sub i16 %ae, %be
  %t3 = add i16 %t1, %t2
  ret i16 %t3
}

; Records of four bytes, a value and a pointer, the pointer read before the
; value. Stepping by four is an instruction (`leax 4,x`), since no access
; steps its pointer by more than two, and it is rated as one: the one
; pointer is put where both reads are within reach of it. Rated as free,
; the step would have the pointer sit on the value, as though `ldd ,x`
; could move it on by four.
;
; CHECK-LABEL: define ptr @choose(
; CHECK:         getelementptr i8, ptr %choices, i16 6
; CHECK:       cond:
; CHECK-NEXT:    [[REC:%.*]] = phi ptr
; CHECK-NEXT:    %proc = load ptr, ptr [[REC]]
; CHECK:         [[VALUE:%.*]] = getelementptr i8, ptr [[REC]], i16 -2
; CHECK-NEXT:    %value = load i16, ptr [[VALUE]]
; CHECK:         getelementptr i8, ptr [[REC]], i16 4
define ptr @choose(ptr %choices, i16 %want, ptr %dfault) {
entry:
  %proc0p = getelementptr inbounds i8, ptr %choices, i16 2
  %proc0 = load ptr, ptr %proc0p, align 1
  %none0 = icmp eq ptr %proc0, null
  br i1 %none0, label %end, label %first

first:
  %value0 = load i16, ptr %choices, align 1
  %hit0 = icmp eq i16 %value0, %want
  br i1 %hit0, label %found, label %cond

cond:
  %choice = phi ptr [ %next, %body ], [ %choices, %first ]
  %procp = getelementptr inbounds i8, ptr %choice, i16 6
  %proc = load ptr, ptr %procp, align 1
  %none = icmp eq ptr %proc, null
  br i1 %none, label %end, label %body

body:
  %next = getelementptr inbounds i8, ptr %choice, i16 4
  %value = load i16, ptr %next, align 1
  %hit = icmp eq i16 %value, %want
  br i1 %hit, label %found, label %cond

end:
  ret ptr %dfault

found:
  %which = phi ptr [ %proc0, %first ], [ %proc, %body ]
  ret ptr %which
}

; A count that reads no memory has no access to step it: it stays the
; down-counter it is, tested by its own decrement, and is not turned round
; to count up from minus the length for the sake of a step of one.
;
; CHECK-LABEL: define ptr @find(
; CHECK:       body:
; CHECK:         %left = phi i16 [ %dec, %next ], [ %n, %body.preheader ]
; CHECK:         %dec = add i16 %left, -1
;
; ASM-LABEL: find:
; ASM:       cmpb ,x+
; ASM:       leay -1,y
; ASM-NEXT:  bne
define ptr @find(ptr %s, i8 %c, i16 %n) {
entry:
  %empty = icmp eq i16 %n, 0
  br i1 %empty, label %none, label %body

body:
  %left = phi i16 [ %n, %entry ], [ %dec, %next ]
  %p = phi ptr [ %s, %entry ], [ %inc, %next ]
  %ch = load i8, ptr %p, align 1
  %hit = icmp eq i8 %ch, %c
  br i1 %hit, label %found, label %next

next:
  %dec = add i16 %left, -1
  %inc = getelementptr inbounds i8, ptr %p, i16 1
  %end = icmp eq i16 %dec, 0
  br i1 %end, label %none, label %body

found:
  ret ptr %p

none:
  ret ptr null
}
