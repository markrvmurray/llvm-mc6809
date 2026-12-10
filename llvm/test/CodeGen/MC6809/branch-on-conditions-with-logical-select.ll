; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-split-logical-branches < %s | FileCheck %s --check-prefix=IR
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=ASM
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=H6309
;
; "a or b" that must not look at b when a holds is a select in IR, and
; selects are expanded into branches before translation. A branch on one is
; split into a branch on each condition first. Here the select is one of
; several conditions joined by a plain `or` (the way out of strncmp's loop
; at -Os), and it was expanded: a branch on a, a 0/1 value built on each
; side, and that value tested with the rest, a flag written to a stack slot
; every pass. The branch is now split there too: first on the other
; conditions with a in the select's place, then on b.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; IR-LABEL: @compare(
; IR:       if.end11:
; IR-NOT:   select
; IR:       %or.cond22 = or i1 %cmp8, %cmp3
; IR:       br i1 %or.cond22, label %while.end{{.*}}, label %if.end11.rhs
; IR:       if.end11.rhs:
; IR-NEXT:  br i1 %cmp5, label %while.end{{.*}}, label %if.end11
;
; No constant 1 is loaded in the loop and no flag is stored.
;
; The split is made ahead of the loop strength reducer, so the test of the
; count has a block of its own when the reducer places the count's step: the
; count is stepped and tested by the one instruction. Split afterwards, the
; step stayed above the other conditions and the count was tested against 1
; before it, or a copy of it kept to test.
; ASM-LABEL: compare:
; ASM:       .LBB0_3:
; ASM-NEXT:  leay -1,y
; ASM-NEXT:  beq
; ASM-NOT:   ldb #1
; ASM-NOT:   {{st[abuxy] [0-9],s}}
; ASM-NOT:   cmpy
; ASM:       beq .LBB0_3
;
; H6309-LABEL: compare:
; H6309:       .LBB0_3:
; H6309-NEXT:  addw #-1
; H6309-NEXT:  beq
; H6309-NOT:   ldb #1
; H6309-NOT:   cmpw
; H6309:       beq .LBB0_3

define i16 @compare(ptr %s1, ptr %s2, i16 %n) {
entry:
  %cmp = icmp eq i16 %n, 0
  br i1 %cmp, label %return, label %while.cond.preheader

while.cond.preheader:
  %dec24 = add i16 %n, -1
  %0 = load i8, ptr %s1, align 1
  %1 = load i8, ptr %s2, align 1
  %cmp325 = icmp ne i8 %0, %1
  %cmp526 = icmp eq i16 %dec24, 0
  %or.cond27 = or i1 %cmp325, %cmp526
  %cmp828 = icmp eq i8 %0, 0
  %or.cond2229 = or i1 %cmp828, %or.cond27
  br i1 %or.cond2229, label %while.end, label %if.end11

if.end11:
  %dec32 = phi i16 [ %dec, %if.end11 ], [ %dec24, %while.cond.preheader ]
  %s2.addr.031 = phi ptr [ %incdec.ptr12, %if.end11 ], [ %s2, %while.cond.preheader ]
  %s1.addr.030 = phi ptr [ %incdec.ptr, %if.end11 ], [ %s1, %while.cond.preheader ]
  %incdec.ptr = getelementptr inbounds nuw i8, ptr %s1.addr.030, i16 1
  %incdec.ptr12 = getelementptr inbounds nuw i8, ptr %s2.addr.031, i16 1
  %dec = add i16 %dec32, -1
  %2 = load i8, ptr %incdec.ptr, align 1
  %3 = load i8, ptr %incdec.ptr12, align 1
  %cmp3 = icmp ne i8 %2, %3
  %cmp5 = icmp eq i16 %dec, 0
  %or.cond = select i1 %cmp3, i1 true, i1 %cmp5
  %cmp8 = icmp eq i8 %2, 0
  %or.cond22 = or i1 %cmp8, %or.cond
  br i1 %or.cond22, label %while.end, label %if.end11

while.end:
  %.lcssa23 = phi i8 [ %0, %while.cond.preheader ], [ %2, %if.end11 ]
  %.lcssa = phi i8 [ %1, %while.cond.preheader ], [ %3, %if.end11 ]
  %conv13 = zext i8 %.lcssa23 to i16
  %conv14 = zext i8 %.lcssa to i16
  %sub = sub nsw i16 %conv13, %conv14
  br label %return

return:
  %retval.0 = phi i16 [ %sub, %while.end ], [ 0, %entry ]
  ret i16 %retval.0
}

declare void @hit()

; "a and b" under an `and` the same way.
;
; IR-LABEL: @both(
; IR-NOT:   select
; IR:       %a = and i1 %z, %x
; IR-NEXT:  br i1 %a, label %entry.rhs, label %no
; IR:       entry.rhs:
; IR-NEXT:  br i1 %y, label %yes, label %no

define void @both(i16 %p, i16 %q, i16 %r) {
entry:
  %x = icmp eq i16 %p, 3
  %y = icmp ugt i16 %q, 7
  %z = icmp ne i16 %r, 0
  %s = select i1 %x, i1 %y, i1 false
  %a = and i1 %z, %s
  br i1 %a, label %yes, label %no

yes:
  call void @hit()
  br label %no

no:
  ret void
}

; "a and b" under an `or` is not one of the or's conditions and is left.
;
; IR-LABEL: @mixed(
; IR:       %s = select i1 %x, i1 %y, i1 false
; IR-NEXT:  %a = or i1 %z, %s
; IR-NEXT:  br i1 %a, label %yes, label %no

define void @mixed(i16 %p, i16 %q, i16 %r) {
entry:
  %x = icmp eq i16 %p, 3
  %y = icmp ugt i16 %q, 7
  %z = icmp ne i16 %r, 0
  %s = select i1 %x, i1 %y, i1 false
  %a = or i1 %z, %s
  br i1 %a, label %yes, label %no

yes:
  call void @hit()
  br label %no

no:
  ret void
}

; A select with a second reader is left: it is wanted as a value anyway.
;
; IR-LABEL: @kept(
; IR:       %s = select i1 %x, i1 true, i1 %y
; IR-NEXT:  %a = or i1 %z, %s
; IR-NEXT:  br i1 %a, label %yes, label %no

define i1 @kept(i16 %p, i16 %q, i16 %r) {
entry:
  %x = icmp eq i16 %p, 3
  %y = icmp ugt i16 %q, 7
  %z = icmp ne i16 %r, 0
  %s = select i1 %x, i1 true, i1 %y
  %a = or i1 %z, %s
  br i1 %a, label %yes, label %no

yes:
  call void @hit()
  br label %no

no:
  ret i1 %s
}
