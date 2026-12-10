; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-carry-masks %s -o - | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-split-logical-branches %s -o - | FileCheck %s --check-prefix=BR
; RUN: llc -mc6809-carry-masks-eq-signed-width=16 -mtriple=mc6809 -O2 -stop-after=mc6809-carry-masks %s -o - | FileCheck %s --check-prefix=W16

; What MC6809CarryMasks leaves for CodeGenPrepare.

; A byte chosen by `p >= lo && p < hi` is not a mask, which would make both
; compares values: it is a select on each compare, which CodeGenPrepare
; makes a branch on each (memset_probe's check loop; its pointers are loop
; phis, which may be poison, so InstCombine left the select of i1).
define i8 @rangebyte(ptr %p, ptr %lo, ptr %hi, i8 %c) {
; CHECK-LABEL: define i8 @rangebyte(
; CHECK-NOT:     select i1 %ge, i1
; CHECK:         %want.rhs = select i1 %lt, i8 %c, i8 90
; CHECK-NEXT:    %want = select i1 %ge, i8 %want.rhs, i8 90
entry:
  %ge = icmp uge ptr %p, %lo
  %lt = icmp ult ptr %p, %hi
  %both = select i1 %ge, i1 %lt, i1 false
  %want = select i1 %both, i8 %c, i8 90
  ret i8 %want
}

; `a || b ? x : y` is `a ? x : (b ? x : y)`.
define i16 @eithersel(i8 %a, i8 %b, i8 %c, i16 %x, i16 %y) {
; CHECK-LABEL: define i16 @eithersel(
; CHECK:         %r.rhs = select i1 %q, i16 %x, i16 %y
; CHECK-NEXT:    %r = select i1 %p, i16 %x, i16 %r.rhs
entry:
  %p = icmp ult i8 %a, %b
  %q = icmp eq i8 %b, %c
  %either = select i1 %p, i1 true, i1 %q
  %r = select i1 %either, i16 %x, i16 %y
  ret i16 %r
}

; Branched on, it is split into a branch on each compare, as the
; IRTranslator splits an AND, before CodeGenPrepare makes the select a
; diamond. Nothing is frozen: %lt is branched on only where the select read it.
; The split is first made ahead of the loop strength reducer, by a pass of
; its own, and is checked there.
define i1 @rangebranch(ptr %p, ptr %lo, ptr %hi) {
; BR-LABEL: define i1 @rangebranch(
; BR:          entry:
; BR-NOT:     freeze
; BR:         br i1 %ge, label %entry.rhs, label %out
; BR:       entry.rhs:
; BR-NEXT:    br i1 %lt, label %in, label %out
entry:
  %ge = icmp uge ptr %p, %lo
  %lt = icmp ult ptr %p, %hi
  %both = select i1 %ge, i1 %lt, i1 false
  br i1 %both, label %in, label %out

in:
  ret i1 true

out:
  ret i1 false
}

; `a || b`, with a phi in each successor: the one `a` reaches directly
; gains the new block with the same value.
define i8 @eitherphi(i8 %a, i8 %b, i8 %c) {
; BR-LABEL: define i8 @eitherphi(
; BR:            br i1 %x, label %yes, label %entry.rhs
; BR:          entry.rhs:
; BR-NEXT:       br i1 %y, label %yes, label %no
; BR:          yes:
; BR-NEXT:       %r = phi i8 [ 1, %entry ], [ 3, %no ], [ 1, %entry.rhs ]
entry:
  %x = icmp ult i8 %a, %b
  %y = icmp ult i8 %b, %c
  %either = select i1 %x, i1 true, i1 %y
  br i1 %either, label %yes, label %no

no:
  %z = icmp eq i8 %c, 0
  br i1 %z, label %yes, label %done

yes:
  %r = phi i8 [ 1, %entry ], [ 3, %no ]
  ret i8 %r

done:
  ret i8 2
}

; Where the select picks 0, x may be poison: it is frozen before the AND.
define i8 @andpoison(i8 %x, i8 noundef %a, i8 noundef %b) {
; CHECK-LABEL: define i8 @andpoison(
; CHECK:         %x.fr = freeze i8 %x
; CHECK:         %r = and i8 %r.mask, %x.fr
entry:
  %c = icmp ult i8 %a, %b
  %r = select i1 %c, i8 %x, i8 0
  ret i8 %r
}

; A value that cannot be poison is not frozen.
define i8 @andnoundef(i8 noundef %x, i8 noundef %a, i8 noundef %b) {
; CHECK-LABEL: define i8 @andnoundef(
; CHECK-NOT:     freeze
; CHECK:         %r = and i8 %r.mask, %x
entry:
  %c = icmp ult i8 %a, %b
  %r = select i1 %c, i8 %x, i8 0
  ret i8 %r
}

; A byte equality the carry does not answer is the unsigned compare that it
; is: a == b is (a - b) <u 1, and the mask comes from the carry.
; CHECK-LABEL: define i8 @eqmask(
; CHECK:         %c.x = sub i8 %a, %b
; CHECK-NEXT:    %c.u = icmp ult i8 %c.x, 1
; CHECK-NEXT:    %r.mask = sext i1 %c.u to i8
; CHECK-NEXT:    %r = or i8 %r.mask, %x
define i8 @eqmask(i8 noundef %x, i8 %a, i8 %b) {
  %c = icmp eq i8 %a, %b
  %r = select i1 %c, i8 -1, i8 %x
  ret i8 %r
}

; A signed order is the unsigned one with both sign bits flipped (adding
; 0x80); a
; constant operand takes its flip folded in. (a > -3 becomes a' >u 125,
; then a' >=u 126 for the carry.)
; CHECK-LABEL: define i8 @gtk(
; CHECK:         %a.f = add i8 %a, -128
; CHECK-NEXT:    %c.u = icmp uge i8 %a.f, 126
define i8 @gtk(i8 noundef %x, i8 %a) {
  %c = icmp sgt i8 %a, -3
  %r = select i1 %c, i8 -1, i8 %x
  ret i8 %r
}

; A bool that is no compare: its mask is its negation.
; CHECK-LABEL: define i8 @boolmask(
; CHECK:         %1 = zext i1 %c to i8
; CHECK-NEXT:    %r.mask = sub i8 0, %1
; CHECK-NEXT:    %r = or i8 %r.mask, %x
define i8 @boolmask(i8 noundef %x, i1 %c) {
  %r = select i1 %c, i8 -1, i8 %x
  ret i8 %r
}

; An equality only extended is rewritten in place.
; CHECK-LABEL: define i8 @eqval(
; CHECK:         %c.x = sub i8 %a, %b
; CHECK-NEXT:    %c.u = icmp ult i8 %c.x, 1
; CHECK-NEXT:    %v = zext i1 %c.u to i8
define i8 @eqval(i8 %a, i8 %b) {
  %c = icmp eq i8 %a, %b
  %v = zext i1 %c to i8
  ret i8 %v
}

; Negative: a word equality is left to branch (the word's difference and
; 16-bit mask cost more than the branch on the 6809), unless words are asked
; for (constant-time code with int masks).
; CHECK-LABEL: define i16 @eqword(
; CHECK:         %c = icmp eq i16 %a, %b
; W16-LABEL:   define i16 @eqword(
; W16:           %c.x = sub i16 %a, %b
; W16-NEXT:      %c.u = icmp ult i16 %c.x, 1
define i16 @eqword(i16 noundef %x, i16 %a, i16 %b) {
  %c = icmp eq i16 %a, %b
  %r = select i1 %c, i16 -1, i16 %x
  ret i16 %r
}
