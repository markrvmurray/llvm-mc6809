; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,MC6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,HD6309

; Euclid by subtraction, as clang leaves it once the tail recursion is a loop.
; `a` arrives in X and is banked as an index value; `b` is an accumulator
; value. The `a > b` branch is one compare and branch. It used to be a
; compare, a 0 or 1 made from the flags and a test of that: a byte in B live
; across three blocks, which kept both words of the loop out of D, so both
; lived in direct-page registers and were loaded again on every pass.

; CHECK-LABEL: gcd:
; CHECK-NOT:   ldb #1
; CHECK-NOT:   ldf #1
; One of the two words stays in D for the whole loop.
; MC6809:      cmpd <__rs0
; MC6809:      beq
; MC6809:      cmpd <__rs0
; MC6809:      {{blo|bhi}}
; MC6809:      subd <__rs0
; MC6809:      bra
; HD6309:      cmpr d,w
; HD6309:      beq
; HD6309:      cmpr d,w
; HD6309:      {{blo|bhi}}
; HD6309:      subr {{[dw]}},{{[dw]}}
; CHECK:       rts
define i16 @gcd(i16 %a, i16 %b) {
entry:
  %a0 = icmp eq i16 %a, 0
  br i1 %a0, label %return, label %check_b

check_b:
  %b0 = icmp eq i16 %b, 0
  br i1 %b0, label %return, label %outer

outer:
  %x = phi i16 [ %xs, %x_bigger ], [ %a, %check_b ]
  %y0 = phi i16 [ %y, %x_bigger ], [ %b, %check_b ]
  br label %inner

inner:
  %y = phi i16 [ %ys, %y_bigger ], [ %y0, %outer ]
  %eq = icmp eq i16 %x, %y
  br i1 %eq, label %return, label %order

order:
  %gt = icmp ugt i16 %x, %y
  br i1 %gt, label %x_bigger, label %y_bigger

x_bigger:
  %xs = sub nuw i16 %x, %y
  br label %outer

y_bigger:
  %ys = sub nuw i16 %y, %x
  br label %inner

return:
  %r = phi i16 [ %b, %entry ], [ %a, %check_b ], [ %x, %inner ]
  ret i16 %r
}

; The index word is the result of a library call, which already has an index
; class when the branch is selected: it is copied to the accumulator bank for
; the compare. Without that, the compare was turned into 0 or 1 again, and
; the branches tested constants (`clrb ; bne`, `ldb #1 ; beq`).
; CHECK-LABEL: already_index:
; CHECK-NOT:   ldb #1
; CHECK-NOT:   ldf #1
; MC6809:      cmpd <__rs0
; HD6309:      cmpr d,w
; CHECK-NEXT:  bge
; CHECK-NOT:   clr{{[bf]}}
; CHECK:       puls u,pc
define ptr @already_index(ptr %p, i16 %n, i16 %m, ptr %base) {
entry:
  %shifted = ashr i16 %m, %n
  %word = load i32, ptr %p, align 1
  %low = trunc i32 %word to i16
  %below = icmp slt i16 %shifted, %low
  br i1 %below, label %below_low, label %found

found:
  %at = getelementptr [2 x i8], ptr %base, i16 %low
  ret ptr %at

below_low:
  %positive = icmp sgt i16 %shifted, 0
  br i1 %positive, label %none, label %none2

none:
  ret ptr null

none2:
  ret ptr null
}

; A pointer compared with a constant and selected on, as duplocale's
; `l == LC_GLOBAL_LOCALE ? __global_locale : l`, is compared where it is,
; `cmpx #-1`, and branched on: not put in D against a register holding the
; constant, nor made into 0 or 1.
; CHECK-LABEL: index_against_constant:
; CHECK:       cmpx #-1
; CHECK-NEXT:  bne
; CHECK:       rts
@global_locale = global ptr null
define ptr @index_against_constant(ptr %l) {
  %is_global = icmp eq ptr %l, inttoptr (i16 -1 to ptr)
  %g = load ptr, ptr @global_locale, align 1
  %r = select i1 %is_global, ptr %g, ptr %l
  ret ptr %r
}
