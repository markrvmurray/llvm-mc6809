; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s --check-prefix=HD6309

; A loop with two pointers and a 16-bit count. On the 6809 the count may
; take a third index register (Y here, beside X and U): `leay -1,y ; bne`,
; rather than a direct-page register stepped through D, which holds the
; loop's bytes and is saved round every step. The 6309 counts in W.

; CHECK-LABEL: differ:
; CHECK:       pshs u,y
; CHECK-NOT:   __rs0
; CHECK:       leay -1,y
; CHECK-NEXT:  bne
; CHECK:       puls u,y,pc

; HD6309-LABEL: differ:
; HD6309-NOT:   pshs u,y
; HD6309:       addw #-1
; HD6309-NEXT:  bne
define i8 @differ(ptr %p, ptr %q, i16 %n) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %exit, label %loop

loop:
  %pp = phi ptr [ %p, %entry ], [ %pn, %loop ]
  %qp = phi ptr [ %q, %entry ], [ %qn, %loop ]
  %c = phi i16 [ %n, %entry ], [ %cn, %loop ]
  %acc = phi i8 [ 0, %entry ], [ %accn, %loop ]
  %a = load i8, ptr %pp
  %b = load i8, ptr %qp
  %x = xor i8 %a, %b
  %accn = or i8 %acc, %x
  %pn = getelementptr i8, ptr %pp, i16 1
  %qn = getelementptr i8, ptr %qp, i16 1
  %cn = add i16 %c, -1
  %done = icmp eq i16 %cn, 0
  br i1 %done, label %exit, label %loop

exit:
  %r = phi i8 [ 0, %entry ], [ %accn, %loop ]
  ret i8 %r
}
