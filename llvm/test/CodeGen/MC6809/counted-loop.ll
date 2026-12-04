; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s --check-prefix=CHECK

; A counted loop steps its counter last, next to the branch, so the step's
; own flags are tested: no `tstb` or `cmpu #0`. A 16-bit counter goes in Y
; rather than U, whose `leau` sets no flags.

; while (n--) *d++ = *s++;  with a byte count
; CHECK-LABEL: copy:
; CHECK:       sta ,x+
; CHECK-NEXT:  decb
; CHECK-NEXT:  bne
define void @copy(ptr %d, ptr %s, i8 %n) {
entry:
  %z0 = icmp eq i8 %n, 0
  br i1 %z0, label %done, label %body
body:
  %i = phi i8 [ %i1, %body ], [ %n, %entry ]
  %pd = phi ptr [ %pd1, %body ], [ %d, %entry ]
  %ps = phi ptr [ %ps1, %body ], [ %s, %entry ]
  %i1 = add i8 %i, -1
  %ps1 = getelementptr inbounds i8, ptr %ps, i16 1
  %v = load i8, ptr %ps, align 1
  %pd1 = getelementptr inbounds i8, ptr %pd, i16 1
  store i8 %v, ptr %pd, align 1
  %z = icmp eq i8 %i1, 0
  br i1 %z, label %done, label %body
done:
  ret void
}

; while (n--) s += *a++;  with a 16-bit count
; CHECK-LABEL: sumz:
; CHECK:       addd ,x++
; CHECK-NEXT:  leay -1,y
; CHECK-NEXT:  bne
; CHECK-NOT:   cmpu
define i16 @sumz(ptr %a, i16 %n) {
entry:
  %z0 = icmp eq i16 %n, 0
  br i1 %z0, label %done, label %body
body:
  %i = phi i16 [ %i1, %body ], [ %n, %entry ]
  %p = phi ptr [ %p1, %body ], [ %a, %entry ]
  %s = phi i16 [ %s1, %body ], [ 0, %entry ]
  %i1 = add i16 %i, -1
  %p1 = getelementptr inbounds i8, ptr %p, i16 2
  %v = load i16, ptr %p, align 1
  %s1 = add i16 %v, %s
  %z = icmp eq i16 %i1, 0
  br i1 %z, label %done, label %body
done:
  %r = phi i16 [ 0, %entry ], [ %s1, %body ]
  ret i16 %r
}
