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

; A pointer kept for after the loop, beside the loop's two pointers and
; its count, is spilled round the loop once; the count still takes Y.
; CHECK-LABEL: copy_other:
; CHECK:       leay -1,y
; CHECK-NEXT:  bne

define ptr @copy_other(ptr %r, ptr %d, ptr %s, i16 %n) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %exit, label %loop

loop:
  %dp = phi ptr [ %d, %entry ], [ %dn, %loop ]
  %sp = phi ptr [ %s, %entry ], [ %sn, %loop ]
  %c = phi i16 [ %n, %entry ], [ %cn, %loop ]
  %b = load i8, ptr %sp
  store i8 %b, ptr %dp
  %dn = getelementptr i8, ptr %dp, i16 1
  %sn = getelementptr i8, ptr %sp, i16 1
  %cn = add i16 %c, -1
  %done = icmp eq i16 %cn, 0
  br i1 %done, label %exit, label %loop

exit:
  ret ptr %r
}

; Two loops, the count of the second carried through the first. With
; three index registers the first loop would hold four index values; the
; allocator then spilled one the loop uses and reloaded it every pass.
; The counts stay in the direct page and the loops spill nothing.
; CHECK-LABEL: ref_move:
; CHECK:       %for.body
; CHECK-NOT:   Folded
; CHECK:       %for.body4
; CHECK-NOT:   Folded
; CHECK:       %for.end

@temp = dso_local local_unnamed_addr global [200 x i8] zeroinitializer, align 1

; Function Attrs: nofree norecurse nosync nounwind optsize memory(readwrite, inaccessiblemem: none, target_mem: none)
define dso_local void @ref_move(ptr nofree noundef writeonly captures(none) %dst, ptr nofree noundef readonly captures(none) %src, i16 noundef %n) local_unnamed_addr {
entry:
  %cmp18.not = icmp eq i16 %n, 0
  br i1 %cmp18.not, label %for.end9, label %for.body

for.body:                                         ; preds = %entry, %for.body
  %i.019 = phi i16 [ %inc, %for.body ], [ 0, %entry ]
  %arrayidx = getelementptr inbounds nuw i8, ptr %src, i16 %i.019
  %0 = load i8, ptr %arrayidx, align 1
  %arrayidx1 = getelementptr inbounds nuw i8, ptr @temp, i16 %i.019
  store i8 %0, ptr %arrayidx1, align 1
  %inc = add nuw nsw i16 %i.019, 1
  %exitcond.not = icmp eq i16 %inc, %n
  br i1 %exitcond.not, label %for.body4, label %for.body

for.body4:                                        ; preds = %for.body, %for.body4
  %i.121 = phi i16 [ %inc8, %for.body4 ], [ 0, %for.body ]
  %arrayidx5 = getelementptr inbounds nuw i8, ptr @temp, i16 %i.121
  %1 = load i8, ptr %arrayidx5, align 1
  %arrayidx6 = getelementptr inbounds nuw i8, ptr %dst, i16 %i.121
  store i8 %1, ptr %arrayidx6, align 1
  %inc8 = add nuw nsw i16 %i.121, 1
  %exitcond22.not = icmp eq i16 %inc8, %n
  br i1 %exitcond22.not, label %for.end9, label %for.body4

for.end9:                                         ; preds = %for.body4, %entry
  ret void
}
