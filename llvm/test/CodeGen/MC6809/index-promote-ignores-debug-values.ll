; RUN: llc -mtriple=mc6809 -O2 -mc6809-enable-carry-masks=false -verify-machineinstrs < %s | FileCheck %s
; RUN: opt -passes=debugify -S < %s | llc -mtriple=mc6809 -O2 -mc6809-enable-carry-masks=false -verify-machineinstrs | FileCheck %s

; The count is stepped in an index register beside the two pointers. With
; debug information the code is the same: a debug value of a pointer is not
; a use of an index register, and takes no place among those the block has
; to share out.
;
; The branches on several conditions are left whole (the pass that splits
; them is off): split, each block has fewer values to place and the count
; has its register either way.

; CHECK-LABEL: strncmp:
; CHECK-NOT:     __rs
; CHECK:         ldy 12,s
; CHECK-NOT:     __rs
; CHECK:         cmpy #1
; CHECK-NOT:     __rs
; CHECK:         leay -2,y
; CHECK:       .Lfunc_end0:

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; Function Attrs: nofree norecurse nosync nounwind optsize memory(argmem: read)
define i16 @strncmp(ptr nofree noundef readonly captures(none) %s1, ptr nofree noundef readonly captures(none) %s2, i16 noundef %n) #0 {
entry:
  %cmp = icmp eq i16 %n, 0
  br i1 %cmp, label %return, label %while.cond.preheader

while.cond.preheader:                             ; preds = %entry
  %dec24 = add i16 %n, -1
  %0 = load i8, ptr %s1, align 1
  %1 = load i8, ptr %s2, align 1
  %cmp325 = icmp ne i8 %0, %1
  %cmp526 = icmp eq i16 %dec24, 0
  %or.cond27 = or i1 %cmp325, %cmp526
  %cmp828 = icmp eq i8 %0, 0
  %or.cond2229 = or i1 %cmp828, %or.cond27
  br i1 %or.cond2229, label %while.end, label %if.end11

if.end11:                                         ; preds = %while.cond.preheader, %if.end11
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

while.end:                                        ; preds = %if.end11, %while.cond.preheader
  %.lcssa23 = phi i8 [ %0, %while.cond.preheader ], [ %2, %if.end11 ]
  %.lcssa = phi i8 [ %1, %while.cond.preheader ], [ %3, %if.end11 ]
  %conv13 = zext i8 %.lcssa23 to i16
  %conv14 = zext i8 %.lcssa to i16
  %sub = sub nsw i16 %conv13, %conv14
  br label %return

return:                                           ; preds = %entry, %while.end
  %retval.0 = phi i16 [ %sub, %while.end ], [ 0, %entry ]
  ret i16 %retval.0
}

attributes #0 = { nounwind optsize }
