; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -disable-lsr < %s | FileCheck %s

; A loop comparing bytes against one held in F, counted against a bound
; computed before it (the loop strength reducer's form of `j < size`). The
; bound is only ever a compare's second operand, which is read from the
; direct page in place, so it weighs less than the byte: the byte keeps F
; and is not spilled and reloaded on every pass for the bound to take W.

; CHECK-LABEL: check_block:
; CHECK:       std <__rs1
; CHECK:       .LBB0_2:
; CHECK:       cmpd <__rs1
; CHECK-NOT:   ldf {{[0-9]+}},s
; CHECK:       cmpf ,y+
target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@block_size = external hidden unnamed_addr global [32 x i16], align 1
@blocks = external hidden unnamed_addr global [32 x ptr], align 1
@block_data = external hidden unnamed_addr global [32 x i8], align 1
@.str.10 = external hidden unnamed_addr constant [34 x i8], align 1

; Function Attrs: minsize nofree nounwind optsize
define hidden fastcc range(i16 0, 2) i16 @check_block(ptr noundef %which, i16 noundef %i) unnamed_addr #0 {
entry:
  %arrayidx = getelementptr inbounds [2 x i8], ptr @block_size, i16 %i
  %0 = load i16, ptr %arrayidx, align 1, !tbaa !20
  %arrayidx1 = getelementptr inbounds i8, ptr @block_data, i16 %i
  %1 = load i8, ptr %arrayidx1, align 1, !tbaa !21
  %arrayidx2 = getelementptr inbounds [2 x i8], ptr @blocks, i16 %i
  %2 = load ptr, ptr %arrayidx2, align 1, !tbaa !23
  %tobool.not = icmp eq ptr %2, null
  br i1 %tobool.not, label %cleanup, label %for.cond.preheader

for.cond.preheader:                               ; preds = %entry
  %3 = sub i16 0, %0
  br label %for.cond

for.cond:                                         ; preds = %for.cond.preheader, %for.inc
  %lsr.iv1 = phi ptr [ %2, %for.cond.preheader ], [ %scevgep, %for.inc ]
  %lsr.iv = phi i16 [ 0, %for.cond.preheader ], [ %lsr.iv.next, %for.inc ]
  %exitcond.not = icmp eq i16 %3, %lsr.iv
  br i1 %exitcond.not, label %cleanup.loopexit, label %for.body

for.body:                                         ; preds = %for.cond
  %4 = load i8, ptr %lsr.iv1, align 1, !tbaa !21
  %cmp5.not = icmp eq i8 %4, %1
  %scevgep = getelementptr i8, ptr %lsr.iv1, i16 1
  br i1 %cmp5.not, label %for.inc, label %if.then7

if.then7:                                         ; preds = %for.body
  %5 = mul i16 %lsr.iv, -1
  %call = tail call i16 (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.10, ptr noundef %which, i16 noundef %i, i16 noundef %5) #1
  br label %cleanup

for.inc:                                          ; preds = %for.body
  %lsr.iv.next = add i16 %lsr.iv, -1
  br label %for.cond, !llvm.loop !28

cleanup.loopexit:                                 ; preds = %for.cond
  br label %cleanup

cleanup:                                          ; preds = %cleanup.loopexit, %if.then7, %entry
  %retval.0 = phi i16 [ 1, %if.then7 ], [ 0, %entry ], [ 0, %cleanup.loopexit ]
  ret i16 %retval.0
}

; Function Attrs: minsize nofree nounwind optsize
declare noundef i16 @printf(ptr noundef readonly captures(none), ...) local_unnamed_addr #0

attributes #0 = { minsize nofree nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #1 = { minsize optsize "no-builtin-copysignl" }

!llvm.module.flags = !{!8, !9}
!llvm.ident = !{!10}
!llvm.errno.tbaa = !{!13}

!8 = !{i32 8, !"PIC Level", i32 2}
!9 = !{i32 7, !"PIE Level", i32 2}
!10 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 0c9bc97270f3e744f4e54b0290aec26757326ef9)"}
!13 = !{!14, !16, i64 0}
!14 = !{!"__libc_errno", !16, i64 0}
!16 = !{!"int", !18, i64 0}
!18 = !{!"omnipotent char", !19, i64 0}
!19 = !{!"Simple C/C++ TBAA"}
!20 = !{!16, !16, i64 0}
!21 = !{!18, !18, i64 0}
!23 = !{!25, !25, i64 0}
!25 = !{!"p1 omnipotent char", !26, i64 0}
!26 = !{!"any pointer", !18, i64 0}
!28 = distinct !{!28, !29}
!29 = !{!"llvm.loop.mustprogress"}
