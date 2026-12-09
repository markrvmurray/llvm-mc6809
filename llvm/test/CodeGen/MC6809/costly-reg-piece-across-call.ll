; RUN: llc -mtriple=mc6809 -O1 -verify-machineinstrs < %s | FileCheck %s
;
; The loop that fills the buffer in picolibc's test-memset, at -Og for the
; 6309: buf[p] = expect(p), where expect folds a table entry for each byte
; of p into a checksum and shifts p by a variable count to get the byte, a
; call to __lshrhi3 on every pass of the inner loop.
;
; p is live across that call. Every imaginary register is lost over a call,
; so the register allocator split p around the call and kept the rest of it
; in __rs0: each pass stored p to its stack slot before the call and loaded
; it back into __rs0 after it. The same happened to the shift count once its
; add was kept as one 16-bit instruction. The pieces' edges outweigh their
; uses, so they are spilled instead and the loop uses the slots directly; no
; imaginary register is left in the function.
;
; CHECK-LABEL: fill:
; CHECK-NOT:   __rs
; CHECK:       lbsr __lshrhi3
; CHECK-NOT:   __rs
; CHECK:       addw #8
; CHECK-NOT:   __rs
; CHECK:       rts

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809"

@crc_table = internal unnamed_addr global [256 x i8] zeroinitializer, align 1
@buf = dso_local local_unnamed_addr global [1024 x i8] zeroinitializer, align 1

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(write, argmem: none, inaccessiblemem: readwrite, target_mem: none)
define dso_local void @set(i16 noundef %i, i8 noundef zeroext %v) local_unnamed_addr #0 {
entry:
  %arrayidx = getelementptr inbounds i8, ptr @crc_table, i16 %i
  store i8 %v, ptr %arrayidx, align 1, !tbaa !8
  notail call void (...) @llvm.fake.use(i8 %v) #3
  notail call void (...) @llvm.fake.use(i16 %i) #3
  ret void
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.fake.use(...) #1

; Function Attrs: nofree norecurse nosync nounwind memory(readwrite, argmem: none, target_mem: none)
define dso_local void @fill() local_unnamed_addr #2 {
entry:
  br label %for.body.i.preheader

for.body.i.preheader:                             ; preds = %entry, %expect.exit
  %p.05 = phi i16 [ 0, %entry ], [ %inc, %expect.exit ]
  br label %for.body.i

for.body.i:                                       ; preds = %for.body.i.preheader, %for.body.i
  %c.014.i = phi i8 [ %xor12.i, %for.body.i ], [ -1, %for.body.i.preheader ]
  %i.013.i = phi i16 [ %inc.i, %for.body.i ], [ 0, %for.body.i.preheader ]
  %mul.i = shl nuw nsw i16 %i.013.i, 3
  %shr.i = lshr i16 %p.05, %mul.i
  %idxprom.i = and i16 %shr.i, 255
  %arrayidx.i = getelementptr inbounds nuw i8, ptr @crc_table, i16 %idxprom.i
  %0 = load i8, ptr %arrayidx.i, align 1, !tbaa !8
  %xor12.i = xor i8 %0, %c.014.i
  %inc.i = add nuw nsw i16 %i.013.i, 1
  %cmp.i = icmp eq i16 %i.013.i, 0
  br i1 %cmp.i, label %for.body.i, label %expect.exit, !llvm.loop !9

expect.exit:                                      ; preds = %for.body.i
  %arrayidx = getelementptr inbounds nuw i8, ptr @buf, i16 %p.05
  store i8 %xor12.i, ptr %arrayidx, align 1, !tbaa !8
  %inc = add nuw nsw i16 %p.05, 1
  %exitcond.not = icmp eq i16 %inc, 1024
  br i1 %exitcond.not, label %for.end, label %for.body.i.preheader, !llvm.loop !12

for.end:                                          ; preds = %expect.exit
  notail call void (...) @llvm.fake.use(i16 1024) #3
  ret void
}

attributes #0 = { mustprogress nofree norecurse nosync nounwind willreturn memory(write, argmem: none, inaccessiblemem: readwrite, target_mem: none) "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #2 = { nofree norecurse nosync nounwind memory(readwrite, argmem: none, target_mem: none) "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #3 = { nounwind }

!llvm.module.flags = !{!0, !1}
!llvm.ident = !{!2}
!llvm.errno.tbaa = !{!3}

!0 = !{i32 8, !"PIC Level", i32 2}
!1 = !{i32 7, !"PIE Level", i32 2}
!2 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 730ea79102ceea96852334fe138268c82cf22a7b)"}
!3 = !{!4, !5, i64 0}
!4 = !{!"__libc_errno", !5, i64 0}
!5 = !{!"int", !6, i64 0}
!6 = !{!"omnipotent char", !7, i64 0}
!7 = !{!"Simple C/C++ TBAA"}
!8 = !{!6, !6, i64 0}
!9 = distinct !{!9, !10, !11}
!10 = !{!"llvm.loop.mustprogress"}
!11 = !{!"llvm.loop.unroll.disable"}
!12 = distinct !{!12, !10, !11}
