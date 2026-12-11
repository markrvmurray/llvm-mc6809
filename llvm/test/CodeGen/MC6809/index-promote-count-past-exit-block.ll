; RUN: llc -O1 -stop-after=mc6809-fold-bank-cross < %s | FileCheck %s --check-prefix=MIR
; RUN: llc -O1 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=ASM
;
; picolibc's memrchr at -Og. Its word loop is short of accumulators, so the
; count is stepped in an index register, and crosses to the accumulator bank
; on the way out of the loop. The edges out of this loop have blocks of
; their own: each puts the pointer back where it was before its last step
; (`leau 4,u` or `leax 4,x`), which the code after the loop wants. The phi after the loop
; then takes the count from those blocks and not from the loop's, and that
; is as much an edge out of the loop: the copy between the banks goes in the
; block that is there. Taken for an edge outside any loop, it tied the count
; to the accumulator bank, and the loop stepped it through the frame
; (`ldd 14,s ; addd #-4 ; ... ; std 14,s`).

; MIR-LABEL: bb.{{[0-9]+}}.if.end32:
; MIR:         %{{[0-9]+}}:index16 = PHI
; MIR-NEXT:    %{{[0-9]+}}:index16 = PHI

; ASM-LABEL: memrchr:
; ASM:       leay -4,y
; ASM-NEXT:  lea{{[xu]}} -4,{{[xu]}}
; ASM-NEXT:  cmpy #3
; ASM-NEXT:  bls

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; Function Attrs: nofree norecurse nosync nounwind memory(argmem: read, inaccessiblemem: readwrite)
define dso_local ptr @memrchr(ptr noundef %src_void, i16 noundef %c, i16 noundef %length) local_unnamed_addr #0 {
entry:
  %add.ptr = getelementptr inbounds nuw i8, ptr %src_void, i16 %length
  %0 = trunc i16 %c to i8
  %scevgep = getelementptr i8, ptr %src_void, i16 -1
  br label %while.cond

while.cond:                                       ; preds = %if.end, %entry
  %length.addr.0 = phi i16 [ %length, %entry ], [ %dec, %if.end ]
  %add.ptr.pn = phi ptr [ %add.ptr, %entry ], [ %src.0, %if.end ]
  %src.0 = getelementptr inbounds i8, ptr %add.ptr.pn, i16 -1
  %1 = ptrtoint ptr %add.ptr.pn to i16
  %and = and i16 %1, 3
  %tobool.not = icmp eq i16 %and, 0
  br i1 %tobool.not, label %while.end, label %while.body

while.body:                                       ; preds = %while.cond
  %tobool3.not = icmp eq i16 %length.addr.0, 0
  br i1 %tobool3.not, label %cleanup, label %if.end

if.end:                                           ; preds = %while.body
  %dec = add i16 %length.addr.0, -1
  %2 = load i8, ptr %src.0, align 1, !tbaa !10
  %cmp = icmp eq i8 %2, %0
  br i1 %cmp, label %cleanup, label %while.cond, !llvm.loop !11

while.end:                                        ; preds = %while.cond
  %cmp9 = icmp ult i16 %length.addr.0, 4
  br i1 %cmp9, label %if.end38, label %if.then11

if.then11:                                        ; preds = %while.end
  %conv.mask = and i16 %c, 255
  %narrow = mul nuw i16 %conv.mask, 257
  %or = zext i16 %narrow to i32
  %or17 = mul nuw i32 %or, 65537
  %asrc.0105 = getelementptr inbounds i8, ptr %add.ptr.pn, i16 -4
  %3 = load i32, ptr %asrc.0105, align 1, !tbaa !14
  %xor131 = xor i32 %3, %or17
  %4 = sub i32 16843008, %xor131
  %5 = or i32 %4, %xor131
  %6 = and i32 %5, -2139062144
  %tobool30.not132 = icmp eq i32 %6, -2139062144
  br i1 %tobool30.not132, label %if.end32, label %while.end35

while.body26:                                     ; preds = %if.end32
  %7 = load i32, ptr %asrc.0, align 1, !tbaa !14
  %xor = xor i32 %7, %or17
  %8 = sub i32 16843008, %xor
  %9 = or i32 %8, %xor
  %10 = and i32 %9, -2139062144
  %tobool30.not = icmp eq i32 %10, -2139062144
  br i1 %tobool30.not, label %if.end32, label %while.end35, !llvm.loop !16

if.end32:                                         ; preds = %while.body26, %if.then11
  %length.addr.1106134 = phi i16 [ %sub33, %while.body26 ], [ %length.addr.0, %if.then11 ]
  %asrc.0108133 = phi ptr [ %asrc.0, %while.body26 ], [ %asrc.0105, %if.then11 ]
  %sub33 = add i16 %length.addr.1106134, -4
  %asrc.0 = getelementptr inbounds i8, ptr %asrc.0108133, i16 -4
  %cmp24 = icmp ugt i16 %sub33, 3
  br i1 %cmp24, label %while.body26, label %if.end32.while.end35_crit_edge, !llvm.loop !16

if.end32.while.end35_crit_edge:                   ; preds = %if.end32
  br label %while.end35, !llvm.loop !16

while.end35:                                      ; preds = %if.end32.while.end35_crit_edge, %while.body26, %if.then11
  %length.addr.1.lcssa = phi i16 [ %length.addr.0, %if.then11 ], [ %sub33, %if.end32.while.end35_crit_edge ], [ %sub33, %while.body26 ]
  %add.ptr.pn.pn.lcssa = phi ptr [ %add.ptr.pn, %if.then11 ], [ %asrc.0108133, %if.end32.while.end35_crit_edge ], [ %asrc.0108133, %while.body26 ]
  %asrc.0.lcssa = phi ptr [ %asrc.0105, %if.then11 ], [ %asrc.0, %if.end32.while.end35_crit_edge ], [ %asrc.0, %while.body26 ]
  %add.ptr37 = getelementptr inbounds i8, ptr %add.ptr.pn.pn.lcssa, i16 -1
  br label %if.end38

if.end38:                                         ; preds = %while.end35, %while.end
  %length.addr.2 = phi i16 [ %length.addr.0, %while.end ], [ %length.addr.1.lcssa, %while.end35 ]
  %src.1 = phi ptr [ %src.0, %while.end ], [ %add.ptr37, %while.end35 ]
  %asrc.1 = phi ptr [ undef, %while.end ], [ %asrc.0.lcssa, %while.end35 ]
  %mask.1 = phi i32 [ undef, %while.end ], [ %or17, %while.end35 ]
  %dec40109 = add i16 %length.addr.2, -1
  %tobool41.not110 = icmp eq i16 %length.addr.2, 0
  br i1 %tobool41.not110, label %cleanup, label %while.body42.lr.ph

while.body42.lr.ph:                               ; preds = %if.end38
  %11 = trunc i16 %c to i8
  %12 = sub i16 0, %length.addr.2
  %scevgep123 = getelementptr i8, ptr %src.1, i16 %12
  br label %while.body42

while.body42:                                     ; preds = %if.end48, %while.body42.lr.ph
  %dec40112 = phi i16 [ %dec40109, %while.body42.lr.ph ], [ %dec40, %if.end48 ]
  %src.2111 = phi ptr [ %src.1, %while.body42.lr.ph ], [ %incdec.ptr49, %if.end48 ]
  %13 = load i8, ptr %src.2111, align 1, !tbaa !10
  %cmp45 = icmp eq i8 %13, %11
  br i1 %cmp45, label %cleanup, label %if.end48

if.end48:                                         ; preds = %while.body42
  %incdec.ptr49 = getelementptr inbounds i8, ptr %src.2111, i16 -1
  %dec40 = add i16 %dec40112, -1
  %tobool41.not = icmp eq i16 %dec40112, 0
  br i1 %tobool41.not, label %cleanup, label %while.body42, !llvm.loop !17

cleanup:                                          ; preds = %if.end48, %while.body42, %if.end38, %if.end, %while.body
  %retval.0 = phi ptr [ null, %if.end38 ], [ null, %if.end48 ], [ %src.2111, %while.body42 ], [ null, %while.body ], [ %src.0, %if.end ]
  %length.addr.4 = phi i16 [ %dec40109, %if.end38 ], [ -1, %if.end48 ], [ %dec40112, %while.body42 ], [ -1, %while.body ], [ %dec, %if.end ]
  %src.3 = phi ptr [ %src.1, %if.end38 ], [ %scevgep123, %if.end48 ], [ %src.2111, %while.body42 ], [ %scevgep, %while.body ], [ %src.0, %if.end ]
  %asrc.2 = phi ptr [ %asrc.1, %if.end38 ], [ %asrc.1, %while.body42 ], [ %asrc.1, %if.end48 ], [ undef, %while.body ], [ undef, %if.end ]
  %mask.2 = phi i32 [ %mask.1, %if.end38 ], [ %mask.1, %while.body42 ], [ %mask.1, %if.end48 ], [ undef, %while.body ], [ undef, %if.end ]
  %conv = trunc i16 %c to i8
  notail call void (...) @llvm.fake.use(i16 32) #2
  notail call void (...) @llvm.fake.use(i32 %mask.2) #2
  notail call void (...) @llvm.fake.use(ptr %asrc.2) #2
  notail call void (...) @llvm.fake.use(i8 %conv) #2
  notail call void (...) @llvm.fake.use(ptr %src.3) #2
  notail call void (...) @llvm.fake.use(i16 %length.addr.4) #2
  notail call void (...) @llvm.fake.use(i16 %c) #2
  notail call void (...) @llvm.fake.use(ptr %src_void) #2
  ret ptr %retval.0
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.fake.use(...) #1

attributes #0 = { nofree norecurse nosync nounwind memory(argmem: read, inaccessiblemem: readwrite) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #2 = { nounwind }

!llvm.errno.tbaa = !{!5}

!5 = !{!6, !7, i64 0}
!6 = !{!"__libc_errno", !7, i64 0}
!7 = !{!"int", !8, i64 0}
!8 = !{!"omnipotent char", !9, i64 0}
!9 = !{!"Simple C/C++ TBAA"}
!10 = !{!8, !8, i64 0}
!11 = distinct !{!11, !12, !13}
!12 = !{!"llvm.loop.mustprogress"}
!13 = !{!"llvm.loop.unroll.disable"}
!14 = !{!15, !15, i64 0}
!15 = !{!"long", !8, i64 0}
!16 = distinct !{!16, !12, !13}
!17 = distinct !{!17, !12, !13}
