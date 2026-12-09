; RUN: llc -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -O2 -verify-machineinstrs -compact-region-no-costly-evict=false < %s \
; RUN:   | FileCheck %s --check-prefix=EVICT
;
; newlib's memcpy-1 test at -Oz (picolibc), its main as clang leaves it. The
; loop that checks the destination byte by byte holds its counter in D where
; it is stepped and compared, and stacks it across the calls that report an
; error. The register allocator splits the counter around that compact
; region, and the region's interval found D taken by a piece of the same
; counter and evicted an argument of the error calls from __rs0 instead: an
; imaginary register, direct-page memory. That argument, split in turn,
; evicted the next one from __rs1, and so on down to __rs2, so each pass
; through the loop moved three values round the imaginary registers and
; back, about a third more cycles for the whole test.
;
; A compact region's interval that would be spilled rather than take a
; register with a per-use cost does not evict a value from one either. The
; loop still reads the error calls' arguments from the imaginary registers;
; it no longer moves them from one to another.
;
; CHECK-LABEL: main:
; CHECK:       ; %for.cond52
; CHECK-NOT:   stx <__rs{{[012]}}
; CHECK:       ; %for.cond97.preheader
;
; EVICT-LABEL: main:
; EVICT:       ; %for.cond52
; EVICT:       ldx <__rs1
; EVICT-NEXT:  stx <__rs2
; EVICT-NEXT:  ldx <__rs0
; EVICT-NEXT:  stx <__rs1
; EVICT:       ; %for.cond97.preheader

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@errors = dso_local local_unnamed_addr global i16 0, align 1
@.str.1 = private unnamed_addr constant [151 x i8] c"\0AFailed: wrong return value in memcpy of %u bytes with src_align %u and dst_align %u. Return value and dest should be the same(ret is %p, dest is %p)\0A\00", align 1
@.str.2 = private unnamed_addr constant [114 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u before the start of dest is not 0.\0A\00", align 1
@.str.3 = private unnamed_addr constant [113 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u in dest and src are not the same.\0A\00", align 1
@.str.4 = private unnamed_addr constant [111 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u after the end of dest is not 0.\0A\00", align 1
@.str.5 = private unnamed_addr constant [99 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u of src is modified.\0A\00", align 1
@stderr = external local_unnamed_addr constant ptr, align 1
@.str.7 = private unnamed_addr constant [18 x i8] c"Too many errors.\0A\00", align 1

; Function Attrs: minsize noreturn nounwind optsize
define dso_local noundef i16 @main() local_unnamed_addr #0 {
entry:
  %src = alloca [1024 x i8], align 1
  %dest = alloca [1024 x i8], align 1
  %backup_src = alloca [1024 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %src) #7
  call void @llvm.lifetime.start.p0(ptr nonnull %dest) #7
  call void @llvm.lifetime.start.p0(ptr nonnull %backup_src) #7
  tail call void @srand(i16 noundef 1539) #8
  br label %for.cond

for.cond:                                         ; preds = %for.body, %entry
  %i.0 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %exitcond.not = icmp eq i16 %i.0, 1024
  br i1 %exitcond.not, label %for.cond5.preheader, label %for.body

for.cond5.preheader:                              ; preds = %for.cond
  %add.ptr = getelementptr inbounds nuw i8, ptr %dest, i16 256
  br label %for.cond5

for.body:                                         ; preds = %for.cond
  %call = tail call i16 @rand() #8
  %0 = trunc i16 %call to i8
  %conv2 = or i8 %0, 1
  %arrayidx = getelementptr inbounds nuw i8, ptr %src, i16 %i.0
  store i8 %conv2, ptr %arrayidx, align 1, !tbaa !8
  %arrayidx4 = getelementptr inbounds nuw i8, ptr %backup_src, i16 %i.0
  store i8 %conv2, ptr %arrayidx4, align 1, !tbaa !8
  %inc = add nuw nsw i16 %i.0, 1
  br label %for.cond, !llvm.loop !9

for.cond5:                                        ; preds = %for.inc118, %for.cond5.preheader
  %i.1 = phi i16 [ %i.2, %for.inc118 ], [ 1024, %for.cond5.preheader ]
  %sa.0 = phi i16 [ %inc119, %for.inc118 ], [ 0, %for.cond5.preheader ]
  %exitcond190.not = icmp eq i16 %sa.0, 4
  br i1 %exitcond190.not, label %for.end120, label %for.cond9.preheader

for.cond9.preheader:                              ; preds = %for.cond5
  %uglygep191 = getelementptr i8, ptr %src, i16 %sa.0
  br label %for.cond9

for.cond9:                                        ; preds = %for.inc115, %for.cond9.preheader
  %i.2 = phi i16 [ %i.3, %for.inc115 ], [ %i.1, %for.cond9.preheader ]
  %da.0 = phi i16 [ %inc116, %for.inc115 ], [ 0, %for.cond9.preheader ]
  %exitcond188.not = icmp eq i16 %da.0, 4
  br i1 %exitcond188.not, label %for.inc118, label %for.cond13.preheader

for.cond13.preheader:                             ; preds = %for.cond9
  %uglygep = getelementptr i8, ptr %add.ptr, i16 %da.0
  %1 = sub nuw nsw i16 768, %da.0
  %add = or disjoint i16 %da.0, 256
  %invariant.op195 = sub i16 -256, %da.0
  br label %for.cond13

for.cond13:                                       ; preds = %for.end111, %for.cond13.preheader
  %i.3 = phi i16 [ %i.4, %for.end111 ], [ %i.2, %for.cond13.preheader ]
  %n.0 = phi i16 [ %inc113, %for.end111 ], [ 1, %for.cond13.preheader ]
  %exitcond187.not = icmp eq i16 %n.0, 129
  br i1 %exitcond187.not, label %for.inc115, label %for.body16

for.body16:                                       ; preds = %for.cond13
  %putchar182 = call i16 @putchar(i16 46)
  br label %for.cond18

for.cond18:                                       ; preds = %for.body21, %for.body16
  %j.0 = phi i16 [ 0, %for.body16 ], [ %inc24, %for.body21 ]
  %exitcond184.not = icmp eq i16 %j.0, 1024
  br i1 %exitcond184.not, label %for.end25, label %for.body21

for.body21:                                       ; preds = %for.cond18
  %arrayidx22 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.0
  store i8 0, ptr %arrayidx22, align 1, !tbaa !8
  %inc24 = add nuw nsw i16 %j.0, 1
  br label %for.cond18, !llvm.loop !11

for.end25:                                        ; preds = %for.cond18
  %call37 = call ptr @__memcpy_chk(ptr noundef nonnull %uglygep, ptr noundef nonnull %uglygep191, i16 noundef %n.0, i16 noundef %1) #8
  %cmp47.not = icmp eq ptr %call37, %uglygep
  br i1 %cmp47.not, label %if.end, label %if.then

if.then:                                          ; preds = %for.end25
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.1, i16 noundef %n.0, i16 noundef %sa.0, i16 noundef %da.0, ptr noundef %call37, ptr noundef nonnull %uglygep) #9
  br label %if.end

if.end:                                           ; preds = %if.then, %for.end25
  %add66 = add nuw nsw i16 %n.0, %add
  %2 = add nuw nsw i16 %da.0, %n.0
  %invariant.op = sub i16 -256, %2
  br label %for.cond52

for.cond52:                                       ; preds = %for.inc94, %if.end
  %i.4 = phi i16 [ %i.3, %if.end ], [ %i.5, %for.inc94 ]
  %j.1 = phi i16 [ 0, %if.end ], [ %inc95, %for.inc94 ]
  %exitcond185.not = icmp eq i16 %j.1, 1024
  br i1 %exitcond185.not, label %for.cond97.preheader, label %for.body55

for.cond97.preheader:                             ; preds = %for.cond52
  %arrayidx101 = getelementptr inbounds i8, ptr %src, i16 %i.4
  %arrayidx103 = getelementptr inbounds i8, ptr %backup_src, i16 %i.4
  %3 = load i8, ptr %arrayidx103, align 1, !tbaa !8
  br label %for.cond97

for.body55:                                       ; preds = %for.cond52
  %cmp56 = icmp samesign ult i16 %j.1, %add
  br i1 %cmp56, label %if.then58, label %if.else

if.then58:                                        ; preds = %for.body55
  %arrayidx59 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1
  %4 = load i8, ptr %arrayidx59, align 1, !tbaa !8
  %cmp61.not = icmp eq i8 %4, 0
  br i1 %cmp61.not, label %for.inc94, label %if.then63

if.then63:                                        ; preds = %if.then58
  %sub = sub nsw i16 256, %j.1
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.2, i16 noundef %n.0, i16 noundef %sa.0, i16 noundef %da.0, i16 noundef %sub) #9
  br label %for.inc94

if.else:                                          ; preds = %for.body55
  %cmp67 = icmp samesign ult i16 %j.1, %add66
  br i1 %cmp67, label %if.then69, label %if.else82

if.then69:                                        ; preds = %if.else
  %sub71.reass.reass = add i16 %j.1, %invariant.op195
  %arrayidx72 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1
  %5 = load i8, ptr %arrayidx72, align 1, !tbaa !8
  %arrayidx76 = getelementptr inbounds i8, ptr %uglygep191, i16 %sub71.reass.reass
  %6 = load i8, ptr %arrayidx76, align 1, !tbaa !8
  %cmp78.not = icmp eq i8 %5, %6
  br i1 %cmp78.not, label %for.inc94, label %if.then80

if.then80:                                        ; preds = %if.then69
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.3, i16 noundef %n.0, i16 noundef %sa.0, i16 noundef %da.0, i16 noundef %sub71.reass.reass) #9
  br label %for.inc94

if.else82:                                        ; preds = %if.else
  %arrayidx83 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1
  %7 = load i8, ptr %arrayidx83, align 1, !tbaa !8
  %cmp85.not = icmp eq i8 %7, 0
  br i1 %cmp85.not, label %for.inc94, label %if.then87

if.then87:                                        ; preds = %if.else82
  %sub90.reass.reass = add i16 %j.1, %invariant.op
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.4, i16 noundef %n.0, i16 noundef %sa.0, i16 noundef %da.0, i16 noundef %sub90.reass.reass) #9
  br label %for.inc94

for.inc94:                                        ; preds = %if.then87, %if.else82, %if.then80, %if.then69, %if.then63, %if.then58
  %i.5 = phi i16 [ %i.4, %if.then63 ], [ %i.4, %if.then58 ], [ %sub71.reass.reass, %if.then80 ], [ %sub71.reass.reass, %if.then69 ], [ %i.4, %if.then87 ], [ %i.4, %if.else82 ]
  %inc95 = add nuw nsw i16 %j.1, 1
  br label %for.cond52, !llvm.loop !12

for.cond97:                                       ; preds = %for.inc109, %for.cond97.preheader
  %j.2 = phi i16 [ %inc110, %for.inc109 ], [ 0, %for.cond97.preheader ]
  %exitcond186.not = icmp eq i16 %j.2, 1024
  br i1 %exitcond186.not, label %for.end111, label %for.body100

for.body100:                                      ; preds = %for.cond97
  %8 = load i8, ptr %arrayidx101, align 1, !tbaa !8
  %cmp105.not = icmp eq i8 %8, %3
  br i1 %cmp105.not, label %for.inc109, label %if.then107

if.then107:                                       ; preds = %for.body100
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.5, i16 noundef %n.0, i16 noundef %sa.0, i16 noundef %da.0, i16 noundef %j.2) #9
  br label %for.inc109

for.inc109:                                       ; preds = %if.then107, %for.body100
  %inc110 = add nuw nsw i16 %j.2, 1
  br label %for.cond97, !llvm.loop !13

for.end111:                                       ; preds = %for.cond97
  %inc113 = add nuw nsw i16 %n.0, 1
  br label %for.cond13, !llvm.loop !14

for.inc115:                                       ; preds = %for.cond13
  %inc116 = add nuw nsw i16 %da.0, 1
  br label %for.cond9, !llvm.loop !15

for.inc118:                                       ; preds = %for.cond9
  %inc119 = add nuw nsw i16 %sa.0, 1
  br label %for.cond5, !llvm.loop !16

for.end120:                                       ; preds = %for.cond5
  %putchar = call i16 @putchar(i16 10)
  %9 = load i16, ptr @errors, align 1, !tbaa !17
  %cmp122.not = icmp eq i16 %9, 0
  br i1 %cmp122.not, label %if.end125, label %if.then124

if.then124:                                       ; preds = %for.end120
  call void @abort() #10
  unreachable

if.end125:                                        ; preds = %for.end120
  call void @exit(i16 noundef 0) #10
  unreachable
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

; Function Attrs: minsize optsize
declare void @srand(i16 noundef) local_unnamed_addr #2

; Function Attrs: minsize optsize
declare i16 @rand() local_unnamed_addr #2

; Function Attrs: minsize nounwind optsize
declare ptr @__memcpy_chk(ptr noundef, ptr noundef, i16 noundef, i16 noundef) local_unnamed_addr #3

; Function Attrs: minsize nounwind optsize
define internal void @print_error(ptr noundef %msg, ...) unnamed_addr #3 {
entry:
  %ap = alloca ptr, align 1
  %0 = load i16, ptr @errors, align 1, !tbaa !17
  %inc = add nsw i16 %0, 1
  store i16 %inc, ptr @errors, align 1, !tbaa !17
  %cmp = icmp eq i16 %inc, 11
  br i1 %cmp, label %if.then, label %if.else

if.then:                                          ; preds = %entry
  %1 = load ptr, ptr @stderr, align 1, !tbaa !18
  %call = tail call i16 (ptr, ptr, ...) @fprintf(ptr noundef %1, ptr noundef nonnull @.str.7) #8
  br label %if.end5

if.else:                                          ; preds = %entry
  %cmp1 = icmp slt i16 %0, 10
  br i1 %cmp1, label %if.then2, label %if.end5

if.then2:                                         ; preds = %if.else
  call void @llvm.lifetime.start.p0(ptr nonnull %ap) #7
  call void @llvm.va_start.p0(ptr nonnull %ap)
  %2 = load ptr, ptr @stderr, align 1, !tbaa !18
  %3 = load ptr, ptr %ap, align 1, !tbaa !21
  %call3 = call i16 @vfprintf(ptr noundef %2, ptr noundef %msg, ptr noundef %3) #8
  call void @llvm.va_end.p0(ptr nonnull %ap)
  call void @llvm.lifetime.end.p0(ptr nonnull %ap) #7
  br label %if.end5

if.end5:                                          ; preds = %if.then2, %if.else, %if.then
  ret void
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

; Function Attrs: minsize noreturn nounwind optsize
declare void @abort() local_unnamed_addr #0

; Function Attrs: minsize noreturn optsize
declare void @exit(i16 noundef) local_unnamed_addr #4

; Function Attrs: minsize nounwind optsize
declare i16 @fprintf(ptr noundef, ptr noundef, ...) local_unnamed_addr #3

; Function Attrs: nocallback nofree nosync nounwind willreturn
declare void @llvm.va_start.p0(ptr) #5

; Function Attrs: minsize nounwind optsize
declare i16 @vfprintf(ptr noundef, ptr noundef, ptr noundef) local_unnamed_addr #3

; Function Attrs: nocallback nofree nosync nounwind willreturn
declare void @llvm.va_end.p0(ptr) #5

; Function Attrs: nofree nounwind
declare noundef i16 @putchar(i16 noundef) local_unnamed_addr #6

attributes #0 = { minsize noreturn nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { minsize optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #3 = { minsize nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #4 = { minsize noreturn optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #5 = { nocallback nofree nosync nounwind willreturn }
attributes #6 = { nofree nounwind }
attributes #7 = { nounwind }
attributes #8 = { minsize nounwind optsize "no-builtin-copysignl" }
attributes #9 = { minsize optsize "no-builtin-copysignl" }
attributes #10 = { minsize noreturn nounwind optsize "no-builtin-copysignl" }

!llvm.module.flags = !{!0, !1}
!llvm.ident = !{!2}
!llvm.errno.tbaa = !{!3}

!0 = !{i32 8, !"PIC Level", i32 2}
!1 = !{i32 7, !"PIE Level", i32 2}
!2 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 9add37d36a0b15d5eb7c9034d44805462bd17e21)"}
!3 = !{!4, !5, i64 0}
!4 = !{!"__libc_errno", !5, i64 0}
!5 = !{!"int", !6, i64 0}
!6 = !{!"omnipotent char", !7, i64 0}
!7 = !{!"Simple C/C++ TBAA"}
!8 = !{!6, !6, i64 0}
!9 = distinct !{!9, !10}
!10 = !{!"llvm.loop.mustprogress"}
!11 = distinct !{!11, !10}
!12 = distinct !{!12, !10}
!13 = distinct !{!13, !10}
!14 = distinct !{!14, !10}
!15 = distinct !{!15, !10}
!16 = distinct !{!16, !10}
!17 = !{!5, !5, i64 0}
!18 = !{!19, !19, i64 0}
!19 = !{!"p1 _ZTS6__file", !20, i64 0}
!20 = !{!"any pointer", !6, i64 0}
!21 = !{!20, !20, i64 0}
