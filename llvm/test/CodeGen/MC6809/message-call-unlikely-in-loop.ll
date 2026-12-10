; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s

; newlib's memcpy-1 test: main checks 1024 bytes after each copy and reports
; a mismatch by a call to print_error, a variadic function, from four places
; in two loops. None of those calls runs when memcpy is right. One of the
; values the first loop steps, a count down from 256, is there only to be an
; argument of the first message.
;
; With each message taken to be printed on half the passes or more, the
; saving and restoring of that count around the call outweighed its one use a
; pass, and it was stepped in its stack slot (ldd 42,s ; addd #-1 ; std 42,s);
; on the 6309 a byte compared on every pass of the second loop was reloaded
; from the stack each time, thrown out of B by the reload of an argument.
;
; A call to a variadic function on one side of a branch is taken to be
; unlikely. The count is stepped in a direct-page register.

; CHECK-LABEL: main:
; CHECK:       lea{{[yu]}} 1,{{[yu]}}
; CHECK-NEXT:  lea{{[yu]}} 1,{{[yu]}}
; CHECK-NEXT:  ldd <__rs[[#R:]]
; CHECK-NEXT:  addd #-1
; CHECK-NEXT:  std <__rs[[#R]]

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

; Function Attrs: noreturn nounwind
define dso_local noundef i16 @main() local_unnamed_addr #0 {
entry:
  %src = alloca [1024 x i8], align 1
  %dest = alloca [1024 x i8], align 1
  %backup_src = alloca [1024 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %src) #8
  call void @llvm.lifetime.start.p0(ptr nonnull %dest) #8
  call void @llvm.lifetime.start.p0(ptr nonnull %backup_src) #8
  tail call void @srand(i16 noundef 1539) #9
  br label %for.body

for.cond5.preheader:                              ; preds = %for.body
  %add.ptr = getelementptr inbounds nuw i8, ptr %dest, i16 256
  br label %for.cond9.preheader

for.body:                                         ; preds = %for.body, %entry
  %i.0183 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %call = tail call i16 @rand() #9
  %0 = trunc i16 %call to i8
  %conv2 = or i8 %0, 1
  %arrayidx = getelementptr inbounds nuw i8, ptr %src, i16 %i.0183
  store i8 %conv2, ptr %arrayidx, align 1, !tbaa !10
  %arrayidx4 = getelementptr inbounds nuw i8, ptr %backup_src, i16 %i.0183
  store i8 %conv2, ptr %arrayidx4, align 1, !tbaa !10
  %inc = add nuw nsw i16 %i.0183, 1
  %exitcond.not = icmp eq i16 %inc, 1024
  br i1 %exitcond.not, label %for.cond5.preheader, label %for.body, !llvm.loop !11

for.cond9.preheader:                              ; preds = %for.inc118, %for.cond5.preheader
  %sa.0194 = phi i16 [ 0, %for.cond5.preheader ], [ %inc119, %for.inc118 ]
  %i.1193 = phi i16 [ 1024, %for.cond5.preheader ], [ %i.5, %for.inc118 ]
  %uglygep201 = getelementptr i8, ptr %src, i16 %sa.0194
  br label %for.cond13.preheader

for.cond13.preheader:                             ; preds = %for.inc115, %for.cond9.preheader
  %da.0.neg192 = phi i16 [ 0, %for.cond9.preheader ], [ %da.0.neg, %for.inc115 ]
  %da.0191 = phi i16 [ 0, %for.cond9.preheader ], [ %inc116, %for.inc115 ]
  %i.2190 = phi i16 [ %i.1193, %for.cond9.preheader ], [ %i.5, %for.inc115 ]
  %uglygep = getelementptr i8, ptr %add.ptr, i16 %da.0191
  %1 = sub nuw nsw i16 768, %da.0191
  %add = or disjoint i16 %da.0191, 256
  %.neg = add nsw i16 %da.0.neg192, -256
  br label %for.body16

for.body16:                                       ; preds = %for.end111, %for.cond13.preheader
  %n.0189 = phi i16 [ 1, %for.cond13.preheader ], [ %inc113, %for.end111 ]
  %i.3188 = phi i16 [ %i.2190, %for.cond13.preheader ], [ %i.5, %for.end111 ]
  %putchar182 = call i16 @putchar(i16 46)
  call void @llvm.memset.p0.i16(ptr noundef nonnull align 1 dereferenceable(1024) %dest, i8 0, i16 1024, i1 false), !tbaa !10
  %call37 = call ptr @__memcpy_chk(ptr noundef nonnull %uglygep, ptr noundef nonnull %uglygep201, i16 noundef %n.0189, i16 noundef %1) #9
  %cmp47.not = icmp eq ptr %call37, %uglygep
  br i1 %cmp47.not, label %if.end, label %if.then

if.then:                                          ; preds = %for.body16
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.1, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, ptr noundef %call37, ptr noundef nonnull %uglygep) #10
  br label %if.end

if.end:                                           ; preds = %if.then, %for.body16
  %add66 = add nuw nsw i16 %n.0189, %add
  %sub88 = sub nuw nsw i16 %.neg, %n.0189
  br label %for.body55

for.cond97.preheader:                             ; preds = %for.inc94
  %arrayidx101 = getelementptr inbounds i8, ptr %src, i16 %i.5
  %arrayidx103 = getelementptr inbounds i8, ptr %backup_src, i16 %i.5
  %2 = load i8, ptr %arrayidx103, align 1, !tbaa !10
  br label %for.body100

for.body55:                                       ; preds = %for.inc94, %if.end
  %j.1186 = phi i16 [ 0, %if.end ], [ %inc95, %for.inc94 ]
  %i.4185 = phi i16 [ %i.3188, %if.end ], [ %i.5, %for.inc94 ]
  %cmp56 = icmp samesign ult i16 %j.1186, %add
  br i1 %cmp56, label %if.then58, label %if.else

if.then58:                                        ; preds = %for.body55
  %arrayidx59 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %3 = load i8, ptr %arrayidx59, align 1, !tbaa !10
  %cmp61.not = icmp eq i8 %3, 0
  br i1 %cmp61.not, label %for.inc94, label %if.then63

if.then63:                                        ; preds = %if.then58
  %sub = sub nsw i16 256, %j.1186
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.2, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub) #10
  br label %for.inc94

if.else:                                          ; preds = %for.body55
  %cmp67 = icmp samesign ult i16 %j.1186, %add66
  br i1 %cmp67, label %if.then69, label %if.else82

if.then69:                                        ; preds = %if.else
  %sub71 = add nsw i16 %.neg, %j.1186
  %arrayidx72 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %4 = load i8, ptr %arrayidx72, align 1, !tbaa !10
  %arrayidx76 = getelementptr inbounds i8, ptr %uglygep201, i16 %sub71
  %5 = load i8, ptr %arrayidx76, align 1, !tbaa !10
  %cmp78.not = icmp eq i8 %4, %5
  br i1 %cmp78.not, label %for.inc94, label %if.then80

if.then80:                                        ; preds = %if.then69
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.3, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub71) #10
  br label %for.inc94

if.else82:                                        ; preds = %if.else
  %arrayidx83 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %6 = load i8, ptr %arrayidx83, align 1, !tbaa !10
  %cmp85.not = icmp eq i8 %6, 0
  br i1 %cmp85.not, label %for.inc94, label %if.then87

if.then87:                                        ; preds = %if.else82
  %sub90 = add nsw i16 %sub88, %j.1186
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.4, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub90) #10
  br label %for.inc94

for.inc94:                                        ; preds = %if.then87, %if.else82, %if.then80, %if.then69, %if.then63, %if.then58
  %i.5 = phi i16 [ %i.4185, %if.then63 ], [ %i.4185, %if.then58 ], [ %sub71, %if.then80 ], [ %sub71, %if.then69 ], [ %i.4185, %if.then87 ], [ %i.4185, %if.else82 ]
  %inc95 = add nuw nsw i16 %j.1186, 1
  %exitcond195.not = icmp eq i16 %inc95, 1024
  br i1 %exitcond195.not, label %for.cond97.preheader, label %for.body55, !llvm.loop !13

for.body100:                                      ; preds = %for.inc109, %for.cond97.preheader
  %j.2187 = phi i16 [ 0, %for.cond97.preheader ], [ %inc110, %for.inc109 ]
  %7 = load i8, ptr %arrayidx101, align 1, !tbaa !10
  %cmp105.not = icmp eq i8 %7, %2
  br i1 %cmp105.not, label %for.inc109, label %if.then107

if.then107:                                       ; preds = %for.body100
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.5, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %j.2187) #10
  br label %for.inc109

for.inc109:                                       ; preds = %if.then107, %for.body100
  %inc110 = add nuw nsw i16 %j.2187, 1
  %exitcond196.not = icmp eq i16 %inc110, 1024
  br i1 %exitcond196.not, label %for.end111, label %for.body100, !llvm.loop !14

for.end111:                                       ; preds = %for.inc109
  %inc113 = add nuw nsw i16 %n.0189, 1
  %exitcond197.not = icmp eq i16 %inc113, 129
  br i1 %exitcond197.not, label %for.inc115, label %for.body16, !llvm.loop !15

for.inc115:                                       ; preds = %for.end111
  %inc116 = add nuw nsw i16 %da.0191, 1
  %da.0.neg = xor i16 %da.0191, -1
  %exitcond198.not = icmp eq i16 %inc116, 4
  br i1 %exitcond198.not, label %for.inc118, label %for.cond13.preheader, !llvm.loop !16

for.inc118:                                       ; preds = %for.inc115
  %inc119 = add nuw nsw i16 %sa.0194, 1
  %exitcond200.not = icmp eq i16 %inc119, 4
  br i1 %exitcond200.not, label %for.end120, label %for.cond9.preheader, !llvm.loop !17

for.end120:                                       ; preds = %for.inc118
  %putchar = call i16 @putchar(i16 10)
  %8 = load i16, ptr @errors, align 1, !tbaa !18
  %cmp122.not = icmp eq i16 %8, 0
  br i1 %cmp122.not, label %if.end125, label %if.then124

if.then124:                                       ; preds = %for.end120
  call void @abort() #11
  unreachable

if.end125:                                        ; preds = %for.end120
  call void @exit(i16 noundef 0) #11
  unreachable
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

declare void @srand(i16 noundef) local_unnamed_addr #2

declare i16 @rand() local_unnamed_addr #2

; Function Attrs: nounwind
declare ptr @__memcpy_chk(ptr noundef, ptr noundef, i16 noundef, i16 noundef) local_unnamed_addr #3

; Function Attrs: nounwind
define internal void @print_error(ptr noundef %msg, ...) unnamed_addr #3 {
entry:
  %ap = alloca ptr, align 1
  %0 = load i16, ptr @errors, align 1, !tbaa !18
  %inc = add nsw i16 %0, 1
  store i16 %inc, ptr @errors, align 1, !tbaa !18
  %cmp = icmp eq i16 %inc, 11
  br i1 %cmp, label %if.then, label %if.else

if.then:                                          ; preds = %entry
  %1 = load ptr, ptr @stderr, align 1, !tbaa !19
  %call = tail call i16 (ptr, ptr, ...) @fprintf(ptr noundef %1, ptr noundef nonnull @.str.7) #9
  br label %if.end5

if.else:                                          ; preds = %entry
  %cmp1 = icmp slt i16 %0, 10
  br i1 %cmp1, label %if.then2, label %if.end5

if.then2:                                         ; preds = %if.else
  call void @llvm.lifetime.start.p0(ptr nonnull %ap) #8
  call void @llvm.va_start.p0(ptr nonnull %ap)
  %2 = load ptr, ptr @stderr, align 1, !tbaa !19
  %3 = load ptr, ptr %ap, align 1, !tbaa !22
  %call3 = call i16 @vfprintf(ptr noundef %2, ptr noundef %msg, ptr noundef %3) #9
  call void @llvm.va_end.p0(ptr nonnull %ap)
  call void @llvm.lifetime.end.p0(ptr nonnull %ap) #8
  br label %if.end5

if.end5:                                          ; preds = %if.then2, %if.else, %if.then
  ret void
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

; Function Attrs: noreturn nounwind
declare void @abort() local_unnamed_addr #0

; Function Attrs: noreturn
declare void @exit(i16 noundef) local_unnamed_addr #4

; Function Attrs: nounwind
declare i16 @fprintf(ptr noundef, ptr noundef, ...) local_unnamed_addr #3

; Function Attrs: nocallback nofree nosync nounwind willreturn
declare void @llvm.va_start.p0(ptr) #5

; Function Attrs: nounwind
declare i16 @vfprintf(ptr noundef, ptr noundef, ptr noundef) local_unnamed_addr #3

; Function Attrs: nocallback nofree nosync nounwind willreturn
declare void @llvm.va_end.p0(ptr) #5

; Function Attrs: nofree nounwind
declare noundef i16 @putchar(i16 noundef) local_unnamed_addr #6

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: write)
declare void @llvm.memset.p0.i16(ptr writeonly captures(none), i8, i16, i1 immarg) #7

attributes #0 = { noreturn nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #3 = { nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #4 = { noreturn "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #5 = { nocallback nofree nosync nounwind willreturn }
attributes #6 = { nofree nounwind }
attributes #7 = { nocallback nofree nosync nounwind willreturn memory(argmem: write) }
attributes #8 = { nounwind }
attributes #9 = { nounwind "no-builtin-copysignl" }
attributes #10 = { "no-builtin-copysignl" }
attributes #11 = { noreturn nounwind "no-builtin-copysignl" }

!llvm.module.flags = !{!0, !1, !2, !3}
!llvm.errno.tbaa = !{!5}

!0 = !{i32 7, !"Dwarf Version", i32 5}
!1 = !{i32 2, !"Debug Info Version", i32 3}
!2 = !{i32 8, !"PIC Level", i32 2}
!3 = !{i32 7, !"PIE Level", i32 2}
!5 = !{!6, !7, i64 0}
!6 = !{!"__libc_errno", !7, i64 0}
!7 = !{!"int", !8, i64 0}
!8 = !{!"omnipotent char", !9, i64 0}
!9 = !{!"Simple C/C++ TBAA"}
!10 = !{!8, !8, i64 0}
!11 = distinct !{!11, !12}
!12 = !{!"llvm.loop.mustprogress"}
!13 = distinct !{!13, !12}
!14 = distinct !{!14, !12}
!15 = distinct !{!15, !12}
!16 = distinct !{!16, !12}
!17 = distinct !{!17, !12}
!18 = !{!7, !7, i64 0}
!19 = !{!20, !20, i64 0}
!20 = !{!"p1 _ZTS6__file", !21, i64 0}
!21 = !{!"any pointer", !8, i64 0}
!22 = !{!21, !21, i64 0}
