; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce \
; RUN:   -lsr-preferred-addressing-mode=none < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce \
; RUN:   -lsr-preferred-addressing-mode=none \
; RUN:   -mc6809-lsr-formula-regs-first=false < %s | FileCheck %s --check-prefix=OFF
; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce < %s | FileCheck %s --check-prefix=POINTERS
;
; memcpy-1's checking loop: j runs over dest, with i = j - 256 - da and the
; compares against 256 + da and 256 + da + n. Before solving, the strength
; reducer keeps one formula of each use per set of shared registers and
; deletes the rest. For i it had the outer loop's existing -da phi plus j
; plus 65280 (one register, two adds), or a new outer value -256 - da plus
; j (two registers, one add). Rated alone, a formula never holds more than
; four registers, so the second looked as cheap, with an add fewer, and the
; first was deleted. The loop needs five registers, where a register costs
; more than an add, and the solutions left all stepped j's uses through a
; new counter from -257, with ten adds to the five the deleted formula
; allows. Judged as though the loop were full, the first formula is kept
; and the loop keeps j.
;
; CHECK:      for.body55:
; CHECK-NEXT:   phi i16 {{.*}} [ 256, %if.end ]
; CHECK-NEXT:   %j.1186 = phi i16 [ 0, %if.end ], [ %inc95, %for.inc94 ]
; CHECK-NOT:    [ -257, %if.end ]
; CHECK:        getelementptr i8, ptr %dest, i16 %j.1186
;
; OFF:        for.body55:
; OFF-NOT:      %j.1186 = phi
; OFF:          phi i16 {{.*}} [ -257, %if.end ]
;
; That is the choice between formulae when every access is base plus index,
; which is what the first two runs ask for. As the compiler runs, the
; reducer is told the target has auto-increment: dest is then walked by a
; pointer of its own, the loop keeps j either way, and the counter from -257
; is not made.
;
; POINTERS:      for.body55:
; POINTERS:        phi ptr {{.*}} [ %dest, %if.end ]
; POINTERS-NEXT:   %j.1186 = phi i16 [ 0, %if.end ], [ %inc95, %for.inc94 ]
; POINTERS-NOT:    [ -257, %if.end ]
; POINTERS-NOT:    getelementptr i8, ptr %dest, i16 %j.1186

source_filename = "t.ll"
target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@errors = dso_local local_unnamed_addr global i16 0, align 1
@.str.1 = private unnamed_addr constant [151 x i8] c"\0AFailed: wrong return value in memcpy of %u bytes with src_align %u and dst_align %u. Return value and dest should be the same(ret is %p, dest is %p)\0A\00", align 1
@.str.2 = private unnamed_addr constant [114 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u before the start of dest is not 0.\0A\00", align 1
@.str.3 = private unnamed_addr constant [113 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u in dest and src are not the same.\0A\00", align 1
@.str.4 = private unnamed_addr constant [111 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u after the end of dest is not 0.\0A\00", align 1
@.str.5 = private unnamed_addr constant [99 x i8] c"\0AFailed: after memcpy of %u bytes with src_align %u and dst_align %u, byte %u of src is modified.\0A\00", align 1

; Function Attrs: noreturn nounwind
define dso_local noundef i16 @main() local_unnamed_addr #0 {
entry:
  %src = alloca [1024 x i8], align 1
  %dest = alloca [1024 x i8], align 1
  %backup_src = alloca [1024 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %src) #7
  call void @llvm.lifetime.start.p0(ptr nonnull %dest) #7
  call void @llvm.lifetime.start.p0(ptr nonnull %backup_src) #7
  tail call void @srand(i16 noundef 1539) #8
  br label %for.body

for.cond5.preheader:                              ; preds = %for.body
  %add.ptr = getelementptr inbounds nuw i8, ptr %dest, i16 256
  br label %for.cond9.preheader

for.body:                                         ; preds = %for.body, %entry
  %i.0183 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %call = tail call i16 @rand() #8
  %0 = trunc i16 %call to i8
  %conv2 = or i8 %0, 1
  %arrayidx = getelementptr inbounds nuw i8, ptr %src, i16 %i.0183
  store i8 %conv2, ptr %arrayidx, align 1
  %arrayidx4 = getelementptr inbounds nuw i8, ptr %backup_src, i16 %i.0183
  store i8 %conv2, ptr %arrayidx4, align 1
  %inc = add nuw nsw i16 %i.0183, 1
  %exitcond.not = icmp eq i16 %inc, 1024
  br i1 %exitcond.not, label %for.cond5.preheader, label %for.body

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
  call void @llvm.memset.p0.i16(ptr noundef nonnull align 1 dereferenceable(1024) %dest, i8 0, i16 1024, i1 false)
  %call37 = call ptr @__memcpy_chk(ptr noundef nonnull %uglygep, ptr noundef nonnull %uglygep201, i16 noundef %n.0189, i16 noundef %1) #8
  %cmp47.not = icmp eq ptr %call37, %uglygep
  br i1 %cmp47.not, label %if.end, label %if.then

if.then:                                          ; preds = %for.body16
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.1, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, ptr noundef %call37, ptr noundef nonnull %uglygep) #9
  br label %if.end

if.end:                                           ; preds = %if.then, %for.body16
  %add66 = add nuw nsw i16 %n.0189, %add
  %sub88 = sub nuw nsw i16 %.neg, %n.0189
  br label %for.body55

for.cond97.preheader:                             ; preds = %for.inc94
  %arrayidx101 = getelementptr inbounds i8, ptr %src, i16 %i.5
  %arrayidx103 = getelementptr inbounds i8, ptr %backup_src, i16 %i.5
  %2 = load i8, ptr %arrayidx103, align 1
  br label %for.body100

for.body55:                                       ; preds = %for.inc94, %if.end
  %j.1186 = phi i16 [ 0, %if.end ], [ %inc95, %for.inc94 ]
  %i.4185 = phi i16 [ %i.3188, %if.end ], [ %i.5, %for.inc94 ]
  %cmp56 = icmp samesign ult i16 %j.1186, %add
  br i1 %cmp56, label %if.then58, label %if.else

if.then58:                                        ; preds = %for.body55
  %arrayidx59 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %3 = load i8, ptr %arrayidx59, align 1
  %cmp61.not = icmp eq i8 %3, 0
  br i1 %cmp61.not, label %for.inc94, label %if.then63

if.then63:                                        ; preds = %if.then58
  %sub = sub nsw i16 256, %j.1186
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.2, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub) #9
  br label %for.inc94

if.else:                                          ; preds = %for.body55
  %cmp67 = icmp samesign ult i16 %j.1186, %add66
  br i1 %cmp67, label %if.then69, label %if.else82

if.then69:                                        ; preds = %if.else
  %sub71 = add nsw i16 %.neg, %j.1186
  %arrayidx72 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %4 = load i8, ptr %arrayidx72, align 1
  %arrayidx76 = getelementptr inbounds i8, ptr %uglygep201, i16 %sub71
  %5 = load i8, ptr %arrayidx76, align 1
  %cmp78.not = icmp eq i8 %4, %5
  br i1 %cmp78.not, label %for.inc94, label %if.then80

if.then80:                                        ; preds = %if.then69
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.3, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub71) #9
  br label %for.inc94

if.else82:                                        ; preds = %if.else
  %arrayidx83 = getelementptr inbounds nuw i8, ptr %dest, i16 %j.1186
  %6 = load i8, ptr %arrayidx83, align 1
  %cmp85.not = icmp eq i8 %6, 0
  br i1 %cmp85.not, label %for.inc94, label %if.then87

if.then87:                                        ; preds = %if.else82
  %sub90 = add nsw i16 %sub88, %j.1186
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.4, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %sub90) #9
  br label %for.inc94

for.inc94:                                        ; preds = %if.then87, %if.else82, %if.then80, %if.then69, %if.then63, %if.then58
  %i.5 = phi i16 [ %i.4185, %if.then63 ], [ %i.4185, %if.then58 ], [ %sub71, %if.then80 ], [ %sub71, %if.then69 ], [ %i.4185, %if.then87 ], [ %i.4185, %if.else82 ]
  %inc95 = add nuw nsw i16 %j.1186, 1
  %exitcond195.not = icmp eq i16 %inc95, 1024
  br i1 %exitcond195.not, label %for.cond97.preheader, label %for.body55

for.body100:                                      ; preds = %for.inc109, %for.cond97.preheader
  %j.2187 = phi i16 [ 0, %for.cond97.preheader ], [ %inc110, %for.inc109 ]
  %7 = load i8, ptr %arrayidx101, align 1
  %cmp105.not = icmp eq i8 %7, %2
  br i1 %cmp105.not, label %for.inc109, label %if.then107

if.then107:                                       ; preds = %for.body100
  call void (ptr, ...) @print_error(ptr noundef nonnull @.str.5, i16 noundef %n.0189, i16 noundef %sa.0194, i16 noundef %da.0191, i16 noundef %j.2187) #9
  br label %for.inc109

for.inc109:                                       ; preds = %if.then107, %for.body100
  %inc110 = add nuw nsw i16 %j.2187, 1
  %exitcond196.not = icmp eq i16 %inc110, 1024
  br i1 %exitcond196.not, label %for.end111, label %for.body100

for.end111:                                       ; preds = %for.inc109
  %inc113 = add nuw nsw i16 %n.0189, 1
  %exitcond197.not = icmp eq i16 %inc113, 129
  br i1 %exitcond197.not, label %for.inc115, label %for.body16

for.inc115:                                       ; preds = %for.end111
  %inc116 = add nuw nsw i16 %da.0191, 1
  %da.0.neg = xor i16 %da.0191, -1
  %exitcond198.not = icmp eq i16 %inc116, 4
  br i1 %exitcond198.not, label %for.inc118, label %for.cond13.preheader

for.inc118:                                       ; preds = %for.inc115
  %inc119 = add nuw nsw i16 %sa.0194, 1
  %exitcond200.not = icmp eq i16 %inc119, 4
  br i1 %exitcond200.not, label %for.end120, label %for.cond9.preheader

for.end120:                                       ; preds = %for.inc118
  %putchar = call i16 @putchar(i16 10)
  %8 = load i16, ptr @errors, align 1
  %cmp122.not = icmp eq i16 %8, 0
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

declare void @srand(i16 noundef) local_unnamed_addr #2

declare i16 @rand() local_unnamed_addr #2

; Function Attrs: nounwind
declare ptr @__memcpy_chk(ptr noundef, ptr noundef, i16 noundef, i16 noundef) local_unnamed_addr #3

declare void @print_error(ptr, ...)

; Function Attrs: noreturn nounwind
declare void @abort() local_unnamed_addr #0

; Function Attrs: noreturn
declare void @exit(i16 noundef) local_unnamed_addr #4

; Function Attrs: nofree nounwind
declare noundef i16 @putchar(i16 noundef) local_unnamed_addr #5

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: write)
declare void @llvm.memset.p0.i16(ptr writeonly captures(none), i8, i16, i1 immarg) #6

attributes #0 = { noreturn nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #3 = { nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #4 = { noreturn "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #5 = { nofree nounwind }
attributes #6 = { nocallback nofree nosync nounwind willreturn memory(argmem: write) }
attributes #7 = { nounwind }
attributes #8 = { nounwind "no-builtin-copysignl" }
attributes #9 = { "no-builtin-copysignl" }
attributes #10 = { noreturn nounwind "no-builtin-copysignl" }
