; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; The main of picolibc's test-iconv at -Os with LTO, as the link leaves it.
; Its loop runs over 917,999 character codes. All but the first 255 take the
; short path through %if.then35.i and %for.inc207.i, which sets errno and
; steps the code: the count of bytes waiting to be converted, and the other
; values the loop carries, are not used there.
;
; The register allocator split those values and put the pieces that cross
; the short path in imaginary registers, direct-page memory, where
; something else wanted the same register for part of the path. Each pass
; then loaded the count from its stack slot into __rs0 at the end of
; %if.then35.i and stored it back in %for.inc207.i, and did the same with
; two more words: ten instructions and about fifty cycles a pass, a third
; of the whole test.
;
; A piece of a split value whose edges (copies to and from the rest of the
; value, loads and stores of its slot) outweigh its uses is spilled rather
; than given a register with a per-use cost. The latch only steps the
; character code.
;
; The low word of the stepped code was itself such a piece: made in the
; latch in __rs0 and, at the top of the loop, stored from there to its slot.
; The edges of a piece that is only ever put away count half as much again.
; The low word is stepped in its slot and the short path reads it there; the
; high word, which the top of the loop uses more, stays in __rs1. Nothing on
; the short path is stored to the stack.
;
; CHECK-LABEL: main:
; CHECK:       ; %if.then35.i
; CHECK-NEXT:  ; in Loop:
; CHECK-NEXT:  ldd #138
; CHECK-NEXT:  std errno
; CHECK-NEXT:  ldd [[LO:[0-9]+]],s
; CHECK-NOT:   st{{[dx]}} {{[0-9]+}},s
; CHECK-NOT:   ld{{[dx]}} {{[0-9]+}},s
; CHECK:       subd #0
; CHECK:       ; %for.inc207.i
; CHECK-NEXT:  ; in Loop:
; CHECK-NEXT:  ldd [[LO]],s
; CHECK-NEXT:  addd #1
; CHECK-NEXT:  std [[LO]],s
; CHECK-NEXT:  ldd [[HI:[0-9]+]],s
; CHECK-NEXT:  adcb #0
; CHECK-NEXT:  adca #0
; CHECK-NEXT:  std <__rs1
; CHECK-NEXT:  ; %bb.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@test_iconv_valid.inbuf = external hidden global [1024 x i8], align 1, !guid !0
@test_iconv_valid.utf8buf = external hidden global [1024 x i8], align 1, !guid !1
@test_iconv_valid.outbuf = external hidden global [1024 x i8], align 1, !guid !2
@.str = external hidden unnamed_addr constant [13 x i8], align 1, !guid !3
@.str.1 = external hidden unnamed_addr constant [6 x i8], align 1, !guid !4
@.str.4 = external hidden unnamed_addr constant [25 x i8], align 1, !guid !5
@.str.5 = external hidden unnamed_addr constant [35 x i8], align 1, !guid !6
@.str.13 = external hidden unnamed_addr constant [76 x i8], align 1, !guid !7
@.str.14 = external hidden unnamed_addr constant [63 x i8], align 1, !guid !8
@.str.23 = external hidden unnamed_addr constant [7 x i8], align 1, !guid !9
@.str.1.24 = external hidden unnamed_addr constant [5 x i8], align 1, !guid !10
@.str.3.26 = external hidden unnamed_addr constant [9 x i8], align 1, !guid !11
@__global_locale = external hidden unnamed_addr global ptr, align 1, !guid !12
@errno = external hidden global i16, align 1, !guid !13

; Function Attrs: nounwind optsize
define hidden fastcc range(i16 0, 2) i16 @main() unnamed_addr #0 !guid !26 {
entry:
  %locale.i = alloca [64 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %locale.i) #5
  tail call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str, ptr noundef nonnull @.str.1) #6
  call void (ptr, i16, i16, ptr, ...) @__sprintf_chk(ptr noundef nonnull %locale.i, i16 poison, i16 poison, ptr nonnull poison) #7
  %0 = load i8, ptr %locale.i, align 1, !tbaa !27
  %cmp5.i = icmp eq i8 %0, 0
  br i1 %cmp5.i, label %if.then7.i, label %if.end23.i

if.then7.i:                                       ; preds = %entry
  %call.i.i.i = call fastcc ptr @getenv(ptr noundef nonnull @.str.23) #7
  %tobool.not.i.i.i = icmp eq ptr %call.i.i.i, null
  br i1 %tobool.not.i.i.i, label %if.then.i.i, label %land.lhs.true.i.i.i

land.lhs.true.i.i.i:                              ; preds = %if.then7.i
  %1 = load i8, ptr %call.i.i.i, align 1, !tbaa !27
  %tobool1.not.i.i.i = icmp eq i8 %1, 0
  br i1 %tobool1.not.i.i.i, label %if.then.i.i, label %if.end23.i

if.then.i.i:                                      ; preds = %land.lhs.true.i.i.i, %if.then7.i
  %call.i13.i.i = call fastcc ptr @getenv(ptr noundef nonnull @.str.3.26) #7
  %tobool.not.i14.i.i = icmp eq ptr %call.i13.i.i, null
  br i1 %tobool.not.i14.i.i, label %if.then3.i.i, label %land.lhs.true.i15.i.i

land.lhs.true.i15.i.i:                            ; preds = %if.then.i.i
  %2 = load i8, ptr %call.i13.i.i, align 1, !tbaa !27
  %tobool1.not.i16.i.i = icmp eq i8 %2, 0
  br i1 %tobool1.not.i16.i.i, label %if.then3.i.i, label %if.end23.i

if.then3.i.i:                                     ; preds = %land.lhs.true.i15.i.i, %if.then.i.i
  %call.i20.i.i = call fastcc ptr @getenv(ptr noundef nonnull @.str.1.24) #7
  %tobool.not.i21.i.i = icmp eq ptr %call.i20.i.i, null
  br i1 %tobool.not.i21.i.i, label %if.end13.i, label %land.lhs.true.i22.i.i

land.lhs.true.i22.i.i:                            ; preds = %if.then3.i.i
  %3 = load i8, ptr %call.i20.i.i, align 1, !tbaa !27
  %tobool1.not.i23.i.i = icmp eq i8 %3, 0
  br i1 %tobool1.not.i23.i.i, label %if.end13.i, label %if.end23.i

if.end23.i:                                       ; preds = %land.lhs.true.i22.i.i, %land.lhs.true.i15.i.i, %land.lhs.true.i.i.i, %entry
  %name.1.ph.i.i.sink = phi ptr [ %call.i.i.i, %land.lhs.true.i.i.i ], [ %call.i20.i.i, %land.lhs.true.i22.i.i ], [ %call.i13.i.i, %land.lhs.true.i15.i.i ], [ %locale.i, %entry ]
  %call9.i.i = call fastcc i16 @__find_locale(ptr noundef nonnull %name.1.ph.i.i.sink) #7
  %cmp24.i5 = icmp eq i16 %call9.i.i, 0
  br i1 %cmp24.i5, label %if.then10.i, label %if.end13.i

if.then10.i:                                      ; preds = %if.end23.i
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.4, ptr noundef nonnull %locale.i) #6
  br label %test_iconv_valid.exit.thread

if.end13.i:                                       ; preds = %if.end23.i, %land.lhs.true.i22.i.i, %if.then3.i.i
  store ptr inttoptr (i16 1 to ptr), ptr @__global_locale, align 1, !tbaa !28
  %call15.i = call fastcc ptr @iconv_open() #7
  %cmp16.i = icmp eq ptr %call15.i, inttoptr (i16 -1 to ptr)
  br i1 %cmp16.i, label %if.then17.i, label %if.end21.i

if.then17.i:                                      ; preds = %if.end13.i
  %4 = load i16, ptr @errno, align 1, !tbaa !31
  %call19.i = call fastcc ptr @strerror(i16 noundef %4) #7
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.5, ptr noundef nonnull @.str.1, ptr noundef nonnull @.str.1, ptr noundef nonnull %call19.i) #6
  br label %test_iconv_valid.exit.thread

if.end21.i:                                       ; preds = %if.end13.i
  %call23.i = call fastcc ptr @iconv_open() #7
  %cmp24.i = icmp eq ptr %call23.i, inttoptr (i16 -1 to ptr)
  br i1 %cmp24.i, label %iconv_close.exit, label %for.cond31.i

iconv_close.exit:                                 ; preds = %if.end21.i
  %5 = load i16, ptr @errno, align 1, !tbaa !31
  %call27.i = call fastcc ptr @strerror(i16 noundef %5) #7
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.5, ptr noundef nonnull @.str.1, ptr noundef nonnull @.str.1, ptr noundef nonnull %call27.i) #6
  br label %test_iconv_valid.exit.thread

for.cond31.i:                                     ; preds = %for.inc207.i, %if.end21.i
  %err.1.i = phi i16 [ %err.12.i, %for.inc207.i ], [ 0, %if.end21.i ]
  %incount.0.i = phi i16 [ %incount.3.i, %for.inc207.i ], [ 0, %if.end21.i ]
  %wc.0.i = phi i32 [ %inc208.i, %for.inc207.i ], [ 1, %if.end21.i ]
  %wc_start.0.i = phi i32 [ %wc_start.4.i, %for.inc207.i ], [ 0, %if.end21.i ]
  %cmp1.i.i = icmp ugt i32 %wc.0.i, 255
  br i1 %cmp1.i.i, label %if.then35.i, label %if.end43.i

if.then35.i:                                      ; preds = %for.cond31.i
  store i16 138, ptr @errno, align 1, !tbaa !31
  %cmp36.not.i = icmp eq i32 %wc.0.i, 917999
  br i1 %cmp36.not.i, label %while.cond.preheader.i, label %for.inc207.i

if.end43.i:                                       ; preds = %for.cond31.i
  %arrayidx32.i = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %incount.0.i
  %conv.i.i = trunc nuw i32 %wc.0.i to i8
  store i8 %conv.i.i, ptr %arrayidx32.i, align 1, !tbaa !27
  %cmp40.i = icmp eq i32 %wc_start.0.i, 0
  %wc_start.1.i = select i1 %cmp40.i, i32 %wc.0.i, i32 %wc_start.0.i
  %add.i = add i16 %incount.0.i, 1
  %6 = add i16 %incount.0.i, -1021
  %cmp46.i = icmp ult i16 %6, 3
  br i1 %cmp46.i, label %while.cond.preheader.i, label %for.inc207.i

while.cond.preheader.i:                           ; preds = %if.end43.i, %if.then35.i
  %wc_start.2.i83 = phi i32 [ %wc_start.1.i, %if.end43.i ], [ %wc_start.0.i, %if.then35.i ]
  %incount.1.i82 = phi i16 [ %add.i, %if.end43.i ], [ %incount.0.i, %if.then35.i ]
  %arrayidx55.i = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %incount.1.i82
  %cmp56374.i.not = icmp eq i16 %incount.1.i82, 0
  br i1 %cmp56374.i.not, label %if.end183.i, label %if.end88.i

if.end88.i:                                       ; preds = %if.end88.i, %while.cond.preheader.i
  %inptr.i.0 = phi ptr [ %add.ptr.i, %if.end88.i ], [ @test_iconv_valid.inbuf, %while.cond.preheader.i ]
  %utf8ptr.i.0 = phi ptr [ %add.ptr7.i, %if.end88.i ], [ @test_iconv_valid.utf8buf, %while.cond.preheader.i ]
  %tocount.0376.i = phi i16 [ %add94.i, %if.end88.i ], [ 0, %while.cond.preheader.i ]
  %rem.i = urem i16 %tocount.0376.i, 9
  %sub58.i = sub i16 %incount.1.i82, %tocount.0376.i
  %rem63.i = and i16 %tocount.0376.i, 7
  %add64.i = add nuw nsw i16 %rem63.i, 1
  %7 = add nuw nsw i16 %rem.i, 1
  %inbytes_thistime.1.i = call i16 @llvm.umin.i16(i16 %7, i16 %sub58.i)
  %tocopy.0.i = call i16 @llvm.umin.i16(i16 %inbytes_thistime.1.i, i16 %add64.i)
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %utf8ptr.i.0, ptr align 1 %inptr.i.0, i16 %tocopy.0.i, i1 false), !noalias !32
  %add.ptr.i = getelementptr inbounds nuw i8, ptr %inptr.i.0, i16 %tocopy.0.i
  %add.ptr7.i = getelementptr inbounds nuw i8, ptr %utf8ptr.i.0, i16 %tocopy.0.i
  %add94.i = add i16 %tocopy.0.i, %tocount.0376.i
  %cmp56.i = icmp ult ptr %add.ptr.i, %arrayidx55.i
  br i1 %cmp56.i, label %if.end88.i, label %while.cond118.preheader.i, !llvm.loop !38

while.cond118.preheader.i:                        ; preds = %if.end88.i
  %utf8ptr.i.1 = phi ptr [ %add.ptr7.i, %if.end88.i ]
  %tocount.0355.i = phi i16 [ %add94.i, %if.end88.i ]
  %cmp120378.i = icmp ugt ptr %utf8ptr.i.1, @test_iconv_valid.utf8buf
  br i1 %cmp120378.i, label %while.body121.lr.ph.i, label %if.end178.i

while.body121.lr.ph.i:                            ; preds = %while.cond118.preheader.i
  %sub.ptr.lhs.cast.i = ptrtoaddr ptr %utf8ptr.i.1 to i16
  %.neg344.i = add i16 %sub.ptr.lhs.cast.i, sub (i16 0, i16 ptrtoaddr (ptr @test_iconv_valid.utf8buf to i16))
  br label %if.end154.i

if.end154.i:                                      ; preds = %if.end154.i, %while.body121.lr.ph.i
  %utf8ptr.i.2 = phi ptr [ @test_iconv_valid.utf8buf, %while.body121.lr.ph.i ], [ %add.ptr.i38, %if.end154.i ]
  %outptr.i.0 = phi ptr [ @test_iconv_valid.outbuf, %while.body121.lr.ph.i ], [ %add.ptr7.i40, %if.end154.i ]
  %fromcount.0381.i = phi i16 [ 0, %while.body121.lr.ph.i ], [ %add160.i, %if.end154.i ]
  %utf8count.1380.i = phi i16 [ 0, %while.body121.lr.ph.i ], [ %add162.i, %if.end154.i ]
  %rem122.i = urem i16 %utf8count.1380.i, 7
  %sub124.i = sub i16 %.neg344.i, %utf8count.1380.i
  %rem129.i = urem i16 %utf8count.1380.i, 6
  %add130.i = add nuw nsw i16 %rem129.i, 1
  %8 = add nuw nsw i16 %rem122.i, 1
  %inbytes_thistime.3.i = call i16 @llvm.umin.i16(i16 %8, i16 %sub124.i)
  %tocopy.0.i37 = call i16 @llvm.umin.i16(i16 %inbytes_thistime.3.i, i16 %add130.i)
  %tocopy.0.i37.fr = freeze i16 %tocopy.0.i37
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %outptr.i.0, ptr align 1 %utf8ptr.i.2, i16 %tocopy.0.i37.fr, i1 false), !noalias !40
  %add.ptr.i38 = getelementptr inbounds nuw i8, ptr %utf8ptr.i.2, i16 %tocopy.0.i37.fr
  %add.ptr7.i40 = getelementptr inbounds nuw i8, ptr %outptr.i.0, i16 %tocopy.0.i37.fr
  %add160.i = add i16 %tocopy.0.i37.fr, %fromcount.0381.i
  %add162.i = add i16 %tocopy.0.i37.fr, %utf8count.1380.i
  %cmp120.i = icmp ult ptr %add.ptr.i38, %utf8ptr.i.1
  br i1 %cmp120.i, label %if.end154.i, label %if.end178.i, !llvm.loop !46

if.end178.i:                                      ; preds = %if.end154.i, %while.cond118.preheader.i
  %tocount.0355.i109 = phi i16 [ %tocount.0355.i, %while.cond118.preheader.i ], [ %tocount.0355.i, %if.end154.i ]
  %utf8count.1371.i = phi i16 [ 0, %while.cond118.preheader.i ], [ %add162.i, %if.end154.i ]
  %fromcount.0369.i = phi i16 [ 0, %while.cond118.preheader.i ], [ %add160.i, %if.end154.i ]
  %cmp179.not.i = icmp eq i16 %tocount.0355.i109, %fromcount.0369.i
  br i1 %cmp179.not.i, label %if.end183.i, label %if.then180.i

if.then180.i:                                     ; preds = %if.end178.i
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.13, ptr noundef nonnull @.str.1, i16 noundef 0, i32 noundef %wc_start.2.i83, i16 noundef %tocount.0355.i109, i16 noundef %utf8count.1371.i, ptr noundef nonnull @.str.1, i16 noundef %fromcount.0369.i) #6
  br label %if.end183.i

if.end183.i:                                      ; preds = %if.then180.i, %if.end178.i, %while.cond.preheader.i
  %fromcount.0369.i115 = phi i16 [ %fromcount.0369.i, %if.then180.i ], [ %fromcount.0369.i, %if.end178.i ], [ 0, %while.cond.preheader.i ]
  %tocount.0355.i109114 = phi i16 [ %tocount.0355.i109, %if.then180.i ], [ %tocount.0355.i109, %if.end178.i ], [ 0, %while.cond.preheader.i ]
  %err.8.i = phi i16 [ 1, %if.then180.i ], [ %err.1.i, %if.end178.i ], [ %err.1.i, %while.cond.preheader.i ]
  %invariant.umin.i = call i16 @llvm.umin.i16(i16 %tocount.0355.i109114, i16 %fromcount.0369.i115)
  %or.cond340385.not.i = icmp eq i16 %invariant.umin.i, 0
  br i1 %or.cond340385.not.i, label %if.end202.i, label %for.body187.i

for.body187.i:                                    ; preds = %for.inc.i, %if.end183.i
  %o.0387.i = phi i16 [ %inc201.i, %for.inc.i ], [ 0, %if.end183.i ]
  %err.9386.i = phi i16 [ %err.10.i, %for.inc.i ], [ %err.8.i, %if.end183.i ]
  %arrayidx188.i = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %o.0387.i
  %9 = load i8, ptr %arrayidx188.i, align 1, !tbaa !27
  %arrayidx189.i = getelementptr inbounds nuw i8, ptr @test_iconv_valid.outbuf, i16 %o.0387.i
  %10 = load i8, ptr %arrayidx189.i, align 1, !tbaa !27
  %cmp191.not.i = icmp eq i8 %9, %10
  br i1 %cmp191.not.i, label %for.inc.i, label %if.then193.i

if.then193.i:                                     ; preds = %for.body187.i
  %conv190.i = zext i8 %10 to i16
  %conv.i = zext i8 %9 to i16
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.14, ptr noundef nonnull @.str.1, i16 noundef 0, i32 noundef %wc_start.2.i83, i16 noundef %o.0387.i, i16 noundef %conv.i, i16 noundef %conv190.i) #6
  br label %for.inc.i

for.inc.i:                                        ; preds = %if.then193.i, %for.body187.i
  %err.10.i = phi i16 [ 1, %if.then193.i ], [ %err.9386.i, %for.body187.i ]
  %inc201.i = add nuw nsw i16 %o.0387.i, 1
  %exitcond.not.i = icmp eq i16 %inc201.i, %invariant.umin.i
  br i1 %exitcond.not.i, label %if.end202.i, label %for.body187.i, !llvm.loop !47

if.end202.i:                                      ; preds = %for.inc.i, %if.end183.i
  %err.9.lcssa.i = phi i16 [ %err.8.i, %if.end183.i ], [ %err.10.i, %for.inc.i ]
  %11 = freeze i16 %err.9.lcssa.i
  br i1 %cmp1.i.i, label %iconv_close.exit66, label %for.inc207.i

for.inc207.i:                                     ; preds = %if.end202.i, %if.end43.i, %if.then35.i
  %err.12.i = phi i16 [ %err.1.i, %if.then35.i ], [ %11, %if.end202.i ], [ %err.1.i, %if.end43.i ]
  %incount.3.i = phi i16 [ %incount.0.i, %if.then35.i ], [ 0, %if.end202.i ], [ %add.i, %if.end43.i ]
  %wc_start.4.i = phi i32 [ %wc_start.0.i, %if.then35.i ], [ 0, %if.end202.i ], [ %wc_start.1.i, %if.end43.i ]
  %inc208.i = add i32 %wc.0.i, 1
  br label %for.cond31.i

test_iconv_valid.exit.thread:                     ; preds = %iconv_close.exit, %if.then17.i, %if.then10.i
  call void @llvm.lifetime.end.p0(ptr nonnull %locale.i) #5
  br label %14

iconv_close.exit66:                               ; preds = %if.end202.i
  %.lcssa = phi i16 [ %11, %if.end202.i ]
  %12 = icmp eq i16 %.lcssa, 0
  call void @llvm.lifetime.end.p0(ptr nonnull %locale.i) #5
  br i1 %12, label %13, label %14

13:                                               ; preds = %iconv_close.exit66
  br label %14

14:                                               ; preds = %13, %iconv_close.exit66, %test_iconv_valid.exit.thread
  %15 = phi i16 [ 0, %13 ], [ 1, %iconv_close.exit66 ], [ 1, %test_iconv_valid.exit.thread ]
  ret i16 %15
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i16 @llvm.umin.i16(i16, i16) #2

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.memcpy.p0.p0.i16(ptr noalias writeonly captures(none), ptr noalias readonly captures(none), i16, i1 immarg) #1

; Function Attrs: nofree norecurse nosync nounwind optsize memory(write, argmem: none, inaccessiblemem: none, target_mem: none)
declare hidden fastcc noundef ptr @iconv_open() unnamed_addr #3

; Function Attrs: nofree norecurse nosync nounwind optsize memory(read, inaccessiblemem: none, target_mem: none)
declare hidden fastcc range(i16 0, 2) i16 @__find_locale(ptr nofree noundef nonnull readonly captures(none)) unnamed_addr #4

; Function Attrs: nounwind optsize
declare hidden void @__sprintf_chk(ptr noalias noundef nonnull, i16, i16, ptr noalias nofree readonly captures(none), ...) unnamed_addr #0

; Function Attrs: nounwind optsize
declare hidden void @printf(ptr nofree noundef readonly captures(none), ...) unnamed_addr #0

; Function Attrs: nounwind optsize
declare hidden fastcc noalias noundef ptr @getenv(ptr nofree noundef readonly captures(none)) unnamed_addr #0

; Function Attrs: nounwind optsize
declare hidden fastcc nonnull ptr @strerror(i16 noundef) unnamed_addr #0

attributes #0 = { nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #3 = { nofree norecurse nosync nounwind optsize memory(write, argmem: none, inaccessiblemem: none, target_mem: none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #4 = { nofree norecurse nosync nounwind optsize memory(read, inaccessiblemem: none, target_mem: none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #5 = { nounwind }
attributes #6 = { optsize "no-builtin-copysignl" }
attributes #7 = { nounwind optsize "no-builtin-copysignl" }

!llvm.ident = !{!14}
!llvm.errno.tbaa = !{!15}
!llvm.module.flags = !{!20, !21, !22, !23, !24, !25}

!0 = !{i64 4369631267640048138}
!1 = !{i64 1543748064885772557}
!2 = !{i64 -6543380631144325560}
!3 = !{i64 8023922905928691060}
!4 = !{i64 7770231636239353686}
!5 = !{i64 -6777946452689777535}
!6 = !{i64 6389265807675882209}
!7 = !{i64 -1130904621228811890}
!8 = !{i64 7990141095547498297}
!9 = !{i64 4899646814685686345}
!10 = !{i64 -8810574133313023044}
!11 = !{i64 -2626722101891213045}
!12 = !{i64 -8106918564782047094}
!13 = !{i64 -859319455582449552}
!14 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 730ea79102ceea96852334fe138268c82cf22a7b)"}
!15 = !{!16, !17, i64 0}
!16 = !{!"__libc_errno", !17, i64 0}
!17 = !{!"int", !18, i64 0}
!18 = !{!"omnipotent char", !19, i64 0}
!19 = !{!"Simple C/C++ TBAA"}
!20 = !{i32 7, !"Dwarf Version", i32 5}
!21 = !{i32 2, !"Debug Info Version", i32 3}
!22 = !{i32 8, !"PIC Level", i32 2}
!23 = !{i32 7, !"PIE Level", i32 2}
!24 = !{i32 1, !"ThinLTO", i32 0}
!25 = !{i32 1, !"EnableSplitLTOUnit", i32 1}
!26 = !{i64 -2624081020897602054}
!27 = !{!18, !18, i64 0}
!28 = !{!29, !29, i64 0}
!29 = !{!"p1 _ZTS8__locale", !30, i64 0}
!30 = !{!"any pointer", !18, i64 0}
!31 = !{!17, !17, i64 0}
!32 = !{!33, !35, !36, !37}
!33 = distinct !{!33, !34, !"iconv: %inbuf"}
!34 = distinct !{!34, i1 true, !"iconv"}
!35 = distinct !{!35, !34, !"iconv: %inbytesleft"}
!36 = distinct !{!36, !34, !"iconv: %outbuf"}
!37 = distinct !{!37, !34, !"iconv: %outbytesleft"}
!38 = distinct !{!38, !39}
!39 = !{!"llvm.loop.mustprogress"}
!40 = !{!41, !43, !44, !45}
!41 = distinct !{!41, !42, !"iconv: %inbuf"}
!42 = distinct !{!42, i1 true, !"iconv"}
!43 = distinct !{!43, !42, !"iconv: %inbytesleft"}
!44 = distinct !{!44, !42, !"iconv: %outbuf"}
!45 = distinct !{!45, !42, !"iconv: %outbytesleft"}
!46 = distinct !{!46, !39}
!47 = distinct !{!47, !39}
