; A local declared with an alignment is given the address it asked for
; whatever S is on entry, and nothing else in the function is disturbed by
; it: its neighbours, the arguments on the stack, and a pointer stored
; through a pointer beside it. clang -O1 -fno-unroll-loops output for:
;
;   /* Defined elsewhere, so that what they are given is a real address: seen
;      here, the low bits of an aligned local's address are known to be zero. */
;   extern void sink(void *);
;   extern void sink8(void *);
;   extern void sink256(void *);
;   extern int *keep;
;
;   __attribute__((noinline)) unsigned aligned8(unsigned a, unsigned b, unsigned c) {
;     _Alignas(8) unsigned char x[5];
;     unsigned char y[3];
;     for (unsigned char i = 0; i < 5; i++)
;       x[i] = (unsigned char)(a + i);
;     for (unsigned char i = 0; i < 3; i++)
;       y[i] = (unsigned char)(b + i);
;     sink8(x);
;     sink(y);
;     unsigned s = c;
;     for (unsigned char i = 0; i < 5; i++)
;       s += x[i];
;     for (unsigned char i = 0; i < 3; i++)
;       s += y[i];
;     return s;
;   }
;
;   __attribute__((noinline)) unsigned aligned256(unsigned a) {
;     _Alignas(256) unsigned char z[2];
;     z[0] = (unsigned char)a;
;     z[1] = (unsigned char)(a >> 8);
;     sink256(z);
;     return z[0] + z[1];
;   }
;
;   /* Each level's frame is an odd number of bytes, so S takes every residue. */
;   __attribute__((noinline)) unsigned walk(unsigned n) {
;     volatile unsigned char odd = (unsigned char)n;
;     unsigned r = aligned8(n, 2, 3) + aligned256(n << 4);
;     if (n)
;       r += walk(n - 1);
;     return r + odd - odd;
;   }
;
;   /* A pointer stored through a pointer beside an aligned local. */
;   __attribute__((noinline)) void store_through(int **pp, int *q) {
;     _Alignas(8) unsigned char buf[8];
;     sink8(buf);
;     *pp = q;
;     keep = q + 1;
;   }
target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809"

@keep = external local_unnamed_addr global ptr, align 1

; Function Attrs: noinline nounwind
define dso_local i16 @aligned8(i16 noundef %a, i16 noundef %b, i16 noundef %c) local_unnamed_addr #0 {
entry:
  %x = alloca [5 x i8], align 8
  %y = alloca [3 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %x) #3
  call void @llvm.lifetime.start.p0(ptr nonnull %y) #3
  %0 = trunc i16 %a to i8
  br label %for.body

for.cond5.preheader:                              ; preds = %for.body
  %1 = trunc i16 %b to i8
  br label %for.body10

for.body:                                         ; preds = %entry, %for.body
  %indvars.iv = phi i16 [ 0, %entry ], [ %indvars.iv.next, %for.body ]
  %2 = trunc nuw nsw i16 %indvars.iv to i8
  %conv3 = add i8 %2, %0
  %uglygep = getelementptr i8, ptr %x, i16 %indvars.iv
  store i8 %conv3, ptr %uglygep, align 1, !tbaa !8
  %indvars.iv.next = add nuw nsw i16 %indvars.iv, 1
  %exitcond.not = icmp eq i16 %indvars.iv.next, 5
  br i1 %exitcond.not, label %for.cond5.preheader, label %for.body, !llvm.loop !9

for.cond.cleanup9:                                ; preds = %for.body10
  call void @sink8(ptr noundef nonnull %x) #3
  call void @sink(ptr noundef nonnull %y) #3
  br label %for.body26

for.body10:                                       ; preds = %for.cond5.preheader, %for.body10
  %indvars.iv68 = phi i16 [ 0, %for.cond5.preheader ], [ %indvars.iv.next69, %for.body10 ]
  %3 = trunc nuw nsw i16 %indvars.iv68 to i8
  %conv13 = add i8 %3, %1
  %uglygep72 = getelementptr i8, ptr %y, i16 %indvars.iv68
  store i8 %conv13, ptr %uglygep72, align 1, !tbaa !8
  %indvars.iv.next69 = add nuw nsw i16 %indvars.iv68, 1
  %exitcond71.not = icmp eq i16 %indvars.iv.next69, 3
  br i1 %exitcond71.not, label %for.cond.cleanup9, label %for.body10, !llvm.loop !12

for.body26:                                       ; preds = %for.cond.cleanup9, %for.body26
  %indvars.iv74 = phi i16 [ 0, %for.cond.cleanup9 ], [ %indvars.iv.next75, %for.body26 ]
  %s.062 = phi i16 [ %c, %for.cond.cleanup9 ], [ %add30, %for.body26 ]
  %uglygep78 = getelementptr i8, ptr %x, i16 %indvars.iv74
  %4 = load i8, ptr %uglygep78, align 1, !tbaa !8
  %conv29 = zext i8 %4 to i16
  %add30 = add i16 %s.062, %conv29
  %indvars.iv.next75 = add nuw nsw i16 %indvars.iv74, 1
  %exitcond77.not = icmp eq i16 %indvars.iv.next75, 5
  br i1 %exitcond77.not, label %for.body40, label %for.body26, !llvm.loop !13

for.cond.cleanup39:                               ; preds = %for.body40
  call void @llvm.lifetime.end.p0(ptr nonnull %y) #3
  call void @llvm.lifetime.end.p0(ptr nonnull %x) #3
  ret i16 %add44

for.body40:                                       ; preds = %for.body26, %for.body40
  %indvars.iv80 = phi i16 [ %indvars.iv.next81, %for.body40 ], [ 0, %for.body26 ]
  %s.164 = phi i16 [ %add44, %for.body40 ], [ %add30, %for.body26 ]
  %uglygep84 = getelementptr i8, ptr %y, i16 %indvars.iv80
  %5 = load i8, ptr %uglygep84, align 1, !tbaa !8
  %conv43 = zext i8 %5 to i16
  %add44 = add i16 %s.164, %conv43
  %indvars.iv.next81 = add nuw nsw i16 %indvars.iv80, 1
  %exitcond83.not = icmp eq i16 %indvars.iv.next81, 3
  br i1 %exitcond83.not, label %for.cond.cleanup39, label %for.body40, !llvm.loop !14
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

declare void @sink8(ptr noundef) local_unnamed_addr #2

declare void @sink(ptr noundef) local_unnamed_addr #2

; Function Attrs: noinline nounwind
define dso_local range(i16 0, 511) i16 @aligned256(i16 noundef %a) local_unnamed_addr #0 {
entry:
  %z = alloca [2 x i8], align 256
  call void @llvm.lifetime.start.p0(ptr nonnull %z) #3
  %conv = trunc i16 %a to i8
  store i8 %conv, ptr %z, align 256, !tbaa !8
  %shr = lshr i16 %a, 8
  %conv1 = trunc nuw i16 %shr to i8
  %arrayidx2 = getelementptr inbounds nuw i8, ptr %z, i16 1
  store i8 %conv1, ptr %arrayidx2, align 1, !tbaa !8
  call void @sink256(ptr noundef nonnull %z) #3
  %0 = load i8, ptr %z, align 256, !tbaa !8
  %conv4 = zext i8 %0 to i16
  %1 = load i8, ptr %arrayidx2, align 1, !tbaa !8
  %conv6 = zext i8 %1 to i16
  %add = add nuw nsw i16 %conv6, %conv4
  call void @llvm.lifetime.end.p0(ptr nonnull %z) #3
  ret i16 %add
}

declare void @sink256(ptr noundef) local_unnamed_addr #2

; Function Attrs: noinline nounwind
define dso_local i16 @walk(i16 noundef %n) local_unnamed_addr #0 {
entry:
  %odd = alloca i8, align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %odd)
  %conv = trunc i16 %n to i8
  store volatile i8 %conv, ptr %odd, align 1, !tbaa !8
  %call = tail call i16 @aligned8(i16 noundef %n, i16 noundef 2, i16 noundef 3)
  %shl = shl i16 %n, 4
  %call1 = tail call i16 @aligned256(i16 noundef %shl)
  %add = add i16 %call1, %call
  %tobool.not = icmp eq i16 %n, 0
  br i1 %tobool.not, label %if.end, label %if.then

if.then:                                          ; preds = %entry
  %sub = add i16 %n, -1
  %call2 = tail call i16 @walk(i16 noundef %sub)
  %add3 = add i16 %call2, %add
  br label %if.end

if.end:                                           ; preds = %if.then, %entry
  %r.0 = phi i16 [ %add3, %if.then ], [ %add, %entry ]
  %odd.0.odd.0.odd.0.odd.0. = load volatile i8, ptr %odd, align 1, !tbaa !8
  %conv4 = zext i8 %odd.0.odd.0.odd.0.odd.0. to i16
  %add5 = add i16 %r.0, %conv4
  %odd.0.odd.0.odd.0.odd.0.9 = load volatile i8, ptr %odd, align 1, !tbaa !8
  %conv6 = zext i8 %odd.0.odd.0.odd.0.odd.0.9 to i16
  %sub7 = sub i16 %add5, %conv6
  call void @llvm.lifetime.end.p0(ptr nonnull %odd)
  ret i16 %sub7
}

; Function Attrs: noinline nounwind
define dso_local void @store_through(ptr nofree noundef writeonly captures(none) initializes((0, 2)) %pp, ptr noundef %q) local_unnamed_addr #0 {
entry:
  %buf = alloca [8 x i8], align 8
  call void @llvm.lifetime.start.p0(ptr nonnull %buf) #3
  call void @sink8(ptr noundef nonnull %buf) #3
  store ptr %q, ptr %pp, align 1, !tbaa !15
  %add.ptr = getelementptr inbounds nuw i8, ptr %q, i16 2
  store ptr %add.ptr, ptr @keep, align 1, !tbaa !15
  call void @llvm.lifetime.end.p0(ptr nonnull %buf) #3
  ret void
}

attributes #0 = { noinline nounwind "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #3 = { nounwind }

!llvm.module.flags = !{!0, !1}
!llvm.errno.tbaa = !{!3}

!0 = !{i32 8, !"PIC Level", i32 2}
!1 = !{i32 7, !"PIE Level", i32 2}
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
!13 = distinct !{!13, !10, !11}
!14 = distinct !{!14, !10, !11}
!15 = !{!16, !16, i64 0}
!16 = !{!"p1 int", !17, i64 0}
!17 = !{!"any pointer", !6, i64 0}
