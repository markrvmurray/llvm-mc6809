; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -mc6809-compact-region-needs-real-reg=false < %s \
; RUN:   | FileCheck %s --check-prefix=IMAG
;
; A loop counter kept on the stack across the call in the loop. The register
; allocator split it around a compact region (the latch, where it is
; stepped) and gave that region __rs0, an imaginary register: direct-page
; memory, no cheaper than the stack slot. Each pass then reloaded the
; counter into __rs0, stepped it there, carried it over the backedge and
; spilled it back to its slot. A compact region's value that would take an
; imaginary register is spilled instead, and the counter is stepped in its
; slot.
;
; CHECK-LABEL: main:
; CHECK:       leay 2,y
; CHECK-NEXT:  ldd [[SLOT:[0-9]+]],s
; CHECK-NEXT:  addd #-1
; CHECK-NEXT:  std [[SLOT]],s
;
; IMAG-LABEL:  main:
; IMAG:        leay 2,y
; IMAG-NEXT:   ldd <__rs0
; IMAG-NEXT:   addd #-1
; IMAG-NEXT:   std <__rs0

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@main.v = internal unnamed_addr constant [13 x i16] [i16 -32768, i16 -32767, i16 -256, i16 -128, i16 -2, i16 -1, i16 0, i16 1, i16 2, i16 127, i16 255, i16 32766, i16 32767], align 1
@.str = private unnamed_addr constant [32 x i8] c"FAIL saddo16(%d,%d)=%d want %d\0A\00", align 1
@.str.1 = private unnamed_addr constant [12 x i8] c"FAIL %d/%u\0A\00", align 1
@str = private unnamed_addr constant [5 x i8] c"PASS\00", align 1

; Function Attrs: nofree nounwind
define dso_local range(i16 0, 2) i16 @main() local_unnamed_addr #0 {
entry:
  br label %for.cond1.preheader

for.cond1.preheader:                              ; preds = %for.cond.cleanup3, %entry
  %indvars.iv45 = phi i16 [ 0, %entry ], [ %indvars.iv.next46, %for.cond.cleanup3 ]
  %i.041 = phi i16 [ 0, %entry ], [ %inc18, %for.cond.cleanup3 ]
  %fails.040 = phi i16 [ 0, %entry ], [ %fails.2, %for.cond.cleanup3 ]
  %uglygep44 = getelementptr i8, ptr @main.v, i16 %indvars.iv45
  %0 = load i16, ptr %uglygep44, align 1
  %conv2.i = sext i16 %0 to i32
  br label %for.body4

for.cond.cleanup:                                 ; preds = %for.cond.cleanup3
  %tobool.not = icmp eq i16 %fails.2, 0
  br i1 %tobool.not, label %if.end22, label %if.then20

for.cond.cleanup3:                                ; preds = %if.end15
  %inc18 = add nuw nsw i16 %i.041, 1
  %exitcond43.not = icmp eq i16 %inc18, 13
  %indvars.iv.next46 = add nuw nsw i16 %indvars.iv45, 2
  br i1 %exitcond43.not, label %for.cond.cleanup, label %for.cond1.preheader

for.body4:                                        ; preds = %if.end15, %for.cond1.preheader
  %indvars.iv = phi i16 [ 0, %for.cond1.preheader ], [ %indvars.iv.next, %if.end15 ]
  %j.039 = phi i16 [ 0, %for.cond1.preheader ], [ %inc16, %if.end15 ]
  %fails.138 = phi i16 [ %fails.040, %for.cond1.preheader ], [ %fails.2, %if.end15 ]
  %uglygep = getelementptr i8, ptr @main.v, i16 %indvars.iv
  %1 = load i16, ptr %uglygep, align 1
  %call = tail call fastcc i16 @saddo16(i16 noundef %0, i16 noundef %1) #4
  %sub.i = sub i16 0, %1
  %conv3.i = sext i16 %sub.i to i32
  %add.i = add nsw i32 %conv3.i, %conv2.i
  %2 = add nsw i32 %add.i, -32768
  %or.cond.i = icmp ult i32 %2, -65536
  %conv7.i = trunc nsw i32 %add.i to i16
  %retval.0.i = select i1 %or.cond.i, i16 -999, i16 %conv7.i
  %cmp9.not = icmp eq i16 %call, %retval.0.i
  br i1 %cmp9.not, label %if.end15, label %if.then

if.then:                                          ; preds = %for.body4
  %cmp10 = icmp slt i16 %fails.138, 6
  br i1 %cmp10, label %if.then11, label %if.end

if.then11:                                        ; preds = %if.then
  %call14 = tail call i16 (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str, i16 noundef %0, i16 noundef %1, i16 noundef %call, i16 noundef %retval.0.i) #4
  br label %if.end

if.end:                                           ; preds = %if.then11, %if.then
  %inc = add nsw i16 %fails.138, 1
  br label %if.end15

if.end15:                                         ; preds = %if.end, %for.body4
  %fails.2 = phi i16 [ %inc, %if.end ], [ %fails.138, %for.body4 ]
  %inc16 = add nuw nsw i16 %j.039, 1
  %exitcond.not = icmp eq i16 %inc16, 13
  %indvars.iv.next = add nuw nsw i16 %indvars.iv, 2
  br i1 %exitcond.not, label %for.cond.cleanup3, label %for.body4

if.then20:                                        ; preds = %for.cond.cleanup
  %call21 = tail call i16 (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.1, i16 noundef %fails.2, i16 noundef 169) #4
  br label %cleanup

if.end22:                                         ; preds = %for.cond.cleanup
  %puts = tail call i16 @puts(ptr nonnull dereferenceable(1) @str)
  br label %cleanup

cleanup:                                          ; preds = %if.end22, %if.then20
  %retval.0 = phi i16 [ 1, %if.then20 ], [ 0, %if.end22 ]
  ret i16 %retval.0
}

; Function Attrs: mustprogress nofree noinline norecurse nosync nounwind willreturn memory(none)
define internal fastcc noundef i16 @saddo16(i16 noundef %x, i16 noundef %y) unnamed_addr #1 {
entry:
  %sub = sub i16 0, %y
  %0 = tail call { i16, i1 } @llvm.sadd.with.overflow.i16(i16 %x, i16 %sub)
  %1 = extractvalue { i16, i1 } %0, 1
  %2 = extractvalue { i16, i1 } %0, 0
  %retval.0 = select i1 %1, i16 -999, i16 %2
  ret i16 %retval.0
}

; Function Attrs: nofree nounwind
declare noundef i16 @printf(ptr noundef readonly captures(none), ...) local_unnamed_addr #0

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare { i16, i1 } @llvm.sadd.with.overflow.i16(i16, i16) #2

; Function Attrs: nofree nounwind
declare noundef i16 @puts(ptr noundef readonly captures(none)) local_unnamed_addr #3

attributes #0 = { nofree nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { mustprogress nofree noinline norecurse nosync nounwind willreturn memory(none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #2 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #3 = { nofree nounwind }
attributes #4 = { "no-builtin-copysignl" }
