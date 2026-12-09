; RUN: llc -mcpu=hd6309 -O2 -verify-machineinstrs %s -o - | FileCheck %s

; What the register allocator inserts at the end of a block (the copy that
; starts a split-off piece of a value, and later the reload that feeds the
; copy) went immediately above the first terminator. A terminator often
; reads a register that cannot give way, written just above it. When the
; inserted value has no register that avoids that one, it cannot be
; allocated: "ran out of registers during register allocation". On the 6309
; a 32-bit value has only Q, which is all four byte accumulators.
;
; Two shapes, both from the C library's maths functions compiled with
; link-time optimization:
;
; y0: a spilled 32-bit operand of a compare-and-branch is reloaded into Q
; just above it, and the copy of another 32-bit value went between the two.
; rootn: a byte taken from a 16-bit value (in A or B, either of which is
; part of Q) is tested by the branch, and a 32-bit copy went between.
;
; The insert point is now above the stretch. Each function failed to
; compile before, and does with -split-before-terminator-inputs=0.

; The reload stays next to the compare it feeds.
; CHECK-LABEL: y0:
; CHECK:      {{^}}.LBB0_{{[0-9]+}}: {{.*}}if.then21
; CHECK-NEXT: ldq {{[0-9]+}},s
; CHECK-NEXT: subw #0
; CHECK-NEXT: sbcd #18432
; CHECK:      .Lfunc_end0:

; CHECK-LABEL: rootn:
; CHECK:      .Lfunc_end1:

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

%struct.ff = type { double, double }

@VAL.232 = external hidden constant double, align 1
@VAL.235 = external hidden constant double, align 1
@VAL.449 = external hidden constant double, align 1
@VAL.452 = external hidden constant double, align 1

; Function Attrs: nounwind
define hidden fastcc double @y0(double noundef %x) unnamed_addr #0 {
entry:
  %__x.addr.i = alloca double, align 1
  %s = alloca double, align 1
  %c = alloca double, align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %s) #10
  call void @llvm.lifetime.start.p0(ptr nonnull %c) #10
  %0 = bitcast double %x to i64
  %ew_u.sroa.0.0.extract.shift = lshr i64 %0, 32
  %ew_u.sroa.0.0.extract.trunc = trunc nuw i64 %ew_u.sroa.0.0.extract.shift to i32
  %ew_u.sroa.5.0.extract.trunc = trunc i64 %0 to i32
  tail call void (...) @llvm.fake.use(i64 %0)
  %and = and i32 %ew_u.sroa.0.0.extract.trunc, 2147483647
  %or = or i32 %and, %ew_u.sroa.5.0.extract.trunc
  %cmp = icmp eq i32 %or, 0
  br i1 %cmp, label %if.then, label %if.end

if.then:                                          ; preds = %entry
  %1 = load volatile double, ptr @VAL.232, align 1, !tbaa !7
  %div.i = fdiv double -1.000000e+00, %1
  br label %cleanup

if.end:                                           ; preds = %entry
  %2 = icmp ne i32 %ew_u.sroa.5.0.extract.trunc, 0
  %shr.i = zext i1 %2 to i32
  %or1.i = or i32 %and, %shr.i
  %3 = icmp samesign ult i32 %or1.i, 2146435073
  br i1 %3, label %if.end5, label %if.then3

if.then3:                                         ; preds = %if.end
  %add = fadd double %x, %x
  call void @llvm.lifetime.start.p0(ptr nonnull %__x.addr.i)
  store double %add, ptr %__x.addr.i, align 1, !tbaa !7
  call void asm sideeffect "", "=*m,*m"(ptr nonnull elementtype(double) %__x.addr.i, ptr nonnull elementtype(double) %__x.addr.i) #10, !srcloc !11
  %4 = load double, ptr %__x.addr.i, align 1, !tbaa !7
  call void @llvm.lifetime.end.p0(ptr nonnull %__x.addr.i)
  br label %cleanup

if.end5:                                          ; preds = %if.end
  %cmp6 = icmp slt i64 %0, 0
  br i1 %cmp6, label %if.end.i, label %if.end9

if.end.i:                                         ; preds = %if.end5
  %5 = load volatile double, ptr @VAL.235, align 1, !tbaa !7
  %6 = load volatile double, ptr @VAL.235, align 1, !tbaa !7
  %div.i1 = fdiv double %5, %6
  br label %cleanup

if.end9:                                          ; preds = %if.end5
  %cmp10 = icmp samesign ugt i32 %and, 2146435071
  br i1 %cmp10, label %cleanup, label %if.end12

if.end12:                                         ; preds = %if.end9
  %cmp13 = icmp samesign ugt i32 %and, 1073741823
  br i1 %cmp13, label %if.then14, label %if.end39

if.then14:                                        ; preds = %if.end12
  call void @sincos(double noundef %x, ptr noundef nonnull %s, ptr noundef nonnull %c) #11
  %7 = load double, ptr %s, align 1, !tbaa !7
  %8 = load double, ptr %c, align 1, !tbaa !7
  %sub = fsub double %7, %8
  %add15 = fadd double %7, %8
  %cmp16 = icmp samesign ult i32 %and, 2145386496
  br i1 %cmp16, label %if.then17, label %if.then26

if.then17:                                        ; preds = %if.then14
  %add18 = fadd double %x, %x
  %call19 = call double @cos(double noundef %add18) #11
  %fneg = fneg double %call19
  %9 = load double, ptr %s, align 1, !tbaa !7
  %10 = load double, ptr %c, align 1, !tbaa !7
  %mul = fmul double %9, %10
  %cmp20 = fcmp olt double %mul, 0.000000e+00
  br i1 %cmp20, label %if.then21, label %if.else

if.then21:                                        ; preds = %if.then17
  %div = fdiv double %fneg, %sub
  br label %if.end24

if.else:                                          ; preds = %if.then17
  %div22 = fdiv double %fneg, %add15
  br label %if.end24

if.end24:                                         ; preds = %if.else, %if.then21
  %ss.0 = phi double [ %sub, %if.then21 ], [ %div22, %if.else ]
  %cc.0 = phi double [ %div, %if.then21 ], [ %add15, %if.else ]
  %cmp25 = icmp samesign ugt i32 %and, 1207959552
  br i1 %cmp25, label %if.then26, label %if.else30

if.then26:                                        ; preds = %if.end24, %if.then14
  %cc.07 = phi double [ %cc.0, %if.end24 ], [ %add15, %if.then14 ]
  %ss.06 = phi double [ %ss.0, %if.end24 ], [ %sub, %if.then14 ]
  %mul27 = fmul double %ss.06, f0x3FE20DD750429B6D
  %call.i = call double @__sqrtdf2(double noundef %x) #11, !inline_history !12
  %div29 = fdiv double %mul27, %call.i
  br label %cleanup

if.else30:                                        ; preds = %if.end24
  %call31 = call fastcc double @pzero(double noundef %x) #12
  %call32 = call fastcc double @qzero(double noundef %x) #12
  %mul34 = fmul double %cc.0, %call32
  %11 = call double @llvm.fmuladd.f64(double %call31, double %ss.0, double %mul34)
  %mul35 = fmul double %11, f0x3FE20DD750429B6D
  %call.i2 = call double @__sqrtdf2(double noundef %x) #11, !inline_history !12
  %div37 = fdiv double %mul35, %call.i2
  br label %cleanup

if.end39:                                         ; preds = %if.end12
  %cmp40 = icmp samesign ult i32 %and, 1044381697
  br i1 %cmp40, label %if.then41, label %if.end44

if.then41:                                        ; preds = %if.end39
  %call42 = tail call double @log(double noundef %x) #11
  %12 = tail call double @llvm.fmuladd.f64(double %call42, double f0x3FE45F306DC9C883, double f0xBFB2E4D699CBD01F)
  br label %cleanup

if.end44:                                         ; preds = %if.end39
  %mul45 = fmul double %x, %x
  %13 = tail call double @llvm.fmuladd.f64(double %mul45, double f0xBDC5E43D693FB3C8, double f0x3E5500573B4EABD4)
  %14 = tail call double @llvm.fmuladd.f64(double %mul45, double %13, double f0xBECFFEA773D25CAD)
  %15 = tail call double @llvm.fmuladd.f64(double %mul45, double %14, double f0x3F36C54D20B29B6B)
  %16 = tail call double @llvm.fmuladd.f64(double %mul45, double %15, double f0xBF8C4CE8B16CFA97)
  %17 = tail call double @llvm.fmuladd.f64(double %mul45, double %16, double f0x3FC69D019DE9E3FC)
  %18 = tail call double @llvm.fmuladd.f64(double %mul45, double %17, double f0xBFB2E4D699CBD01F)
  %19 = tail call double @llvm.fmuladd.f64(double %mul45, double f0x3DFE50183BD6D9EF, double f0x3E91642D7FF202FD)
  %20 = tail call double @llvm.fmuladd.f64(double %mul45, double %19, double f0x3F13ECBBF578C6C1)
  %21 = tail call double @llvm.fmuladd.f64(double %mul45, double %20, double f0x3F8A127091C9C71A)
  %22 = tail call double @llvm.fmuladd.f64(double %mul45, double %21, double 1.000000e+00)
  %div56 = fdiv double %18, %22
  %call57 = tail call fastcc double @j0(double noundef %x) #12
  %call58 = tail call double @log(double noundef %x) #11
  %mul59 = fmul double %call57, %call58
  %23 = tail call double @llvm.fmuladd.f64(double %mul59, double f0x3FE45F306DC9C883, double %div56)
  br label %cleanup

cleanup:                                          ; preds = %if.end44, %if.then41, %if.else30, %if.then26, %if.end9, %if.end.i, %if.then3, %if.then
  %ss.1 = phi double [ undef, %if.then ], [ undef, %if.then3 ], [ %ss.06, %if.then26 ], [ undef, %if.end44 ], [ undef, %if.end9 ], [ undef, %if.then41 ], [ %ss.0, %if.else30 ], [ undef, %if.end.i ]
  %cc.1 = phi double [ undef, %if.then ], [ undef, %if.then3 ], [ %cc.07, %if.then26 ], [ undef, %if.end44 ], [ undef, %if.end9 ], [ undef, %if.then41 ], [ %cc.0, %if.else30 ], [ undef, %if.end.i ]
  %u.1 = phi double [ undef, %if.then ], [ undef, %if.then3 ], [ undef, %if.then26 ], [ %18, %if.end44 ], [ undef, %if.end9 ], [ undef, %if.then41 ], [ %call31, %if.else30 ], [ undef, %if.end.i ]
  %v.1 = phi double [ undef, %if.then ], [ undef, %if.then3 ], [ undef, %if.then26 ], [ %22, %if.end44 ], [ undef, %if.end9 ], [ undef, %if.then41 ], [ %call32, %if.else30 ], [ undef, %if.end.i ]
  %z.1 = phi double [ undef, %if.then ], [ undef, %if.then3 ], [ %div29, %if.then26 ], [ %mul45, %if.end44 ], [ undef, %if.end9 ], [ undef, %if.then41 ], [ %div37, %if.else30 ], [ undef, %if.end.i ]
  %retval.0 = phi double [ %div.i, %if.then ], [ %4, %if.then3 ], [ %div29, %if.then26 ], [ %23, %if.end44 ], [ 0.000000e+00, %if.end9 ], [ %12, %if.then41 ], [ %div37, %if.else30 ], [ %div.i1, %if.end.i ]
  notail call void (...) @llvm.fake.use(i32 %ew_u.sroa.5.0.extract.trunc) #10
  notail call void (...) @llvm.fake.use(i32 %and) #10
  notail call void (...) @llvm.fake.use(i32 %ew_u.sroa.0.0.extract.trunc) #10
  notail call void (...) @llvm.fake.use(double %v.1) #10
  notail call void (...) @llvm.fake.use(double %u.1) #10
  notail call void (...) @llvm.fake.use(double %cc.1) #10
  notail call void (...) @llvm.fake.use(double %ss.1) #10
  %fake.use82 = load double, ptr %c, align 1
  notail call void (...) @llvm.fake.use(double %fake.use82) #10
  call void @llvm.lifetime.end.p0(ptr nonnull %c) #10
  %fake.use85 = load double, ptr %s, align 1
  notail call void (...) @llvm.fake.use(double %fake.use85) #10
  call void @llvm.lifetime.end.p0(ptr nonnull %s) #10
  notail call void (...) @llvm.fake.use(double %z.1) #10
  notail call void (...) @llvm.fake.use(double %x) #10
  ret double %retval.0
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare void @llvm.fake.use(...) #2

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

; Function Attrs: nounwind
declare dso_local void @sincos(double noundef, ptr noundef initializes((0, 8)), ptr noundef initializes((0, 8))) local_unnamed_addr #3

; Function Attrs: nounwind
declare dso_local double @cos(double noundef) local_unnamed_addr #0

declare dso_local double @__sqrtdf2(double noundef) local_unnamed_addr #4

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare hidden fastcc double @pzero(double noundef) unnamed_addr #5

; Function Attrs: mustprogress nofree norecurse nosync nounwind willreturn memory(inaccessiblemem: readwrite)
declare hidden fastcc double @qzero(double noundef) unnamed_addr #5

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.fmuladd.f64(double, double, double) #6

; Function Attrs: nofree norecurse nosync nounwind memory(inaccessiblemem: readwrite)
declare dso_local double @log(double noundef) local_unnamed_addr #7

; Function Attrs: nounwind
declare hidden fastcc double @j0(double noundef) unnamed_addr #0

; Function Attrs: nounwind optsize
define hidden fastcc double @rootn(double noundef %x, i64 noundef %y) unnamed_addr #8 {
entry:
  %quo = alloca %struct.ff, align 1
  %cmp = icmp eq i64 %y, 0
  br i1 %cmp, label %if.then, label %lor.lhs.false

lor.lhs.false:                                    ; preds = %entry
  %cmp1 = fcmp olt double %x, 0.000000e+00
  %and = and i64 %y, 1
  %cmp2 = icmp eq i64 %and, 0
  %or.cond76 = and i1 %cmp1, %cmp2
  br i1 %or.cond76, label %if.then, label %if.end

if.then:                                          ; preds = %lor.lhs.false, %entry
  %0 = load volatile double, ptr @VAL.452, align 1, !tbaa !7
  %1 = load volatile double, ptr @VAL.452, align 1, !tbaa !7
  %div.i = fdiv double %0, %1
  br label %return

if.end:                                           ; preds = %lor.lhs.false
  %2 = bitcast double %x to i64
  %ew_u.sroa.0.0.extract.shift.i = lshr i64 %2, 32
  %ew_u.sroa.0.0.extract.trunc.i = trunc nuw i64 %ew_u.sroa.0.0.extract.shift.i to i32
  %ew_u.sroa.4.0.extract.trunc.i = trunc i64 %2 to i32
  %and.i = and i32 %ew_u.sroa.0.0.extract.trunc.i, 2147483647
  %3 = icmp ne i32 %ew_u.sroa.4.0.extract.trunc.i, 0
  %shr.i = zext i1 %3 to i32
  %or1.i = or i32 %and.i, %shr.i
  %4 = icmp samesign ult i32 %or1.i, 2146435073
  br i1 %4, label %if.end5, label %if.then4

if.then4:                                         ; preds = %if.end
  %add = fadd double %x, %x
  br label %return

if.end5:                                          ; preds = %if.end
  %sub2.neg.i = add nsw i32 %and.i, -2146435072
  %shr5.neg.i = ashr i32 %sub2.neg.i, 31
  %conv.neg.i = trunc nsw i32 %shr5.neg.i to i16
  %tobool7.not = icmp eq i16 %conv.neg.i, -1
  br i1 %tobool7.not, label %if.end12, label %if.then8

if.then8:                                         ; preds = %if.end5
  %cmp9 = icmp sgt i64 %y, 0
  br i1 %cmp9, label %return, label %if.end11

if.end11:                                         ; preds = %if.then8
  %div = fdiv double 1.000000e+00, %x
  br label %return

if.end12:                                         ; preds = %if.end5
  %cmp13 = fcmp oeq double %x, 0.000000e+00
  br i1 %cmp13, label %if.then14, label %if.end26

if.then14:                                        ; preds = %if.end12
  %cmp15 = icmp slt i64 %y, 0
  br i1 %cmp15, label %if.then16, label %if.end21

if.then16:                                        ; preds = %if.then14
  br i1 %cmp2, label %land.end, label %land.rhs

land.rhs:                                         ; preds = %if.then16
  %5 = tail call i1 @llvm.is.fpclass.f64(double %x, /* (pzero) */ i32 64)
  %6 = select i1 %5, double 1.000000e+00, double -1.000000e+00
  br label %land.end

land.end:                                         ; preds = %land.rhs, %if.then16
  %land.ext = phi double [ 1.000000e+00, %if.then16 ], [ %6, %land.rhs ]
  %7 = load volatile double, ptr @VAL.449, align 1, !tbaa !7
  %div.i8 = fdiv double %land.ext, %7
  br label %return

if.end21:                                         ; preds = %if.then14
  %.x = select i1 %cmp2, double 0.000000e+00, double %x
  br label %return

if.end26:                                         ; preds = %if.end12
  switch i64 %y, label %if.end36 [
    i64 1, label %return
    i64 -1, label %if.then33
  ]

if.then33:                                        ; preds = %if.end26
  %div34 = fdiv double 1.000000e+00, %x
  br label %return

if.end36:                                         ; preds = %if.end26
  %8 = tail call double @llvm.fabs.f64(double %x)
  %9 = add i64 %y, -4096
  %or.cond = icmp ult i64 %9, -8191
  br i1 %or.cond, label %if.then42, label %if.else

if.then42:                                        ; preds = %if.end36
  %conv43 = sitofp i64 %y to double
  %div44 = fdiv double 1.000000e+00, %conv43
  %call45 = tail call double @pow(double noundef %8, double noundef %div44) #13
  br label %if.end49

if.else:                                          ; preds = %if.end36
  call void @llvm.lifetime.start.p0(ptr nonnull %quo) #10
  %conv46 = sitofp i64 %y to double
  call fastcc void @ff_div_f_(ptr dead_on_unwind noalias writable align 1 %quo, double noundef %conv46) #14
  %10 = load double, ptr %quo, align 1, !tbaa !13
  %call47 = tail call double @pow(double noundef %8, double noundef %10) #13
  %lo = getelementptr inbounds nuw i8, ptr %quo, i16 8
  %11 = load double, ptr %lo, align 1, !tbaa !15
  %call48 = tail call double @pow(double noundef %8, double noundef %11) #13
  %mul = fmul double %call47, %call48
  call void @llvm.lifetime.end.p0(ptr nonnull %quo) #10
  br label %if.end49

if.end49:                                         ; preds = %if.else, %if.then42
  %ret.0 = phi double [ %call45, %if.then42 ], [ %mul, %if.else ]
  %12 = tail call double @llvm.copysign.f64(double %ret.0, double %x)
  br label %return

return:                                           ; preds = %if.end49, %if.then33, %if.end26, %if.end21, %land.end, %if.end11, %if.then8, %if.then4, %if.then
  %retval.0 = phi double [ %div.i, %if.then ], [ %add, %if.then4 ], [ %12, %if.end49 ], [ %div, %if.end11 ], [ %div.i8, %land.end ], [ %.x, %if.end21 ], [ %x, %if.then8 ], [ %div34, %if.then33 ], [ %x, %if.end26 ]
  ret double %retval.0
}

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i1 @llvm.is.fpclass.f64(double, i32 immarg) #6

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.fabs.f64(double) #6

; Function Attrs: nounwind optsize
declare dso_local double @pow(double noundef, double noundef) local_unnamed_addr #8

; Function Attrs: inlinehint nofree norecurse nosync nounwind optsize memory(argmem: write, inaccessiblemem: readwrite)
declare hidden fastcc void @ff_div_f_(ptr dead_on_unwind noalias nofree nonnull writable writeonly align 1 captures(none) initializes((0, 16)), double noundef) unnamed_addr #9

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare double @llvm.copysign.f64(double, double) #6

attributes #0 = { nounwind "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { nocallback nofree nosync nounwind willreturn memory(inaccessiblemem: readwrite) }
attributes #3 = { nounwind "no-builtin-copysignl" "no-builtins" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #4 = { "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #5 = { mustprogress nofree norecurse nosync nounwind willreturn memory(inaccessiblemem: readwrite) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #6 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #7 = { nofree norecurse nosync nounwind memory(inaccessiblemem: readwrite) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #8 = { nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #9 = { inlinehint nofree norecurse nosync nounwind optsize memory(argmem: write, inaccessiblemem: readwrite) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }
attributes #10 = { nounwind }
attributes #11 = { nounwind "no-builtin-copysignl" }
attributes #12 = { "no-builtin-copysignl" }
attributes #13 = { nounwind optsize "no-builtin-copysignl" }
attributes #14 = { optsize "no-builtin-copysignl" }

!llvm.module.flags = !{!0, !1, !2, !3, !4, !5, !6}

!0 = !{i32 7, !"Dwarf Version", i32 5}
!1 = !{i32 2, !"Debug Info Version", i32 3}
!2 = !{i32 8, !"PIC Level", i32 2}
!3 = !{i32 7, !"PIE Level", i32 2}
!4 = !{i32 1, !"ThinLTO", i32 0}
!5 = !{i32 1, !"EnableSplitLTOUnit", i32 1}
!6 = !{i32 1, !"long-double-type", !"double"}
!7 = !{!8, !8, i64 0}
!8 = !{!"double", !9, i64 0}
!9 = !{!"omnipotent char", !10, i64 0}
!10 = !{!"Simple C/C++ TBAA"}
!11 = !{i64 2147851502}
!12 = distinct !{null}
!13 = !{!14, !8, i64 0}
!14 = !{!"", !8, i64 0, !8, i64 8}
!15 = !{!14, !8, i64 8}
