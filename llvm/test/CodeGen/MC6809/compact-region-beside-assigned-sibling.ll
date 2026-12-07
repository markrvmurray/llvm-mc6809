; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
;
; The character loop of test-iconv's main, inlined through wctomb. The
; register allocator splits the character code around a compact region that
; meets, by a copy, a piece of the same value already given __rs0. Spilling a
; compact region's value that would take an imaginary register pays only where
; its neighbours are on the stack; here the copy to __rs0 is free if the
; region shares it, and spilling would make it a store and reshape the loop's
; allocation around it (the loop ran a fifth slower). The region keeps __rs0,
; and the byte stored to the buffer is read from there, not from a slot.
;
; CHECK-LABEL: main:
; CHECK:       ldx #test_iconv_valid.inbuf
; CHECK-NEXT:  ldd {{[0-9]+}},s
; CHECK-NEXT:  leax d,x
; CHECK-NEXT:  ldb <__rs0lo
; CHECK-NEXT:  stb ,x

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@test_iconv_valid.inbuf = external hidden global [1024 x i8], align 1
@test_iconv_valid.utf8buf = external hidden global [1024 x i8], align 1
@test_iconv_valid.outbuf = external hidden global [1024 x i8], align 1
@.str = external hidden unnamed_addr constant [13 x i8], align 1
@.str.1 = external hidden unnamed_addr constant [6 x i8], align 1
@.str.4 = external hidden unnamed_addr constant [25 x i8], align 1
@.str.5 = external hidden unnamed_addr constant [35 x i8], align 1
@.str.13 = external hidden unnamed_addr constant [76 x i8], align 1
@.str.14 = external hidden unnamed_addr constant [63 x i8], align 1
@.str.23 = external hidden unnamed_addr constant [7 x i8], align 1
@.str.1.24 = external hidden unnamed_addr constant [5 x i8], align 1
@.str.3.26 = external hidden unnamed_addr constant [9 x i8], align 1
@__global_locale = external hidden unnamed_addr global ptr, align 1
@errno = external hidden global i16, align 1

; Function Attrs: minsize nounwind optsize
define hidden fastcc range(i16 0, 2) i16 @main() unnamed_addr #0 {
  %1 = alloca [64 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %1) #5
  br label %2

2:                                                ; preds = %34, %0
  %3 = phi i1 [ true, %0 ], [ false, %34 ]
  %4 = phi i16 [ 0, %0 ], [ %35, %34 ]
  br i1 %3, label %5, label %130

5:                                                ; preds = %2
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str, ptr noundef nonnull @.str.1) #6
  call void (ptr, i16, i16, ptr, ...) @__sprintf_chk(ptr noundef nonnull %1, i16 poison, i16 poison, ptr nonnull poison) #7
  %6 = load i8, ptr %1, align 1
  %7 = icmp eq i8 %6, 0
  br i1 %7, label %8, label %17

8:                                                ; preds = %5
  %9 = call fastcc ptr @__locale_env(ptr noundef nonnull @.str.23) #6
  %10 = icmp eq ptr %9, null
  br i1 %10, label %11, label %17

11:                                               ; preds = %8
  %12 = call fastcc ptr @__locale_env(ptr noundef nonnull @.str.3.26) #6
  %13 = icmp eq ptr %12, null
  br i1 %13, label %14, label %17

14:                                               ; preds = %11
  %15 = call fastcc ptr @__locale_env(ptr noundef nonnull @.str.1.24) #6
  %16 = icmp eq ptr %15, null
  br i1 %16, label %22, label %17

17:                                               ; preds = %14, %11, %8, %5
  %18 = phi ptr [ %9, %8 ], [ %15, %14 ], [ %12, %11 ], [ %1, %5 ]
  %19 = call fastcc i16 @__find_locale(ptr noundef nonnull %18) #7
  %20 = icmp eq i16 %19, 0
  br i1 %20, label %21, label %22

21:                                               ; preds = %17
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.4, ptr noundef nonnull %1) #6
  br label %34

22:                                               ; preds = %17, %14
  store ptr inttoptr (i16 1 to ptr), ptr @__global_locale, align 1
  %23 = call fastcc ptr @iconv_open() #7
  %24 = icmp eq ptr %23, inttoptr (i16 -1 to ptr)
  br i1 %24, label %25, label %28

25:                                               ; preds = %22
  %26 = load i16, ptr @errno, align 1
  %27 = call fastcc ptr @strerror(i16 noundef %26) #7
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.5, ptr noundef nonnull @.str.1, ptr noundef nonnull @.str.1, ptr noundef nonnull %27) #6
  br label %34

28:                                               ; preds = %22
  %29 = call fastcc ptr @iconv_open() #7
  %30 = icmp eq ptr %29, inttoptr (i16 -1 to ptr)
  br i1 %30, label %31, label %36

31:                                               ; preds = %28
  %32 = load i16, ptr @errno, align 1
  %33 = call fastcc ptr @strerror(i16 noundef %32) #7
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.5, ptr noundef nonnull @.str.1, ptr noundef nonnull @.str.1, ptr noundef nonnull %33) #6
  br label %34

34:                                               ; preds = %123, %31, %25, %21
  %35 = phi i16 [ 1, %21 ], [ 1, %31 ], [ 1, %25 ], [ %124, %123 ]
  br label %2

36:                                               ; preds = %125, %28
  %37 = phi i16 [ %126, %125 ], [ %4, %28 ]
  %38 = phi i16 [ %127, %125 ], [ 0, %28 ]
  %39 = phi i32 [ %129, %125 ], [ 1, %28 ]
  %40 = phi i32 [ %128, %125 ], [ 0, %28 ]
  %41 = icmp ugt i32 %39, 255
  br i1 %41, label %42, label %44

42:                                               ; preds = %36
  store i16 138, ptr @errno, align 1
  %43 = icmp eq i32 %39, 917999
  br i1 %43, label %50, label %125

44:                                               ; preds = %36
  %45 = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %38
  %46 = trunc nuw i32 %39 to i8
  store i8 %46, ptr %45, align 1
  %47 = icmp eq i32 %40, 0
  %48 = select i1 %47, i32 %39, i32 %40
  %49 = add i16 %38, 1
  br label %50

50:                                               ; preds = %44, %42
  %51 = phi i16 [ %38, %42 ], [ %49, %44 ]
  %52 = phi i32 [ %40, %42 ], [ %48, %44 ]
  %53 = add i16 %51, -1022
  %54 = icmp ult i16 %53, 3
  %55 = icmp eq i32 %39, 917999
  %56 = or i1 %55, %54
  br i1 %56, label %57, label %125

57:                                               ; preds = %50
  %58 = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %51
  br label %59

59:                                               ; preds = %64, %57
  %60 = phi ptr [ @test_iconv_valid.inbuf, %57 ], [ %72, %64 ]
  %61 = phi ptr [ @test_iconv_valid.utf8buf, %57 ], [ %73, %64 ]
  %62 = phi i16 [ 0, %57 ], [ %74, %64 ]
  %63 = icmp ult ptr %60, %58
  br i1 %63, label %64, label %75

64:                                               ; preds = %59
  %65 = urem i16 %62, 9
  %66 = sub i16 %51, %62
  %67 = and i16 %62, 7
  %68 = add nuw nsw i16 %67, 1
  %69 = add nuw nsw i16 %65, 1
  %70 = call i16 @llvm.umin.i16(i16 %69, i16 %66)
  %71 = call i16 @llvm.umin.i16(i16 %70, i16 %68)
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %61, ptr align 1 %60, i16 %71, i1 false)
  %72 = getelementptr inbounds nuw i8, ptr %60, i16 %71
  %73 = getelementptr inbounds nuw i8, ptr %61, i16 %71
  %74 = add i16 %71, %62
  br label %59

75:                                               ; preds = %59
  %76 = phi ptr [ %61, %59 ]
  %77 = phi i16 [ %62, %59 ]
  %78 = ptrtoaddr ptr %76 to i16
  %79 = add i16 %78, sub (i16 0, i16 ptrtoaddr (ptr @test_iconv_valid.utf8buf to i16))
  br label %80

80:                                               ; preds = %87, %75
  %81 = phi ptr [ @test_iconv_valid.utf8buf, %75 ], [ %95, %87 ]
  %82 = phi ptr [ @test_iconv_valid.outbuf, %75 ], [ %96, %87 ]
  %83 = phi i16 [ 0, %75 ], [ %98, %87 ]
  %84 = phi i16 [ 0, %75 ], [ %97, %87 ]
  %85 = freeze i16 %84
  %86 = icmp ult ptr %81, %76
  br i1 %86, label %87, label %99

87:                                               ; preds = %80
  %88 = urem i16 %83, 7
  %89 = sub i16 %79, %83
  %90 = urem i16 %83, 6
  %91 = add nuw nsw i16 %90, 1
  %92 = add nuw nsw i16 %88, 1
  %93 = call i16 @llvm.umin.i16(i16 %92, i16 %89)
  %94 = call i16 @llvm.umin.i16(i16 %93, i16 %91)
  call void @llvm.memcpy.p0.p0.i16(ptr align 1 %82, ptr align 1 %81, i16 %94, i1 false)
  %95 = getelementptr inbounds nuw i8, ptr %81, i16 %94
  %96 = getelementptr inbounds nuw i8, ptr %82, i16 %94
  %97 = add i16 %94, %85
  %98 = add i16 %94, %83
  br label %80

99:                                               ; preds = %80
  %100 = phi i16 [ %83, %80 ]
  %101 = phi i16 [ %85, %80 ]
  %102 = icmp eq i16 %77, %101
  br i1 %102, label %104, label %103

103:                                              ; preds = %99
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.13, ptr noundef nonnull @.str.1, i16 noundef 0, i32 noundef %52, i16 noundef %77, i16 noundef %100, ptr noundef nonnull @.str.1, i16 noundef %101) #6
  br label %104

104:                                              ; preds = %103, %99
  %105 = phi i16 [ 1, %103 ], [ %37, %99 ]
  %106 = call i16 @llvm.umin.i16(i16 %77, i16 %101)
  br label %107

107:                                              ; preds = %120, %104
  %108 = phi i16 [ %105, %104 ], [ %121, %120 ]
  %109 = phi i16 [ 0, %104 ], [ %122, %120 ]
  %110 = icmp eq i16 %109, %106
  br i1 %110, label %123, label %111

111:                                              ; preds = %107
  %112 = getelementptr inbounds nuw i8, ptr @test_iconv_valid.inbuf, i16 %109
  %113 = load i8, ptr %112, align 1
  %114 = getelementptr inbounds nuw i8, ptr @test_iconv_valid.outbuf, i16 %109
  %115 = load i8, ptr %114, align 1
  %116 = icmp eq i8 %113, %115
  br i1 %116, label %120, label %117

117:                                              ; preds = %111
  %118 = zext i8 %115 to i16
  %119 = zext i8 %113 to i16
  call void (ptr, ...) @printf(ptr noundef nonnull dereferenceable(1) @.str.14, ptr noundef nonnull @.str.1, i16 noundef 0, i32 noundef %52, i16 noundef %109, i16 noundef %119, i16 noundef %118) #6
  br label %120

120:                                              ; preds = %117, %111
  %121 = phi i16 [ 1, %117 ], [ %108, %111 ]
  %122 = add nuw nsw i16 %109, 1
  br label %107

123:                                              ; preds = %107
  %124 = phi i16 [ %108, %107 ]
  br i1 %55, label %34, label %125

125:                                              ; preds = %123, %50, %42
  %126 = phi i16 [ %37, %42 ], [ %124, %123 ], [ %37, %50 ]
  %127 = phi i16 [ %38, %42 ], [ 0, %123 ], [ %51, %50 ]
  %128 = phi i32 [ %40, %42 ], [ 0, %123 ], [ %52, %50 ]
  %129 = add i32 %39, 1
  br label %36

130:                                              ; preds = %2
  %131 = phi i16 [ %4, %2 ]
  call void @llvm.lifetime.end.p0(ptr nonnull %1) #5
  %132 = icmp ne i16 %131, 0
  %133 = zext i1 %132 to i16
  ret i16 %133
}

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none)) #1

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i16 @llvm.umin.i16(i16, i16) #2

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none)) #1

; Function Attrs: nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.memcpy.p0.p0.i16(ptr noalias writeonly captures(none), ptr noalias readonly captures(none), i16, i1 immarg) #1

; Function Attrs: minsize nofree norecurse nosync nounwind optsize memory(write, argmem: none, inaccessiblemem: none, target_mem: none)
declare hidden fastcc noundef ptr @iconv_open() unnamed_addr #3

; Function Attrs: minsize nofree norecurse nosync nounwind optsize memory(read, inaccessiblemem: none, target_mem: none)
declare hidden fastcc range(i16 0, 2) i16 @__find_locale(ptr nofree noundef nonnull readonly captures(none)) unnamed_addr #4

; Function Attrs: minsize nounwind optsize
declare hidden fastcc ptr @__locale_env(ptr nofree noundef readonly captures(address)) unnamed_addr #0

; Function Attrs: minsize nounwind optsize
declare hidden void @__sprintf_chk(ptr noalias noundef nonnull, i16, i16, ptr noalias nofree readonly captures(none), ...) unnamed_addr #0

; Function Attrs: minsize nounwind optsize
declare hidden void @printf(ptr nofree noundef readonly captures(none), ...) unnamed_addr #0

; Function Attrs: minsize nounwind optsize
declare hidden fastcc nonnull ptr @strerror(i16 noundef) unnamed_addr #0

attributes #0 = { minsize nounwind optsize "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { nocallback nofree nosync nounwind willreturn memory(argmem: readwrite) }
attributes #2 = { nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none) }
attributes #3 = { minsize nofree norecurse nosync nounwind optsize memory(write, argmem: none, inaccessiblemem: none, target_mem: none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #4 = { minsize nofree norecurse nosync nounwind optsize memory(read, inaccessiblemem: none, target_mem: none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #5 = { nounwind }
attributes #6 = { minsize optsize "no-builtin-copysignl" }
attributes #7 = { minsize nounwind optsize "no-builtin-copysignl" }


