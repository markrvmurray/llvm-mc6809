; RUN: llc -O2 -asm-verbose=false < %s | FileCheck %s

; picolibc's __findenv after LTO: a walk over the environment (the outer
; loop) runs strncmp's byte loop on each entry, with the count n = end - name
; worked out in the accumulator bank before either loop. The byte loop
; steps the count in an index register (the copy from D runs once a visit,
; on the way in), not in a direct-page register through a saved D:
;
;   pshs d ; ldd <__rs3 ; addd #-1 ; std <__rs3 ; puls d
;
; Inside the byte loop the walk's own pointers and the environment base,
; used only by the outer loop or after it, are spilled round it rather than
; counted against it.

; CHECK-LABEL: __findenv:
; CHECK:         cmpb ,{{[xyu]}}
; CHECK-NEXT:    lbne
; CHECK-NEXT:    ld{{[xyu]}} {{.*}}
; CHECK-NEXT:  .LBB0_{{[0-9]+}}:
; CHECK-NEXT:    lea{{[xyu]}} -1,{{[xyu]}}
; CHECK-NEXT:    bne

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@environ = external hidden unnamed_addr global ptr, align 1, !guid !0

; Function Attrs: nofree norecurse nosync nounwind memory(read, argmem: readwrite, inaccessiblemem: none, target_mem: none)
define hidden fastcc ptr @__findenv(ptr nofree noundef readonly %0, ptr nofree noundef nonnull writeonly captures(none) %1) unnamed_addr #0 !guid !13 {
  %3 = ptrtoint ptr %0 to i16
  %4 = and i16 %3, 3
  %5 = icmp eq i16 %4, 0
  br i1 %5, label %14, label %6

6:                                                ; preds = %9, %2
  %7 = phi ptr [ %10, %9 ], [ %0, %2 ]
  %8 = load i8, ptr %7, align 1, !tbaa !14
  switch i8 %8, label %9 [
    i8 0, label %42
    i8 61, label %145
  ]

9:                                                ; preds = %6
  %10 = getelementptr inbounds nuw i8, ptr %7, i16 1
  %11 = ptrtoint ptr %10 to i16
  %12 = and i16 %11, 3
  %13 = icmp eq i16 %12, 0
  br i1 %13, label %14, label %6, !llvm.loop !15

14:                                               ; preds = %9, %2
  %15 = phi ptr [ %0, %2 ], [ %10, %9 ]
  %16 = load i32, ptr %15, align 1, !tbaa !17
  %17 = sub i32 16843008, %16
  %18 = or i32 %17, %16
  %19 = and i32 %18, -2139062144
  %20 = icmp eq i32 %19, -2139062144
  br i1 %20, label %21, label %36

21:                                               ; preds = %29, %14
  %22 = phi i32 [ %31, %29 ], [ %16, %14 ]
  %23 = phi ptr [ %30, %29 ], [ %15, %14 ]
  %24 = xor i32 %22, 1027423549
  %25 = sub i32 16843008, %24
  %26 = or i32 %25, %22
  %27 = and i32 %26, -2139062144
  %28 = icmp eq i32 %27, -2139062144
  br i1 %28, label %29, label %36

29:                                               ; preds = %21
  %30 = getelementptr inbounds nuw i8, ptr %23, i16 4
  %31 = load i32, ptr %30, align 1, !tbaa !17
  %32 = sub i32 16843008, %31
  %33 = or i32 %32, %31
  %34 = and i32 %33, -2139062144
  %35 = icmp eq i32 %34, -2139062144
  br i1 %35, label %21, label %36, !llvm.loop !19

36:                                               ; preds = %29, %21, %14
  %37 = phi ptr [ %15, %14 ], [ %23, %21 ], [ %30, %29 ]
  br label %38

38:                                               ; preds = %38, %36
  %39 = phi ptr [ %41, %38 ], [ %37, %36 ]
  %40 = load i8, ptr %39, align 1, !tbaa !14
  %41 = getelementptr inbounds nuw i8, ptr %39, i16 1
  switch i8 %40, label %38 [
    i8 61, label %145
    i8 0, label %42
  ]

42:                                               ; preds = %38, %6
  br i1 %5, label %52, label %43

43:                                               ; preds = %47, %42
  %44 = phi ptr [ %48, %47 ], [ %0, %42 ]
  %45 = load i8, ptr %44, align 1, !tbaa !14
  %46 = icmp eq i8 %45, 0
  br i1 %46, label %67, label %47

47:                                               ; preds = %43
  %48 = getelementptr inbounds nuw i8, ptr %44, i16 1
  %49 = ptrtoint ptr %48 to i16
  %50 = and i16 %49, 3
  %51 = icmp eq i16 %50, 0
  br i1 %51, label %52, label %43, !llvm.loop !20

52:                                               ; preds = %47, %42
  %53 = phi ptr [ %0, %42 ], [ %48, %47 ]
  br label %54

54:                                               ; preds = %54, %52
  %55 = phi ptr [ %61, %54 ], [ %53, %52 ]
  %56 = load i32, ptr %55, align 1, !tbaa !17
  %57 = sub i32 16843008, %56
  %58 = or i32 %57, %56
  %59 = and i32 %58, -2139062144
  %60 = icmp eq i32 %59, -2139062144
  %61 = getelementptr inbounds nuw i8, ptr %55, i16 4
  br i1 %60, label %54, label %62, !llvm.loop !21

62:                                               ; preds = %62, %54
  %63 = phi ptr [ %66, %62 ], [ %55, %54 ]
  %64 = load i8, ptr %63, align 1, !tbaa !14
  %65 = icmp eq i8 %64, 0
  %66 = getelementptr inbounds nuw i8, ptr %63, i16 1
  br i1 %65, label %67, label %62, !llvm.loop !22

67:                                               ; preds = %62, %43
  %68 = phi ptr [ %63, %62 ], [ %44, %43 ]
  %69 = ptrtoaddr ptr %68 to i16
  %70 = sub i16 %69, %3
  %71 = load ptr, ptr @environ, align 1, !tbaa !23
  %72 = icmp eq ptr %71, null
  br i1 %72, label %145, label %73

73:                                               ; preds = %67
  %74 = load ptr, ptr %71, align 1, !tbaa !27
  %75 = icmp eq ptr %74, null
  br i1 %75, label %145, label %76

76:                                               ; preds = %73
  %77 = icmp eq i16 %70, 0
  %78 = icmp ugt i16 %70, 3
  br label %79

79:                                               ; preds = %141, %76
  %80 = phi ptr [ %143, %141 ], [ %74, %76 ]
  %81 = phi ptr [ %142, %141 ], [ %71, %76 ]
  br i1 %77, label %129, label %82

82:                                               ; preds = %79
  %83 = ptrtoint ptr %80 to i16
  %84 = or i16 %3, %83
  %85 = and i16 %84, 3
  %86 = icmp eq i16 %85, 0
  %87 = and i1 %86, %78
  br i1 %87, label %88, label %107

88:                                               ; preds = %103, %82
  %89 = phi ptr [ %105, %103 ], [ %0, %82 ]
  %90 = phi ptr [ %104, %103 ], [ %80, %82 ]
  %91 = phi i16 [ %96, %103 ], [ %70, %82 ]
  %92 = load i32, ptr %90, align 1, !tbaa !17
  %93 = load i32, ptr %89, align 1, !tbaa !17
  %94 = icmp eq i32 %92, %93
  br i1 %94, label %95, label %107

95:                                               ; preds = %88
  %96 = add i16 %91, -4
  %97 = icmp eq i16 %96, 0
  br i1 %97, label %129, label %98

98:                                               ; preds = %95
  %99 = sub i32 16843008, %92
  %100 = or i32 %99, %92
  %101 = and i32 %100, -2139062144
  %102 = icmp eq i32 %101, -2139062144
  br i1 %102, label %103, label %129

103:                                              ; preds = %98
  %104 = getelementptr inbounds nuw i8, ptr %90, i16 4
  %105 = getelementptr inbounds nuw i8, ptr %89, i16 4
  %106 = icmp ugt i16 %96, 3
  br i1 %106, label %88, label %107, !llvm.loop !29

107:                                              ; preds = %103, %88, %82
  %108 = phi ptr [ %80, %82 ], [ %90, %88 ], [ %104, %103 ]
  %109 = phi ptr [ %0, %82 ], [ %89, %88 ], [ %105, %103 ]
  %110 = phi i16 [ %70, %82 ], [ %91, %88 ], [ %96, %103 ]
  %111 = load i8, ptr %108, align 1, !tbaa !14
  %112 = load i8, ptr %109, align 1, !tbaa !14
  %113 = icmp eq i8 %111, %112
  br i1 %113, label %114, label %141

114:                                              ; preds = %123, %107
  %115 = phi i8 [ %126, %123 ], [ %111, %107 ]
  %116 = phi i16 [ %119, %123 ], [ %110, %107 ]
  %117 = phi ptr [ %125, %123 ], [ %109, %107 ]
  %118 = phi ptr [ %124, %123 ], [ %108, %107 ]
  %119 = add i16 %116, -1
  %120 = icmp eq i16 %119, 0
  %121 = icmp eq i8 %115, 0
  %122 = or i1 %120, %121
  br i1 %122, label %129, label %123

123:                                              ; preds = %114
  %124 = getelementptr inbounds nuw i8, ptr %118, i16 1
  %125 = getelementptr inbounds nuw i8, ptr %117, i16 1
  %126 = load i8, ptr %124, align 1, !tbaa !14
  %127 = load i8, ptr %125, align 1, !tbaa !14
  %128 = icmp eq i8 %126, %127
  br i1 %128, label %114, label %141, !llvm.loop !30

129:                                              ; preds = %114, %98, %95, %79
  %130 = getelementptr inbounds nuw i8, ptr %80, i16 %70
  %131 = load i8, ptr %130, align 1, !tbaa !14
  %132 = icmp eq i8 %131, 61
  br i1 %132, label %133, label %141

133:                                              ; preds = %129
  %134 = phi ptr [ %81, %129 ]
  %135 = phi ptr [ %130, %129 ]
  %136 = ptrtoaddr ptr %134 to i16
  %137 = ptrtoaddr ptr %71 to i16
  %138 = sub i16 %136, %137
  %139 = ashr exact i16 %138, 1
  store i16 %139, ptr %1, align 1, !tbaa !31
  %140 = getelementptr inbounds nuw i8, ptr %135, i16 1
  br label %145

141:                                              ; preds = %129, %123, %107
  %142 = getelementptr inbounds nuw i8, ptr %81, i16 2
  %143 = load ptr, ptr %142, align 1, !tbaa !27
  %144 = icmp eq ptr %143, null
  br i1 %144, label %145, label %79, !llvm.loop !32

145:                                              ; preds = %141, %133, %73, %67, %38, %6
  %146 = phi ptr [ null, %38 ], [ %140, %133 ], [ null, %67 ], [ null, %73 ], [ null, %141 ], [ null, %6 ]
  ret ptr %146
}

attributes #0 = { nofree norecurse nosync nounwind memory(read, argmem: readwrite, inaccessiblemem: none, target_mem: none) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }

!llvm.ident = !{!1}
!llvm.errno.tbaa = !{!2}
!llvm.module.flags = !{!7, !8, !9, !10, !11, !12}

!0 = !{i64 3366821525425788336}
!1 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 79c8875c8c2cb6de19e9b9ff6249c9ed55cc3a57)"}
!2 = !{!3, !4, i64 0}
!3 = !{!"__libc_errno", !4, i64 0}
!4 = !{!"int", !5, i64 0}
!5 = !{!"omnipotent char", !6, i64 0}
!6 = !{!"Simple C/C++ TBAA"}
!7 = !{i32 7, !"Dwarf Version", i32 5}
!8 = !{i32 2, !"Debug Info Version", i32 3}
!9 = !{i32 8, !"PIC Level", i32 2}
!10 = !{i32 7, !"PIE Level", i32 2}
!11 = !{i32 1, !"ThinLTO", i32 0}
!12 = !{i32 1, !"EnableSplitLTOUnit", i32 1}
!13 = !{i64 8122174198745553168}
!14 = !{!5, !5, i64 0}
!15 = distinct !{!15, !16}
!16 = !{!"llvm.loop.mustprogress"}
!17 = !{!18, !18, i64 0}
!18 = !{!"long", !5, i64 0}
!19 = distinct !{!19, !16}
!20 = distinct !{!20, !16}
!21 = distinct !{!21, !16}
!22 = distinct !{!22, !16}
!23 = !{!24, !24, i64 0}
!24 = !{!"p2 omnipotent char", !25, i64 0}
!25 = !{!"any p2 pointer", !26, i64 0}
!26 = !{!"any pointer", !5, i64 0}
!27 = !{!28, !28, i64 0}
!28 = !{!"p1 omnipotent char", !26, i64 0}
!29 = distinct !{!29, !16}
!30 = distinct !{!30, !16}
!31 = !{!4, !4, i64 0}
!32 = distinct !{!32, !16}
