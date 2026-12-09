; REQUIRES: mc6809-registered-target
; RUN: opt -mtriple=mc6809 -passes=loop-idiom -S < %s | FileCheck %s

; A loop recognized as strlen becomes a call in its preheader, and the call
; took the loop's start location: that of the preheader's terminator, or of
; the header's. A loop cloned by unswitching can have neither, and the call
; then had no location. In a function with debug info the verifier rejects
; that as soon as strlen has a body with debug info of its own, which it has
; when the C library is linked in with LTO: "inlinable function call in a
; function with debug info must have a !dbg location". opt verifies what it
; writes, so each function below failed that way.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"

; Neither branch has a location; the load has. The call takes the load's.
define i16 @from_the_load(ptr %s) !dbg !6 {
; CHECK-LABEL: define i16 @from_the_load(
; CHECK:       entry:
; CHECK-NEXT:    [[STRLEN:%.*]] = call i16 @strlen(ptr [[S:%.*]]), !dbg [[LOAD:![0-9]+]]
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %p = getelementptr inbounds i8, ptr %s, i16 %i
  %c = load i8, ptr %p, align 1, !dbg !9
  %z = icmp eq i8 %c, 0
  %inc = add i16 %i, 1
  br i1 %z, label %exit, label %loop

exit:
  %r = phi i16 [ %i, %loop ]
  ret i16 %r, !dbg !10
}

; Nothing in the loop has a location. The call is at line 0 of the function.
define i16 @line_zero(ptr %s) !dbg !11 {
; CHECK-LABEL: define i16 @line_zero(
; CHECK:       entry:
; CHECK-NEXT:    [[STRLEN:%.*]] = call i16 @strlen(ptr [[S:%.*]]), !dbg [[ZERO:![0-9]+]]
entry:
  br label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %p = getelementptr inbounds i8, ptr %s, i16 %i
  %c = load i8, ptr %p, align 1
  %z = icmp eq i8 %c, 0
  %inc = add i16 %i, 1
  br i1 %z, label %exit, label %loop

exit:
  %r = phi i16 [ %i, %loop ]
  ret i16 %r, !dbg !12
}

; The preheader's branch has a location, and the call still takes that one.
define i16 @from_the_loop(ptr %s) !dbg !13 {
; CHECK-LABEL: define i16 @from_the_loop(
; CHECK:       entry:
; CHECK-NEXT:    [[STRLEN:%.*]] = call i16 @strlen(ptr [[S:%.*]]), !dbg [[START:![0-9]+]]
entry:
  br label %loop, !dbg !14

loop:
  %i = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %p = getelementptr inbounds i8, ptr %s, i16 %i
  %c = load i8, ptr %p, align 1, !dbg !15
  %z = icmp eq i8 %c, 0
  %inc = add i16 %i, 1
  br i1 %z, label %exit, label %loop

exit:
  %r = phi i16 [ %i, %loop ]
  ret i16 %r, !dbg !16
}

; A strlen with a body and debug info, as the linked-in C library has.
define i16 @strlen(ptr %s) !dbg !17 {
  ret i16 0, !dbg !18
}

; CHECK-DAG: [[LOAD]] = !DILocation(line: 12, column: 5, scope: [[F1:![0-9]+]])
; CHECK-DAG: [[F1]] = distinct !DISubprogram(name: "from_the_load"
; CHECK-DAG: [[ZERO]] = !DILocation(line: 0, scope: [[F2:![0-9]+]])
; CHECK-DAG: [[F2]] = distinct !DISubprogram(name: "line_zero"
; CHECK-DAG: [[START]] = !DILocation(line: 31, column: 3, scope: [[F3:![0-9]+]])
; CHECK-DAG: [[F3]] = distinct !DISubprogram(name: "from_the_loop"

!llvm.dbg.cu = !{!0}
!llvm.module.flags = !{!3, !4}

!0 = distinct !DICompileUnit(language: DW_LANG_C11, file: !1, producer: "clang", isOptimized: true, runtimeVersion: 0, emissionKind: FullDebug)
!1 = !DIFile(filename: "t.c", directory: "/")
!3 = !{i32 7, !"Dwarf Version", i32 5}
!4 = !{i32 2, !"Debug Info Version", i32 3}
!5 = !DISubroutineType(types: !{})
!6 = distinct !DISubprogram(name: "from_the_load", scope: !1, file: !1, line: 10, type: !5, scopeLine: 10, spFlags: DISPFlagDefinition | DISPFlagOptimized, unit: !0)
!9 = !DILocation(line: 12, column: 5, scope: !6)
!10 = !DILocation(line: 14, column: 3, scope: !6)
!11 = distinct !DISubprogram(name: "line_zero", scope: !1, file: !1, line: 20, type: !5, scopeLine: 20, spFlags: DISPFlagDefinition | DISPFlagOptimized, unit: !0)
!12 = !DILocation(line: 24, column: 3, scope: !11)
!13 = distinct !DISubprogram(name: "from_the_loop", scope: !1, file: !1, line: 30, type: !5, scopeLine: 30, spFlags: DISPFlagDefinition | DISPFlagOptimized, unit: !0)
!14 = !DILocation(line: 31, column: 3, scope: !13)
!15 = !DILocation(line: 32, column: 5, scope: !13)
!16 = !DILocation(line: 34, column: 3, scope: !13)
!17 = distinct !DISubprogram(name: "strlen", scope: !1, file: !1, line: 40, type: !5, scopeLine: 40, spFlags: DISPFlagDefinition | DISPFlagOptimized, unit: !0)
!18 = !DILocation(line: 41, column: 3, scope: !17)
