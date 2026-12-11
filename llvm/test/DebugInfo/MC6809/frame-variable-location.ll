; RUN: llc -mtriple=mc6809 -O0 -filetype=obj -o %t.o %s
; RUN: llvm-dwarfdump --debug-info %t.o | FileCheck %s --check-prefix=S
; RUN: llc -mtriple=mc6809 -O0 -frame-pointer=all -filetype=obj -o %t.fp.o %s
; RUN: llvm-dwarfdump --debug-info %t.fp.o | FileCheck %s --check-prefixes=FP,U
; RUN: llc -mtriple=mc6809-unknown-os9 -O0 -frame-pointer=all -filetype=obj -o %t.os9.o %s
; RUN: llvm-dwarfdump --debug-info %t.os9.o | FileCheck %s --check-prefixes=FP,Y
; RUN: llc -mtriple=mc6809 -O0 -frame-pointer=all -o - %s | FileCheck %s --check-prefix=ASM

; Where the debug information says a variable is, is where the code keeps
; it. Without a frame pointer the frame is addressed from S, the locals
; beyond the area for outgoing arguments. With one they lie at negative
; offsets from it, next to the saved registers, and an argument that came on
; the stack lies beyond those and the return address.
;
;   void h(int a, int *p);
;   int two(int a, int b) { int v = a; h(b, &v); return v; }

; S:      DW_AT_frame_base (DW_OP_reg4 SS)
; S:      DW_AT_location (DW_OP_fbreg +6)
; S-NEXT: DW_AT_name ("a")
; S:      DW_AT_location (DW_OP_fbreg +4)
; S-NEXT: DW_AT_name ("b")
; S:      DW_AT_location (DW_OP_fbreg +2)
; S-NEXT: DW_AT_name ("v")

; U:       DW_AT_frame_base (DW_OP_reg3 SU)
; Y:       DW_AT_frame_base (DW_OP_reg2 IY)
; FP:      DW_AT_location (DW_OP_fbreg -2)
; FP-NEXT: DW_AT_name ("a")
; FP:      DW_AT_location (DW_OP_fbreg -4)
; FP-NEXT: DW_AT_name ("b")
; FP:      DW_AT_location (DW_OP_fbreg -6)
; FP-NEXT: DW_AT_name ("v")

; ASM-LABEL: two:
; ASM:       pshs u
; ASM:       tfr s,u
; ASM:       stx -2,u
; ASM:       std -4,u
; ASM:       leax -6,u
; ASM:       std -6,u

target triple = "mc6809"


; Function Attrs: noinline nounwind optnone
define dso_local i16 @two(i16 noundef %a, i16 noundef %b) #0 !dbg !8 {
entry:
  %a.addr = alloca i16, align 1
  %b.addr = alloca i16, align 1
  %v = alloca i16, align 1
  store i16 %a, ptr %a.addr, align 1
    #dbg_declare(ptr %a.addr, !13, !DIExpression(), !14)
  store i16 %b, ptr %b.addr, align 1
    #dbg_declare(ptr %b.addr, !15, !DIExpression(), !16)
    #dbg_declare(ptr %v, !17, !DIExpression(), !18)
  %0 = load i16, ptr %a.addr, align 1, !dbg !19
  store i16 %0, ptr %v, align 1, !dbg !18
  %1 = load i16, ptr %b.addr, align 1, !dbg !20
  call void @h(i16 noundef %1, ptr noundef %v), !dbg !21
  %2 = load i16, ptr %v, align 1, !dbg !22
  ret i16 %2, !dbg !23
}

declare void @h(i16 noundef, ptr noundef) #1

attributes #0 = { noinline nounwind optnone "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
attributes #1 = { "no-trapping-math"="true" "stack-protector-buffer-size"="8" }

!llvm.dbg.cu = !{!0}
!llvm.module.flags = !{!2, !3, !4, !5, !6}
!llvm.ident = !{!7}

!0 = distinct !DICompileUnit(language: DW_LANG_C11, file: !1, producer: "clang", isOptimized: false, runtimeVersion: 0, emissionKind: FullDebug, splitDebugInlining: false, nameTableKind: None)
!1 = !DIFile(filename: "t5.c", directory: "/")
!2 = !{i32 7, !"Dwarf Version", i32 5}
!3 = !{i32 2, !"Debug Info Version", i32 3}
!4 = !{i32 8, !"PIC Level", i32 2}
!5 = !{i32 7, !"PIE Level", i32 2}
!6 = !{i32 7, !"frame-pointer", i32 2}
!7 = !{!"llvm-mc6809 clang version 24.0.0git (git@github.com:markrvmurray/llvm-mc6809.git 4330c92a01741d96a52e6016b0da61541e20b907)"}
!8 = distinct !DISubprogram(name: "two", scope: !1, file: !1, line: 2, type: !9, scopeLine: 2, flags: DIFlagPrototyped, spFlags: DISPFlagDefinition, unit: !0, retainedNodes: !12)
!9 = !DISubroutineType(types: !10)
!10 = !{!11, !11, !11}
!11 = !DIBasicType(name: "int", size: 16, encoding: DW_ATE_signed)
!12 = !{}
!13 = !DILocalVariable(name: "a", arg: 1, scope: !8, file: !1, line: 2, type: !11)
!14 = !DILocation(line: 2, column: 13, scope: !8)
!15 = !DILocalVariable(name: "b", arg: 2, scope: !8, file: !1, line: 2, type: !11)
!16 = !DILocation(line: 2, column: 20, scope: !8)
!17 = !DILocalVariable(name: "v", scope: !8, file: !1, line: 2, type: !11)
!18 = !DILocation(line: 2, column: 29, scope: !8)
!19 = !DILocation(line: 2, column: 33, scope: !8)
!20 = !DILocation(line: 2, column: 38, scope: !8)
!21 = !DILocation(line: 2, column: 36, scope: !8)
!22 = !DILocation(line: 2, column: 53, scope: !8)
!23 = !DILocation(line: 2, column: 46, scope: !8)
