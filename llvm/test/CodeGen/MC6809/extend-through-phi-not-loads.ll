; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-combiner < %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=ASM
;
; An extension after a phi is moved to the phi's inputs where it folds into
; them. A load does not take one in on this CPU, which has no extending
; load: moved there, the extension is an instruction after each load, every
; time round if the load is in a loop, for a value wanted wide once, after
; the loop.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; Two strings read in step; the bytes that differ are widened after the
; loop. The loop reads and compares bytes and widens nothing.
;
; MIR-LABEL: name: differ
; MIR:       bb.{{[0-9]+}}.inc:
; MIR-NOT:     G_ZEXT
; MIR:       bb.{{[0-9]+}}.end:
; MIR:         G_ZEXT
; MIR:         G_ZEXT
;
; ASM-LABEL: differ:
; ASM:       .LBB0_1:
; ASM-NEXT:  tstb
; ASM-NEXT:  beq
; ASM-NEXT:  ldb ,x+
; ASM-NEXT:  lda ,u+
; ASM-NEXT:  pshs a
; ASM-NEXT:  cmpb ,s+
; ASM-NEXT:  beq .LBB0_1
define i16 @differ(ptr %l, ptr %r) {
entry:
  %a0 = load i8, ptr %l, align 1
  %b0 = load i8, ptr %r, align 1
  %same0 = icmp eq i8 %a0, %b0
  br i1 %same0, label %body, label %end

body:
  %i = phi i16 [ %i.next, %inc ], [ 0, %entry ]
  %c = phi i8 [ %a, %inc ], [ %a0, %entry ]
  %nul = icmp eq i8 %c, 0
  br i1 %nul, label %equal, label %inc

inc:
  %i.next = add i16 %i, 1
  %pl = getelementptr inbounds nuw i8, ptr %l, i16 %i.next
  %a = load i8, ptr %pl, align 1
  %pr = getelementptr inbounds nuw i8, ptr %r, i16 %i.next
  %b = load i8, ptr %pr, align 1
  %same = icmp eq i8 %a, %b
  br i1 %same, label %body, label %end

equal:
  ret i16 0

end:
  %a.end = phi i8 [ %a0, %entry ], [ %a, %inc ]
  %b.end = phi i8 [ %b0, %entry ], [ %b, %inc ]
  %ae = zext i8 %a.end to i16
  %be = zext i8 %b.end to i16
  %d = sub i16 %ae, %be
  ret i16 %d
}

; Constants do take the extension in: the phi joins two 16-bit constants
; and nothing is widened.
;
; MIR-LABEL: name: pick
; MIR-NOT:     G_ZEXT
; MIR:         G_PHI
; MIR-NOT:     G_ZEXT
define i16 @pick(i16 %x) {
entry:
  %t = icmp eq i16 %x, 0
  br i1 %t, label %one, label %two

one:
  br label %join

two:
  br label %join

join:
  %v = phi i8 [ 7, %one ], [ 200, %two ]
  %e = zext i8 %v to i16
  ret i16 %e
}
