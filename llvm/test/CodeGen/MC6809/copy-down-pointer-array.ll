; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s

; for (; (p[0] = p[1]) != NULL; p++) ;
;
; An array of pointers closed up over one taken out (unsetenv). The load
; reads a step ahead of the store, so the stepped pointer is made first, for
; the load to read through, and the store went through the pointer as it
; was: two registers, and a copy from one to the other every time round
; (`leay 2,y ; ldd ,y ; std ,x ; tfr y,x ; bne`). The load reads at an
; offset from the one pointer, the step is folded into the store, and the
; store's flags are the test.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: rm:
; CHECK:       .LBB0_1:
; CHECK-NEXT:    ldd 2,x
; CHECK-NEXT:    std ,x++
; CHECK-NEXT:    bne .LBB0_1
; CHECK-NEXT:    rts
define void @rm(ptr %p) {
entry:
  br label %for.cond

for.cond:
  %p.addr.0 = phi ptr [ %p, %entry ], [ %arrayidx, %for.cond ]
  %arrayidx = getelementptr inbounds nuw i8, ptr %p.addr.0, i16 2
  %0 = load ptr, ptr %arrayidx, align 1
  store ptr %0, ptr %p.addr.0, align 1
  %cmp.not = icmp eq ptr %0, null
  br i1 %cmp.not, label %for.end, label %for.cond

for.end:
  ret void
}

; The pointer wanted after the loop (as -Og keeps it, for the debugger). The
; loop strength reducer then carries the pointer a step behind, with the
; store through one step on and the load through two (`ldd 4,x ; leax 2,x ;
; std ,x`): the pointer that goes round is made the one the store goes
; through, and the load reads at an offset from it.
; CHECK-LABEL: rm_kept:
; CHECK:       .LBB1_1:
; CHECK-NEXT:    ldd 2,x
; CHECK-NEXT:    std ,x++
; CHECK-NEXT:    bne .LBB1_1
; CHECK-NEXT:    leax -2,x
; CHECK-NEXT:    rts
define void @rm_kept(ptr %p) {
entry:
  br label %for.cond

for.cond:
  %p.addr.0 = phi ptr [ %p, %entry ], [ %arrayidx, %for.cond ]
  %arrayidx = getelementptr inbounds nuw i8, ptr %p.addr.0, i16 2
  %0 = load ptr, ptr %arrayidx, align 1
  store ptr %0, ptr %p.addr.0, align 1
  %cmp.not = icmp eq ptr %0, null
  br i1 %cmp.not, label %for.end, label %for.cond

for.end:
  notail call void (...) @llvm.fake.use(ptr nonnull %p.addr.0)
  ret void
}

declare void @llvm.fake.use(...)
