; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809 -O2 -stop-after=legalizer < %s | FileCheck %s --check-prefix=MIR
; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; The stack pointer as it was, kept and put back: what the scope of a
; variable-length array does on its way in and out. Where the way out is the
; function's return the optimiser drops the pair and the epilogue does the
; work, so these are the cases where it has to stay: more code after the
; scope, and a scope entered again each time round a loop. Each is a copy
; from or to S; the copy kept across the call lives in the frame, which U
; addresses because S moves.

target triple = "mc6809-unknown-unknown"

declare void @take(ptr, i16)
declare ptr @llvm.stacksave.p0()
declare void @llvm.stackrestore.p0(ptr)

; MIR-LABEL: name: block
; MIR:       [[SAVED:%[0-9]+]]:_(p0) = COPY $ss
; MIR:       LongBranchSubroutine @take
; MIR:       $ss = COPY [[SAVED]](p0)
; MIR:       LongBranchSubroutine @take
;
; CHECK-LABEL: block:
; CHECK:       {{tfr s,u|leau ,s}}
; CHECK:       sts [[SLOT:-[0-9]+]],u
; CHECK:       lbsr take
; CHECK:       lds [[SLOT]],u
; CHECK:       lbsr take
; CHECK:       {{tfr u,s|leas ,u}}
define void @block(i16 %n) {
  %sp = call ptr @llvm.stacksave.p0()
  %buf = alloca i8, i16 %n
  call void @take(ptr %buf, i16 %n)
  call void @llvm.stackrestore.p0(ptr %sp)
  call void @take(ptr null, i16 %n)
  ret void
}

; MIR-LABEL: name: each
; MIR:       bb.{{[0-9]+}}.body:
; MIR:       [[SAVED:%[0-9]+]]:_(p0) = COPY $ss
; MIR:       LongBranchSubroutine @take
; MIR:       $ss = COPY [[SAVED]](p0)
; MIR:       G_BRCOND
;
; CHECK-LABEL: each:
; CHECK:       {{tfr s,u|leau ,s}}
; CHECK:       .LBB1_1:
; CHECK:       sts [[SLOT:-[0-9]+]],u
; CHECK:       lbsr take
; CHECK:       lds [[SLOT]],u
; CHECK:       bne .LBB1_1
; CHECK:       {{tfr u,s|leas ,u}}
define void @each(i16 %n) {
entry:
  br label %body

body:
  %i = phi i16 [ %n, %entry ], [ %next, %body ]
  %sp = call ptr @llvm.stacksave.p0()
  %buf = alloca i8, i16 %i
  call void @take(ptr %buf, i16 %i)
  call void @llvm.stackrestore.p0(ptr %sp)
  %next = add i16 %i, -1
  %more = icmp ne i16 %next, 0
  br i1 %more, label %body, label %done

done:
  ret void
}

; On its own the stack pointer is a pointer like any other, and needs no
; frame.
; MIR-LABEL: name: where
; MIR:       [[SAVED:%[0-9]+]]:_(p0) = COPY $ss
; MIR:       $ix = COPY [[SAVED]](p0)
;
; CHECK-LABEL: where:
; CHECK-NOT:   leas
; CHECK-NOT:   pshs
; CHECK:       {{tfr s,x|leax ,s}}
; CHECK-NEXT:  rts
define ptr @where() {
  %sp = call ptr @llvm.stacksave.p0()
  ret ptr %sp
}
