; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs \
; RUN:   -lsr-preferred-addressing-mode=none < %s | FileCheck %s --check-prefix=STEPPED
;
; A pointer stepped back and then read at the stepped address is read with a
; pre-decrement, `cmpb ,-x`, without a copy of the pointer from before the
; step.
;
; A step written as `tfr x,y ; leay -2,y` is left for the copy to be folded
; into it (`leay -2,x`). The register an access steps is not renamed by a
; later copy forwarding: `tfr x,y ; std ,--y` is not `std ,--x`, which would
; leave Y unstepped and step X backwards in a loop that walks it forwards.

target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: back:
; CHECK:       [[LOOP:.LBB0_[0-9]+]]:
; CHECK-NOT:   tfr
; CHECK-NOT:   leax -1,x
; CHECK:       cmpb ,-x
define ptr @back(ptr %s, i8 %c, i16 %n) {
entry:
  %end = getelementptr inbounds i8, ptr %s, i16 %n
  br label %cond

cond:
  %p = phi ptr [ %end, %entry ], [ %q, %body ]
  %k = phi i16 [ %n, %entry ], [ %k1, %body ]
  %done = icmp eq i16 %k, 0
  br i1 %done, label %none, label %body

body:
  %k1 = add i16 %k, -1
  %q = getelementptr inbounds i8, ptr %p, i16 -1
  %v = load i8, ptr %q, align 1
  %hit = icmp eq i8 %v, %c
  br i1 %hit, label %found, label %cond

found:
  ret ptr %q

none:
  ret ptr null
}

@environ = external global ptr
declare ptr @find(ptr, ptr)

; The loop that shape comes from is the strength reducer's when it steps the
; pointer the load reads through, which it does when it is not told of the
; auto-increment modes (the second run, and what clang gets): the store
; then writes a step behind the pointer, after the load through it. The
; step is folded into the load and the store writes two steps behind the
; stepped pointer. Told of them, it leaves the loop stepping the pointer the
; store writes through, with the load a step ahead of it: the load reads at
; an offset from that pointer and the step is folded into the store. Either
; way the store's flags are the test.
;
; STEPPED-LABEL: remove:
; STEPPED:       ldx environ
; STEPPED:       ldy ,x++
; STEPPED-NEXT:  sty -4,x
; STEPPED-NEXT:  bne
; STEPPED-NOT:   ,--x
;
; CHECK-LABEL: remove:
; CHECK:       ldx environ
; CHECK:       ld[[V:[dy]]] 2,x
; CHECK-NEXT:  st[[V]] ,x++
; CHECK-NEXT:  bne
; CHECK-NOT:   ,--x
define void @remove(ptr %name) {
entry:
  %offset = alloca i16, align 1
  br label %while.cond

while.cond:
  %f = call ptr @find(ptr %name, ptr %offset)
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %while.body

while.body:
  %env = load ptr, ptr @environ, align 1
  %off = load i16, ptr %offset, align 1
  %start = getelementptr inbounds [2 x i8], ptr %env, i16 %off
  br label %for.cond

for.cond:
  %p = phi ptr [ %start, %while.body ], [ %next, %for.cond ]
  %next = getelementptr inbounds i8, ptr %p, i16 2
  %v = load ptr, ptr %next, align 1
  store ptr %v, ptr %p, align 1
  %end = icmp eq ptr %v, null
  br i1 %end, label %while.cond, label %for.cond

done:
  ret void
}
