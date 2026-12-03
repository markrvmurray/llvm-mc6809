; RUN: llc -mtriple=mc6809 -O2 -dp-avail=16 -verify-machineinstrs < %s > %t.on
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s > %t.off
; RUN: cmp %t.on %t.off
; RUN: FileCheck %s < %t.on
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -dp-avail=16 -verify-machineinstrs < %s > %t.os9.on
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s > %t.os9.off
; RUN: cmp %t.os9.on %t.os9.off
; RUN: FileCheck %s < %t.os9.on

; Direct-page allocation places global variables. It leaves a function's
; stack slots where they are.
;
; It once offered them too, to be kept in fixed direct-page bytes, and two
; things were wrong with that. Nothing addressed a slot it had moved: the
; frame no longer held the slot, the code went on reaching it off S, and so
; wrote past its own frame, into its caller's stack or, in a handler, the
; interrupted code's. And it moved the slots of any function, where a fixed
; slot is only right for one that cannot be active twice.
;
; Each function here has a four-byte frame and could have lost it: one that
; anything may call, an interrupt handler, and a handler declared unable to
; interrupt itself. With direct-page bytes on offer every one keeps its
; frame, and the output is the same, byte for byte, as with none.
;
;   extern volatile long vx, vy, vz;
;   void anyones(void) { long x = vx; unsigned char neg = x < 0; long y = x + vz; vy = neg ? y : x; }
;   __attribute__((interrupt)) void irq(void) { /* the same */ }
;   void irq_once(void) { /* the same */ }      marked "interrupt-norecurse" below

@vx = external global i32, align 1
@vy = external global i32, align 1
@vz = external global i32, align 1

; CHECK-NOT: dp_stack
; CHECK-NOT: _dp_stk

define void @anyones() {
; CHECK-LABEL: anyones:
; CHECK:       leas -4,s
; CHECK:       leas 4,s
entry:
  %0 = load volatile i32, ptr @vx, align 1
  %1 = load volatile i32, ptr @vz, align 1
  %neg = icmp slt i32 %0, 0
  %add = select i1 %neg, i32 %1, i32 0
  %cond = add nsw i32 %add, %0
  store volatile i32 %cond, ptr @vy, align 1
  ret void
}

define void @irq() "interrupt" {
; CHECK-LABEL: irq:
; CHECK:       leas -4,s
; CHECK:       leas 4,s
; CHECK:       rti
entry:
  %0 = load volatile i32, ptr @vx, align 1
  %1 = load volatile i32, ptr @vz, align 1
  %neg = icmp slt i32 %0, 0
  %add = select i1 %neg, i32 %1, i32 0
  %cond = add nsw i32 %add, %0
  store volatile i32 %cond, ptr @vy, align 1
  ret void
}

define void @irq_once() "interrupt-norecurse" {
; CHECK-LABEL: irq_once:
; CHECK:       leas -4,s
; CHECK:       leas 4,s
; CHECK:       rti
entry:
  %0 = load volatile i32, ptr @vx, align 1
  %1 = load volatile i32, ptr @vz, align 1
  %neg = icmp slt i32 %0, 0
  %add = select i1 %neg, i32 %1, i32 0
  %cond = add nsw i32 %add, %0
  store volatile i32 %cond, ptr @vy, align 1
  ret void
}

; CHECK-NOT: dp_stack
; CHECK-NOT: _dp_stk
