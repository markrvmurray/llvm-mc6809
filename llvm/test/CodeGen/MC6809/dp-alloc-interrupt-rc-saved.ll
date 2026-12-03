; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -dp-avail=64 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; An interrupt handler saves the direct-page registers it writes, because the
; code it interrupted may be using them, and it does so whether or not
; direct-page allocation is on.
;
; Direct-page allocation once offered those registers as candidates of its
; own. A handler that made no calls and wrote one had it taken out of the
; save and the restore, and nothing renamed its uses to the byte it had been
; given: the handler wrote the shared register and returned with the
; interrupted code's value gone. (A compiler with assertions stopped first,
; on the register's missing 16-bit parent.) Only the 6309 could get there:
; on the 6809 these registers are never handed out.
;
; clang -O2 -mcpu=hd6309 output for:
;
;   extern volatile long vx, vy, vz;
;   __attribute__((interrupt)) void irq_keeps_rc(void) {
;     long x = vx; unsigned char neg = x < 0; long y = x + vz; vy = neg ? y : x;
;   }
;   __attribute__((interrupt("firq"))) void firq_keeps_rc(void) { /* the same */ }
;
; The sign of x has to be kept as a byte while Q, which every accumulator is
; part of, holds a 32-bit value: that is what puts it in __rc0.

@vx = external global i32, align 1
@vy = external global i32, align 1
@vz = external global i32, align 1

define void @irq_keeps_rc() "interrupt" {
; CHECK-LABEL: irq_keeps_rc:
; CHECK:       lda <__rc0
; CHECK-NEXT:  pshs a
; CHECK:       stb <__rc0
; CHECK:       puls a
; CHECK-NEXT:  sta <__rc0
; CHECK-NEXT:  rti
entry:
  %0 = load volatile i32, ptr @vx, align 1
  %1 = load volatile i32, ptr @vz, align 1
  %neg = icmp slt i32 %0, 0
  %add = select i1 %neg, i32 %1, i32 0
  %cond = add nsw i32 %add, %0
  store volatile i32 %cond, ptr @vy, align 1
  ret void
}

define void @firq_keeps_rc() "interrupt"="firq" {
; CHECK-LABEL: firq_keeps_rc:
; CHECK:       pshs d
; CHECK-NEXT:  lda <__rc0
; CHECK-NEXT:  pshs a
; CHECK:       stb <__rc0
; CHECK:       puls a
; CHECK-NEXT:  sta <__rc0
; CHECK-NEXT:  puls d
; CHECK-NEXT:  rti
entry:
  %0 = load volatile i32, ptr @vx, align 1
  %1 = load volatile i32, ptr @vz, align 1
  %neg = icmp slt i32 %0, 0
  %add = select i1 %neg, i32 %1, i32 0
  %cond = add nsw i32 %add, %0
  store volatile i32 %cond, ptr @vy, align 1
  ret void
}
