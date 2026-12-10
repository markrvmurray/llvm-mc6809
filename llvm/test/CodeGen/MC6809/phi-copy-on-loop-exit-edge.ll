; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s
;
; What a loop returns depends on the way it is left: the pointer it walks
; from one way out, the end it walks to from the other. The value for each
; is copied into the result's register on that way out, in a block of its
; own, and the loop itself copies nothing. (Each of the loop's blocks ends
; in a compare-and-branch instruction, and the edges out of such a block are
; split like any others.)

define ptr @find(ptr %p, ptr %e, ptr %k) {
; CHECK-LABEL: find:
; CHECK:       [[LOOP:\.LBB0_[0-9]+]]:
; CHECK-NOT:     tfr
; CHECK:         bne [[LOOP]]
entry:
  %c0 = icmp eq ptr %p, %e
  br i1 %c0, label %out, label %loop

loop:
  %q = phi ptr [ %p, %entry ], [ %n, %next ]
  %x = load i8, ptr %q
  %y = load volatile i8, ptr %k
  %c = icmp eq i8 %x, %y
  br i1 %c, label %out, label %next

next:
  %n = getelementptr i8, ptr %q, i16 1
  %c1 = icmp eq ptr %n, %e
  br i1 %c1, label %out, label %loop

out:
  %r = phi ptr [ null, %entry ], [ %q, %loop ], [ %e, %next ]
  ret ptr %r
}
