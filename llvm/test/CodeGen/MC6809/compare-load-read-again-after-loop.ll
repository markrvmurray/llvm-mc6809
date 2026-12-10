; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=H6309
;
; A loop that compares two blocks of memory a byte at a time and, where
; they differ, returns the difference of the two bytes. The second byte is
; read by the compare itself and read again, once, after the loop; it was
; loaded into A and compared through the stack every pass
; (`lda ,u+ ; pshs a ; cmpb ,s+`), since the 6809 cannot compare A with B.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; CHECK-LABEL: mc:
; CHECK:       .LBB0_2:
; CHECK-NEXT:  ldb ,x+
; CHECK-NEXT:  cmpb ,u+
; CHECK-NEXT:  bne .LBB0_5
; CHECK-NEXT:  leay -1,y
; CHECK-NEXT:  bne .LBB0_2
; CHECK:       .LBB0_5:
; CHECK-NEXT:  subb -1,u
;
; H6309-LABEL: mc:
; H6309:       .LBB0_2:
; H6309-NEXT:  ldb ,x+
; H6309-NEXT:  cmpb ,u+
; H6309-NEXT:  bne .LBB0_5
; H6309-NEXT:  addw #-1
; H6309-NEXT:  bne .LBB0_2
; H6309:       .LBB0_5:
; H6309-NEXT:  subb -1,u
define i16 @mc(ptr %m1, ptr %m2, i16 %n) {
entry:
  %tobool.not13 = icmp eq i16 %n, 0
  br i1 %tobool.not13, label %cleanup, label %while.body

while.body:
  %dec16.in = phi i16 [ %dec16, %if.end ], [ %n, %entry ]
  %s2.015 = phi ptr [ %incdec.ptr5, %if.end ], [ %m2, %entry ]
  %s1.014 = phi ptr [ %incdec.ptr, %if.end ], [ %m1, %entry ]
  %0 = load i8, ptr %s1.014, align 1
  %1 = load i8, ptr %s2.015, align 1
  %cmp.not = icmp eq i8 %0, %1
  br i1 %cmp.not, label %if.end, label %if.then

if.then:
  %conv1 = zext i8 %1 to i16
  %conv = zext i8 %0 to i16
  %sub = sub nsw i16 %conv, %conv1
  br label %cleanup

if.end:
  %dec16 = add i16 %dec16.in, -1
  %incdec.ptr = getelementptr inbounds nuw i8, ptr %s1.014, i16 1
  %incdec.ptr5 = getelementptr inbounds nuw i8, ptr %s2.015, i16 1
  %tobool.not = icmp eq i16 %dec16, 0
  br i1 %tobool.not, label %cleanup, label %while.body

cleanup:
  %retval.0 = phi i16 [ %sub, %if.then ], [ 0, %entry ], [ 0, %if.end ]
  ret i16 %retval.0
}

; A volatile byte is read once a pass and never again: it stays loaded.
;
; CHECK-LABEL: mc_volatile:
; CHECK:       lda ,u
; CHECK-NEXT:  pshs a
; CHECK-NEXT:  cmpb ,s+
; CHECK-NOT:   {{(ld|cmp|sub)[ab] .*,u$}}
; CHECK:       .Lfunc_end1:
define i16 @mc_volatile(ptr %m1, ptr %m2, i16 %n) {
entry:
  %tobool.not13 = icmp eq i16 %n, 0
  br i1 %tobool.not13, label %cleanup, label %while.body

while.body:
  %dec16.in = phi i16 [ %dec16, %if.end ], [ %n, %entry ]
  %s2.015 = phi ptr [ %incdec.ptr5, %if.end ], [ %m2, %entry ]
  %s1.014 = phi ptr [ %incdec.ptr, %if.end ], [ %m1, %entry ]
  %0 = load i8, ptr %s1.014, align 1
  %1 = load volatile i8, ptr %s2.015, align 1
  %cmp.not = icmp eq i8 %0, %1
  br i1 %cmp.not, label %if.end, label %if.then

if.then:
  %conv1 = zext i8 %1 to i16
  %conv = zext i8 %0 to i16
  %sub = sub nsw i16 %conv, %conv1
  br label %cleanup

if.end:
  %dec16 = add i16 %dec16.in, -1
  %incdec.ptr = getelementptr inbounds nuw i8, ptr %s1.014, i16 1
  %incdec.ptr5 = getelementptr inbounds nuw i8, ptr %s2.015, i16 1
  %tobool.not = icmp eq i16 %dec16, 0
  br i1 %tobool.not, label %cleanup, label %while.body

cleanup:
  %retval.0 = phi i16 [ %sub, %if.then ], [ 0, %entry ], [ 0, %if.end ]
  ret i16 %retval.0
}

; The byte is wanted again further on, past a branch in the block after the
; loop: it is still read again once, at the top of that block, since every
; later reader is reached through it.
;
; CHECK-LABEL: mc_later:
; CHECK:       .LBB2_2:
; CHECK-NEXT:  ldb ,x+
; CHECK-NEXT:  cmpb ,u+
; CHECK-NEXT:  bne .LBB2_4
; CHECK-NEXT:  leay -1,y
; CHECK-NEXT:  bne .LBB2_2
; CHECK:       .LBB2_4:
; CHECK-NEXT:  lda -1,u
; CHECK:       stb seen
; CHECK:       .Lfunc_end2:

@seen = global i8 0

define i16 @mc_later(ptr %m1, ptr %m2, i16 %n) {
entry:
  %tobool.not13 = icmp eq i16 %n, 0
  br i1 %tobool.not13, label %cleanup, label %while.body

while.body:
  %dec16.in = phi i16 [ %dec16, %if.end ], [ %n, %entry ]
  %s2.015 = phi ptr [ %incdec.ptr5, %if.end ], [ %m2, %entry ]
  %s1.014 = phi ptr [ %incdec.ptr, %if.end ], [ %m1, %entry ]
  %0 = load i8, ptr %s1.014, align 1
  %1 = load i8, ptr %s2.015, align 1
  %cmp.not = icmp eq i8 %0, %1
  br i1 %cmp.not, label %if.end, label %if.then

if.then:
  %upper = icmp ugt i8 %0, 96
  br i1 %upper, label %note, label %differ

note:
  store i8 %0, ptr @seen, align 1
  br label %differ

differ:
  %conv1 = zext i8 %1 to i16
  %conv = zext i8 %0 to i16
  %sub = sub nsw i16 %conv, %conv1
  br label %cleanup

if.end:
  %dec16 = add i16 %dec16.in, -1
  %incdec.ptr = getelementptr inbounds nuw i8, ptr %s1.014, i16 1
  %incdec.ptr5 = getelementptr inbounds nuw i8, ptr %s2.015, i16 1
  %tobool.not = icmp eq i16 %dec16, 0
  br i1 %tobool.not, label %cleanup, label %while.body

cleanup:
  %retval.0 = phi i16 [ %sub, %differ ], [ 0, %entry ], [ 0, %if.end ]
  ret i16 %retval.0
}
