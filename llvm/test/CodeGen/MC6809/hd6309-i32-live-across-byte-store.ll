; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; A 32-bit value is live in Q across the store of its low byte, which needs A
; or B, and both are part of Q.  The allocator may evict a range to make room
; for another when the evicted one can be reassigned to some other register.
; It took B's occupant to be movable to A while giving Q to the 32-bit value,
; though A is part of Q too; the byte, too short a range to spill, was then
; left with no register and allocation failed ("ran out of registers").  The
; loop is that of a wide-to-narrow string conversion with no multibyte support.

; CHECK-LABEL: narrow:
; CHECK:       ldq
; CHECK:       stb
; CHECK:       {{rts|puls .*pc}}

@err = external global i16

define i16 @narrow(ptr %s, ptr %pwcs, i16 %n) {
entry:
  %tobool.not = icmp eq ptr %s, null
  %cmp26 = icmp ne i16 %n, 0
  %or.cond27 = or i1 %tobool.not, %cmp26
  br i1 %or.cond27, label %while.body, label %cleanup10

while.body:
  %lsr.iv = phi ptr [ %pwcs, %entry ], [ %scevgep, %cleanup ]
  %count.028 = phi i16 [ 0, %entry ], [ %inc, %cleanup ]
  %0 = load i32, ptr %lsr.iv, align 1
  %cmp1 = icmp ugt i32 %0, 255
  br i1 %cmp1, label %cleanup.thread, label %if.end

cleanup.thread:
  store i16 84, ptr @err, align 1
  br label %cleanup10

if.end:
  %1 = icmp eq ptr %s, null
  br i1 %1, label %if.end5, label %if.then3

if.then3:
  %conv = trunc nuw i32 %0 to i8
  %arrayidx4 = getelementptr i8, ptr %s, i16 %count.028
  store i8 %conv, ptr %arrayidx4, align 1
  br label %if.end5

if.end5:
  %cmp6 = icmp eq i32 %0, 0
  br i1 %cmp6, label %cleanup10, label %cleanup

cleanup:
  %2 = icmp eq ptr %s, null
  %inc = add i16 %count.028, 1
  %cmp = icmp ult i16 %inc, %n
  %or.cond = or i1 %2, %cmp
  %scevgep = getelementptr i8, ptr %lsr.iv, i16 4
  br i1 %or.cond, label %while.body, label %cleanup10

cleanup10:
  %retval.2 = phi i16 [ -1, %cleanup.thread ], [ 0, %entry ], [ %inc, %cleanup ], [ %count.028, %if.end5 ]
  ret i16 %retval.2
}
