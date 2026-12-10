; RUN: llc -mtriple=mc6809 -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s

; Three values go round the loop, two pointers and a count, and a fourth is
; wanted after it: the count as it was before its step. There are three
; index registers, so one value lives in the frame, and the allocator splits
; it: a copy starts a new piece of it. When the value the copy reads is the
; one in the frame, the copy is a reload.
;
; It was not made one in a function that does not recurse (which nearly
; every function is found to be): a rule taken over from the 6502 backend,
; where a non-recursive function's frame is static memory, allowed it for
; byte registers only. The value was reloaded into a register of its own and
; copied from there. This function then took two slots and stored to both
; on every pass (`stx 2,s ; sty ,s`). Where a class has one register (Q, for
; a 32-bit value on the 6309), the reload's register could be the one an
; operand reloaded for the next instruction already held, and allocation
; failed: "ran out of registers".

define i16 @count_before(ptr %a, ptr %b) {
; CHECK-LABEL: count_before:
; CHECK:         pshs u,y,d
; CHECK-NEXT:    ldy 8,s
; CHECK-NEXT:    ldu #0
; CHECK-NEXT:  .LBB0_1:
; CHECK-NEXT:    stu ,s
; CHECK-NEXT:    leau 1,u
; CHECK-NEXT:    ldb ,x+
; CHECK-NEXT:    cmpb ,y+
; CHECK-NEXT:    beq .LBB0_1
; CHECK-NEXT:    ldx ,s
; CHECK-NEXT:    leas 2,s
; CHECK-NEXT:    puls u,y,pc
entry:
  br label %loop

loop:
  %pa = phi ptr [ %a, %entry ], [ %qa, %loop ]
  %pb = phi ptr [ %b, %entry ], [ %qb, %loop ]
  %n = phi i16 [ 0, %entry ], [ %inc, %loop ]
  %inc = add i16 %n, 1
  %ca = load i8, ptr %pa, align 1
  %qa = getelementptr inbounds i8, ptr %pa, i16 1
  %cb = load i8, ptr %pb, align 1
  %qb = getelementptr inbounds i8, ptr %pb, i16 1
  %same = icmp eq i8 %ca, %cb
  br i1 %same, label %loop, label %done

done:
  ret i16 %n
}
