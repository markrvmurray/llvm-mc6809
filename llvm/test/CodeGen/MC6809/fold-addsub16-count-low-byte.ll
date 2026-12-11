; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-fold-addsub16 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -stop-after=mc6809-fold-addsub16 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,HD6309
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=ASM
;
; A 16-bit addition is legalized to two byte additions, and a pass folds them
; back into one. Where the word's low byte has another reader the 6809 left
; them as bytes: the byte lives beside the word, both want D, and D was saved
; and restored around the addition.
;
; A count whose low byte is used each time round is the case where the bytes
; are the worse choice: they tie the count to D for the whole loop, and the
; byte being built up is kept in memory. As one addition the count is stepped
; in X.

define i8 @same_block(i16 %n) {
; CHECK-LABEL: name: same_block
; CHECK-NOT:   SetCarry
; CHECK:       EXTRACT_LO_i16
; CHECK-NEXT:  Add_i16_Imm %{{[0-9]+}}, 1
; CHECK-NOT:   SetCarry
;
; ASM-LABEL: same_block:
; ASM:       .LBB0_1:
; ASM:         leax 1,x
; ASM-NOT:     add
; ASM:         cmpx #1000
; ASM-NEXT:    bne .LBB0_1
entry:
  br label %for.body

for.body:
  %i = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %c = phi i8 [ 0, %entry ], [ %x, %for.body ]
  %inc = add nuw nsw i16 %i, 1
  %lo = trunc i16 %i to i8
  %x = xor i8 %c, %lo
  %done = icmp eq i16 %inc, 1000
  br i1 %done, label %out, label %for.body

out:
  ret i8 %x
}

; The byte is stored before the addition and again after it, in another
; block: it outlives the addition, and on the 6809 the bytes stay. (The 6309
; adds in W and keeps the byte in B.)
define void @other_block(ptr %p, ptr %q, i16 %n) {
; CHECK-LABEL: name: other_block
; M6809:       AddSetCarry_i8_Imm %{{[0-9]+}}, 1
; M6809:       AddSetCarryUse_i8_Imm %{{[0-9]+}}, 0
; HD6309-NOT:  SetCarry
; HD6309:      Add_i16_Imm %{{[0-9]+}}, 1
; HD6309-NOT:  SetCarry
entry:
  br label %loop

loop:
  %c = phi i16 [ 65, %entry ], [ %next, %latch ]
  %a = phi ptr [ %p, %entry ], [ %a1, %latch ]
  %b = phi ptr [ %q, %entry ], [ %b1, %latch ]
  %left = phi i16 [ %n, %entry ], [ %less, %latch ]
  %lo = trunc i16 %c to i8
  store i8 %lo, ptr %a, align 1
  %a1 = getelementptr inbounds i8, ptr %a, i16 1
  %last = icmp eq i16 %c, 90
  br i1 %last, label %latch, label %step

step:
  %inc = add nuw nsw i16 %c, 1
  br label %latch

latch:
  %next = phi i16 [ 65, %loop ], [ %inc, %step ]
  store i8 %lo, ptr %b, align 1
  %b1 = getelementptr inbounds i8, ptr %b, i16 1
  %less = add i16 %left, -1
  %done = icmp eq i16 %less, 0
  br i1 %done, label %out, label %loop

out:
  ret void
}
