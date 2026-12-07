; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -filetype=obj < %s | llvm-dwarfdump --debug-frame - | FileCheck %s --check-prefix=ROWS
;
; A call made as a jump leaves a function the way a return does, from a block
; that need not be the last. The frame is taken down ahead of the jump, so at
; the jump the CFA is S + 2 again with every saved register back in place;
; the block laid out after it is still inside the frame, and says so.

declare i16 @g1(i16)
declare i16 @g2(ptr, i8)
declare void @gv()

; CHECK-LABEL: mid:
; CHECK:       pshs u,y
; CHECK:       leas -5,s
; CHECK:       leas 5,s
; CHECK-NEXT:  .cfi_adjust_cfa_offset -5
; CHECK-NEXT:  puls u,y
; CHECK-NEXT:  .cfi_adjust_cfa_offset -4
; CHECK-NEXT:  .cfi_restore u
; CHECK-NEXT:  .cfi_restore y
; CHECK-NEXT:  lbra g1
; CHECK-NEXT:  .LBB0_2:
; CHECK-NEXT:  .cfi_def_cfa_offset 11
; CHECK-NEXT:  .cfi_offset y, -6
; CHECK-NEXT:  .cfi_offset u, -4
; CHECK:       puls u,y,pc

; ROWS:      CFA=SS+11: IY=[CFA-6], SU=[CFA-4], PC=[CFA-2]
; ROWS-NEXT: CFA=SS+6: IY=[CFA-6], SU=[CFA-4], PC=[CFA-2]
; ROWS-NEXT: CFA=SS+2: PC=[CFA-2]
; ROWS-NEXT: CFA=SS+11: IY=[CFA-6], SU=[CFA-4], PC=[CFA-2]
define i16 @mid(i16 %x, ptr %p) uwtable {
entry:
  %buf = alloca [5 x i8]
  %c = call i16 @g2(ptr %buf, i8 0)
  call void @gv()
  %z = icmp eq i16 %c, 0
  br i1 %z, label %tail, label %other, !prof !0
tail:
  %r = tail call i16 @g1(i16 %x)
  ret i16 %r
other:
  store i16 %x, ptr %p
  %q = call i16 @g2(ptr %p, i8 1)
  %s = add i16 %q, %x
  ret i16 %s
}

!0 = !{!"branch_weights", i32 2000, i32 1}
