; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; A loop keeps a value in D that the function returns in X. The copy from D
; to X is wanted only on the edge out of the loop, but PHI elimination leaves
; a copy that is a kill in the block for the coalescer to remove, and between
; the accumulator and the index registers it cannot: the copy ran on every
; pass of the arm (`puls d ; tfr d,x ; cmpd <__rs0`). The edge out of the
; loop is split and the copy goes there, here a block that already does it.
; CHECK-LABEL: gcd:
; CHECK:       puls d
; CHECK-NEXT:  cmpd <__rs0
; CHECK-NEXT:  bne
; CHECK-NEXT:  .LBB0_[[EXIT:[0-9]+]]:
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  rts

define i16 @gcd(i16 %a, i16 %b) {
entry:
  %cmp = icmp eq i16 %a, 0
  br i1 %cmp, label %return, label %if.end

if.end:                                           ; preds = %entry
  %cmp1 = icmp eq i16 %b, 0
  %cmp1619.i = icmp eq i16 %a, %b
  %or.cond = or i1 %cmp1, %cmp1619.i
  br i1 %or.cond, label %return, label %if.end.lr.ph.i

if.end.lr.ph.i:                                   ; preds = %if.end, %if.then2.i
  %b.tr.ph21.i = phi i16 [ %b.tr17.i, %if.then2.i ], [ %b, %if.end ]
  %a.tr.ph20.i = phi i16 [ %sub.i, %if.then2.i ], [ %a, %if.end ]
  br label %if.end.i

if.end.i:                                         ; preds = %if.end3.i, %if.end.lr.ph.i
  %b.tr17.i = phi i16 [ %b.tr.ph21.i, %if.end.lr.ph.i ], [ %sub4.i, %if.end3.i ]
  %cmp1.i = icmp ugt i16 %a.tr.ph20.i, %b.tr17.i
  br i1 %cmp1.i, label %if.then2.i, label %if.end3.i

if.then2.i:                                       ; preds = %if.end.i
  %sub.i = sub nuw i16 %a.tr.ph20.i, %b.tr17.i
  %cmp16.i = icmp eq i16 %sub.i, %b.tr17.i
  br i1 %cmp16.i, label %return, label %if.end.lr.ph.i

if.end3.i:                                        ; preds = %if.end.i
  %sub4.i = sub nuw i16 %b.tr17.i, %a.tr.ph20.i
  %cmp.i = icmp eq i16 %a.tr.ph20.i, %sub4.i
  br i1 %cmp.i, label %return, label %if.end.i

return:                                           ; preds = %if.then2.i, %if.end3.i, %if.end, %entry
  %retval.0 = phi i16 [ %a, %if.end ], [ %b, %entry ], [ %a.tr.ph20.i, %if.end3.i ], [ %b.tr17.i, %if.then2.i ]
  ret i16 %retval.0
}
