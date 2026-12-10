; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s

; The edge from for.cond to for.end is split when the phis are eliminated.
; On the 6309 the block ends in a 32-bit compare-and-branch that clobbers Q,
; so splitting the edge drops the live ranges of Q's parts, B among them, to
; be worked out again when next asked for. B is also how %c arrives. The
; two-address pass asks for B's range on behalf of the AND (its operand comes
; from D by way of the zero extension), and the range worked out again had
; lost the value B has on entry: the copy of the argument had no definition
; and the compiler stopped with "Use not jointly dominated by defs".

declare i32 @next()

define i16 @f(i8 zeroext %c, i16 %x) {
; CHECK-LABEL: f:
; CHECK:       lbsr next
; H6309:       bhi
; H6309:       andr d,w
; CHECK:       {{rts|puls .*pc}}
entry:
  br label %for.cond

for.cond:
  %n.0 = phi i16 [ 0, %entry ], [ %inc, %if.end ]
  %call = tail call i32 @next()
  %cmp = icmp ugt i32 %call, 1114111
  br i1 %cmp, label %for.end, label %if.end

if.end:
  %inc = add nuw nsw i16 %n.0, 1
  %cmp1 = icmp eq i16 %inc, 50
  br i1 %cmp1, label %for.end, label %for.cond

for.end:
  %n.1.ph = phi i16 [ %n.0, %for.cond ], [ 50, %if.end ]
  %r.1.ph = phi i16 [ %n.0, %for.cond ], [ -1, %if.end ]
  %conv = zext i8 %c to i16
  %and = and i16 %x, %conv
  %add = add nuw i16 %n.1.ph, %and
  %add4 = add i16 %add, %r.1.ph
  ret i16 %add4
}
