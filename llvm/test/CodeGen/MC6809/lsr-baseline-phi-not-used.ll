; RUN: llc -mtriple=mc6809 -O2 -stop-after=loop-reduce < %s | FileCheck %s
;
; strverscmp: a loop comparing two strings byte by byte, then a loop over
; the digits after them. The strength reducer works on the second loop
; first, and expands its start addresses, `l0 + i` and `r0 + i` where the
; first loop stopped, as two pointer phis stepped in the first loop. On the
; first loop it then rates the baseline as if its loads went through those
; phis (each a phi plus a constant, at no cost), while the loads still add
; l0 and r0 to i. That baseline counts two adds fewer than the loop does,
; and a solution was dropped for it, leaving three recurrences and the two
; adds. The solution is kept: the loads go through the phis.
;
; CHECK-LABEL: define {{.*}} @strverscmp(
; CHECK:       for.cond:
; CHECK:         [[R:%lsr.iv[0-9]*]] = phi ptr {{.*}} [ %r0, %entry ]
; CHECK:         [[L:%lsr.iv[0-9]*]] = phi ptr
; CHECK:         [[LM1:%.*]] = getelementptr i8, ptr [[L]], i16 -1
; CHECK-NEXT:    load i8, ptr [[LM1]]
; CHECK-NEXT:    load i8, ptr [[R]]
; CHECK-NOT:     getelementptr inbounds nuw i8, ptr %l0, i16 %i.0
; CHECK:       for.inc:

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

; Function Attrs: minsize nofree norecurse nosync nounwind optsize memory(argmem: read)
define dso_local range(i16 -255, 256) i16 @strverscmp(ptr nofree noundef readonly captures(none) %l0, ptr nofree noundef readonly captures(none) %r0) local_unnamed_addr #0 {
entry:
  br label %for.cond

for.cond:                                         ; preds = %for.inc, %entry
  %i.0 = phi i16 [ 0, %entry ], [ %inc, %for.inc ]
  %dp.0 = phi i16 [ 0, %entry ], [ %dp.2, %for.inc ]
  %z.0 = phi i16 [ 1, %entry ], [ %z.2, %for.inc ]
  %arrayidx = getelementptr inbounds nuw i8, ptr %l0, i16 %i.0
  %0 = load i8, ptr %arrayidx, align 1
  %arrayidx1 = getelementptr inbounds nuw i8, ptr %r0, i16 %i.0
  %1 = load i8, ptr %arrayidx1, align 1
  %cmp = icmp eq i8 %0, %1
  br i1 %cmp, label %for.body, label %for.end

for.body:                                         ; preds = %for.cond
  %tobool.not.not = icmp eq i8 %0, 0
  br i1 %tobool.not.not, label %cleanup77, label %if.end

if.end:                                           ; preds = %for.body
  %2 = add i8 %0, -58
  %or.cond151 = icmp ult i8 %2, -10
  br i1 %or.cond151, label %if.then7, label %if.else

if.then7:                                         ; preds = %if.end
  %add = add i16 %i.0, 1
  br label %for.inc

if.else:                                          ; preds = %if.end
  %cmp8.not = icmp eq i8 %0, 48
  br i1 %cmp8.not, label %for.inc, label %if.then10

if.then10:                                        ; preds = %if.else
  br label %for.inc

for.inc:                                          ; preds = %if.then10, %if.else, %if.then7
  %dp.2 = phi i16 [ %add, %if.then7 ], [ %dp.0, %if.then10 ], [ %dp.0, %if.else ]
  %z.2 = phi i16 [ 1, %if.then7 ], [ 0, %if.then10 ], [ %z.0, %if.else ]
  %inc = add i16 %i.0, 1
  br label %for.cond

for.end:                                          ; preds = %for.cond
  %conv.le = zext i8 %0 to i16
  %arrayidx13 = getelementptr inbounds nuw i8, ptr %l0, i16 %dp.0
  %3 = load i8, ptr %arrayidx13, align 1
  %4 = add i8 %3, -49
  %cmp15 = icmp ult i8 %4, 9
  br i1 %cmp15, label %land.lhs.true, label %if.else44

land.lhs.true:                                    ; preds = %for.end
  %arrayidx17 = getelementptr inbounds nuw i8, ptr %r0, i16 %dp.0
  %5 = load i8, ptr %arrayidx17, align 1
  %6 = add i8 %5, -49
  %cmp20 = icmp ult i8 %6, 9
  br i1 %cmp20, label %for.cond23, label %if.else44

for.cond23:                                       ; preds = %for.inc35, %land.lhs.true
  %7 = phi i8 [ %.pre, %for.inc35 ], [ %0, %land.lhs.true ]
  %j.0 = phi i16 [ %inc36, %for.inc35 ], [ %i.0, %land.lhs.true ]
  %8 = add i8 %7, -58
  %or.cond152 = icmp ult i8 %8, -10
  %arrayidx38 = getelementptr inbounds nuw i8, ptr %r0, i16 %j.0
  %9 = load i8, ptr %arrayidx38, align 1
  %10 = add i8 %9, -58
  %or.cond154 = icmp ult i8 %10, -10
  br i1 %or.cond152, label %for.end37, label %for.body28

for.body28:                                       ; preds = %for.cond23
  br i1 %or.cond154, label %cleanup77, label %for.inc35

for.inc35:                                        ; preds = %for.body28
  %inc36 = add i16 %j.0, 1
  %arrayidx24.phi.trans.insert = getelementptr inbounds nuw i8, ptr %l0, i16 %inc36
  %.pre = load i8, ptr %arrayidx24.phi.trans.insert, align 1
  br label %for.cond23

for.end37:                                        ; preds = %for.cond23
  br i1 %or.cond154, label %if.end71, label %cleanup77

if.else44:                                        ; preds = %land.lhs.true, %for.end
  %tobool45.not = icmp ne i16 %z.0, 0
  %cmp47 = icmp ult i16 %dp.0, %i.0
  %or.cond = select i1 %tobool45.not, i1 %cmp47, i1 false
  br i1 %or.cond, label %land.lhs.true49, label %if.end71

land.lhs.true49:                                  ; preds = %if.else44
  %11 = add i8 %0, -58
  %or.cond155 = icmp ult i8 %11, -10
  %12 = add i8 %1, -58
  %or.cond156 = icmp ult i8 %12, -10
  %or.cond157 = and i1 %or.cond155, %or.cond156
  br i1 %or.cond157, label %if.end71, label %if.then58

if.then58:                                        ; preds = %land.lhs.true49
  %sub61 = add i8 %0, -48
  %conv63 = zext i8 %sub61 to i16
  %sub66 = add i8 %1, -48
  %conv68 = zext i8 %sub66 to i16
  %sub69 = sub nsw i16 %conv63, %conv68
  br label %cleanup77

if.end71:                                         ; preds = %land.lhs.true49, %if.else44, %for.end37
  %conv75 = zext i8 %1 to i16
  %sub76 = sub nsw i16 %conv.le, %conv75
  br label %cleanup77

cleanup77:                                        ; preds = %if.end71, %if.then58, %for.end37, %for.body28, %for.body
  %retval.2 = phi i16 [ 1, %for.body28 ], [ -1, %for.end37 ], [ %sub69, %if.then58 ], [ %sub76, %if.end71 ], [ 0, %for.body ]
  ret i16 %retval.2
}

attributes #0 = { minsize nofree norecurse nosync nounwind optsize memory(argmem: read) "no-builtin-copysignl" "no-trapping-math"="true" "stack-protector-buffer-size"="8" }
