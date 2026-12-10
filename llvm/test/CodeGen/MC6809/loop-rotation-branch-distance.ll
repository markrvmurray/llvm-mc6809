; RUN: llc -mtriple=mc6809 -relocation-model=pic -force-precise-rotation-cost -jump-inst-cost=6 -force-loop-cold-block < %s | FileCheck %s
;
; Block placement weighs each way of rotating a loop's blocks by the jumps
; and fall-throughs it gains and loses, and a branch here costs more when its
; target is out of the reach of an 8-bit offset. This loop is
;
;   for (wc = 1;; wc++) {
;     r = put(&in[count], wc);
;     if (r <= 0) { if (wc != LAST) continue; } else count += r;
;     if (sizeof(in) - count <= 5 || wc == LAST) {
;       ... six calls, more than 127 bytes ...
;       if (wc == LAST) break;
;       count = 0;
;     }
;   }
;
; with the options the clang driver passes. Counting jumps alone, the rotation
; that puts the six calls between the test of `r` and the rest of the loop
; looked the cheapest: it turns one jump into a fall-through, and leaves the
; loop's head, its `continue` and its step each a long branch away from the
; next (`lbsr put ; cmpx #1 ; bge ; lbra`). With the distance counted the
; short blocks stay together, the step first, and the calls come last.

; CHECK-LABEL: walk:
; The step, at the top of the loop.
; CHECK:       addd #1
; The head falls into from it, and reaches the `continue` test with a short
; branch.
; CHECK:       lbsr put
; CHECK-NEXT:  cmpx #1
; CHECK-NEXT:  blt [[CONT:\.LBB0_[0-9]+]]
; CHECK-NOT:   lbsr conv
; CHECK:       [[CONT]]:
; The calls come after all of that.
; CHECK:       lbsr conv
; CHECK-NOT:   lbsr put

@in = external global [64 x i8], align 1

; Function Attrs: nounwind
define i16 @walk(ptr %cd) {
entry:
  %ip = alloca ptr, align 1
  %left = alloca i16, align 1
  br label %for.cond

for.cond:
  %count.0 = phi i16 [ 0, %entry ], [ %count.4.ph, %for.inc ]
  %err.0 = phi i16 [ 0, %entry ], [ %err.2.ph, %for.inc ]
  %wc.0 = phi i32 [ 1, %entry ], [ %inc, %for.inc ]
  %arrayidx = getelementptr inbounds nuw i8, ptr @in, i16 %count.0
  %call = call i16 @put(ptr %arrayidx, i32 %wc.0)
  %cmp = icmp slt i16 %call, 1
  br i1 %cmp, label %if.then, label %if.end3

if.then:
  %cmp1.not = icmp eq i32 %wc.0, 917999
  br i1 %cmp1.not, label %if.then6, label %for.inc

if.end3:
  %add = add i16 %call, %count.0
  %0 = add i16 %add, -59
  %cmp4 = icmp ult i16 %0, 6
  %cmp5 = icmp eq i32 %wc.0, 917999
  %or.cond = or i1 %cmp5, %cmp4
  br i1 %or.cond, label %if.then6, label %for.inc

if.then6:
  %cmp554 = phi i1 [ %cmp5, %if.end3 ], [ true, %if.then ]
  %count.153 = phi i16 [ %add, %if.end3 ], [ %count.0, %if.then ]
  store ptr @in, ptr %ip, align 1
  store i16 %count.153, ptr %left, align 1
  %call7 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %call8 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %call10 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %call12 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %call14 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %call16 = call i16 @conv(ptr %cd, ptr %ip, ptr %left)
  %1 = or i16 %call7, %call8
  %2 = or i16 %1, %call10
  %3 = or i16 %2, %call12
  %4 = or i16 %3, %call14
  %5 = or i16 %4, %call16
  %or17 = or i16 %5, %err.0
  br i1 %cmp554, label %cleanup26, label %for.inc

for.inc:
  %count.4.ph = phi i16 [ %count.0, %if.then ], [ %add, %if.end3 ], [ 0, %if.then6 ]
  %err.2.ph = phi i16 [ %err.0, %if.then ], [ %err.0, %if.end3 ], [ %or17, %if.then6 ]
  %inc = add nuw nsw i32 %wc.0, 1
  br label %for.cond

cleanup26:
  ret i16 %or17
}

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)

declare i16 @put(ptr, i32)

declare i16 @conv(ptr, ptr, ptr)

; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
