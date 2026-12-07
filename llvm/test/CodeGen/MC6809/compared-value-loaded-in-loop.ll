; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s
;
; A 16-bit value only ever compared, but loaded afresh on every pass beside
; its compares (qsort's partition scan). A loop's bound, set before the loop,
; is hinted to the direct page and compared there in place; this value is
; not a bound, and in the direct page it was staged through D, saved round
; it, every pass:
;   pshs d ; ldd ,y ; std <__rs0 ; puls d ; cmpd <__rs0 ; ... cmpd <__rs0
; It is compared from the register it is loaded into.
;
;   int scan(int *u, int *lo, int *x) {
;     while (u >= lo) {
;       int a = *u, b = *x;
;       if (a < b) return 1;
;       if (a > b) { u--; x++; continue; }
;       return 0;
;     }
;     return 2;
;   }
;
; CHECK-LABEL: scan:
; CHECK:       ldd ,x
; CHECK-NEXT:  ldw ,y
; CHECK-NEXT:  cmpr w,d
; CHECK-NOT:   __rs0
; CHECK:       .Lfunc_end0:

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809"

; Function Attrs: nofree norecurse nosync nounwind memory(argmem: read)
define dso_local range(i16 0, 3) i16 @scan(ptr nofree noundef readonly captures(address) %u, ptr nofree noundef readnone captures(address) %lo, ptr nofree noundef readonly captures(none) %x) local_unnamed_addr #0 {
entry:
  %cmp.not17 = icmp ult ptr %u, %lo
  br i1 %cmp.not17, label %return, label %while.body

while.body:                                       ; preds = %entry, %cleanup
  %x.addr.019 = phi ptr [ %incdec.ptr4, %cleanup ], [ %x, %entry ]
  %u.addr.018 = phi ptr [ %incdec.ptr, %cleanup ], [ %u, %entry ]
  %0 = load i16, ptr %u.addr.018, align 1
  %1 = load i16, ptr %x.addr.019, align 1
  %cmp1 = icmp slt i16 %0, %1
  br i1 %cmp1, label %return, label %if.end

if.end:                                           ; preds = %while.body
  %cmp2 = icmp sgt i16 %0, %1
  br i1 %cmp2, label %cleanup, label %return

cleanup:                                          ; preds = %if.end
  %incdec.ptr = getelementptr inbounds i8, ptr %u.addr.018, i16 -2
  %incdec.ptr4 = getelementptr inbounds nuw i8, ptr %x.addr.019, i16 2
  %cmp.not = icmp ult ptr %incdec.ptr, %lo
  br i1 %cmp.not, label %return, label %while.body

return:                                           ; preds = %cleanup, %while.body, %if.end, %entry
  %retval.2 = phi i16 [ 2, %entry ], [ 1, %while.body ], [ 0, %if.end ], [ 2, %cleanup ]
  ret i16 %retval.2
}

attributes #0 = { nofree norecurse nosync nounwind memory(argmem: read) "no-trapping-math"="true" "stack-protector-buffer-size"="8" "target-cpu"="hd6309" }


