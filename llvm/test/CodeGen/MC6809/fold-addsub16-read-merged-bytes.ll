; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; picolibc's div. The remainder, num - q * denom, is stored and then read
; again by rem - denom and rem + denom. Each 16-bit add and subtract is
; legalized to a carry chain of bytes; the remainder's chain could not be
; folded back to one 16-bit subtract while the later chains read its bytes,
; and was done a byte at a time. Those readers now take the bytes of the
; merged word, and every chain folds.

%struct.div_t = type { i16, i16 }

; CHECK-LABEL: div:
; CHECK-NOT:   subb
; CHECK-NOT:   sbca
; CHECK:       subr w,d
; CHECK:       subd 8,s
; CHECK:       addd 8,s
define void @div(ptr sret(%struct.div_t) %agg.result, i16 %num, i16 %denom) {
entry:
  %div = sdiv i16 %num, %denom
  store i16 %div, ptr %agg.result, align 1
  %rem = srem i16 %num, %denom
  %rem1 = getelementptr inbounds nuw i8, ptr %agg.result, i16 2
  store i16 %rem, ptr %rem1, align 1
  %cmp = icmp sgt i16 %num, -1
  %cmp3 = icmp slt i16 %rem, 0
  %or.cond = and i1 %cmp, %cmp3
  br i1 %or.cond, label %if.then, label %if.else

if.then:
  %inc = add nsw i16 %div, 1
  store i16 %inc, ptr %agg.result, align 1
  %sub = sub nsw i16 %rem, %denom
  br label %if.end13.sink.split

if.else:
  %cmp6 = icmp slt i16 %num, 0
  %cmp9 = icmp sgt i16 %rem, 0
  %or.cond14 = and i1 %cmp6, %cmp9
  br i1 %or.cond14, label %if.then10, label %if.end13

if.then10:
  %dec = add nsw i16 %div, -1
  store i16 %dec, ptr %agg.result, align 1
  %add = add nsw i16 %rem, %denom
  br label %if.end13.sink.split

if.end13.sink.split:
  %add.sink = phi i16 [ %add, %if.then10 ], [ %sub, %if.then ]
  store i16 %add.sink, ptr %rem1, align 1
  br label %if.end13

if.end13:
  ret void
}
