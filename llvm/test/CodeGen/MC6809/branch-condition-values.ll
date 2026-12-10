; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-branch-condition-values < %s | FileCheck %s --check-prefix=IR

; A condition a branch has tested is known on each of its edges. Returned
; from a block both edges reach, it was compared again there and its 0/1
; built from the flags. It is now the constant each way in brings.

; bool ring_put(struct ring *r, uint8_t c) {
;   uint8_t next = r->head + 1;
;   if (next == r->tail) return false;
;   r->buf[r->head] = c; r->head = next; return true; }
; IR-LABEL:    @ring_put(
; IR:          cleanup:
; IR-NEXT:     %cmp.known = phi i1 [ true, %if.end ], [ false, %entry ]
; IR-NEXT:     ret i1 %cmp.known
; CHECK-LABEL: ring_put:
; CHECK:       cmp
; CHECK:       beq
; CHECK-NOT:   cmp
; CHECK-NOT:   bne
; CHECK:       #1
define zeroext i1 @ring_put(ptr %r, i8 zeroext %c) {
entry:
  %0 = load i8, ptr %r, align 1
  %add = add i8 %0, 1
  %tail = getelementptr inbounds nuw i8, ptr %r, i16 1
  %1 = load i8, ptr %tail, align 1
  %cmp = icmp ne i8 %add, %1
  br i1 %cmp, label %if.end, label %cleanup
if.end:
  %conv = zext i8 %0 to i16
  %buf = getelementptr inbounds nuw i8, ptr %r, i16 2
  %arrayidx = getelementptr inbounds nuw i8, ptr %buf, i16 %conv
  store i8 %c, ptr %arrayidx, align 1
  store i8 %add, ptr %r, align 1
  br label %cleanup
cleanup:
  ret i1 %cmp
}

; A block both edges reach that only branches on the condition again is
; given no 0/1 value to test: nothing builds one for a branch, and the
; condition is tested a second time.
; IR-LABEL:    @twice(
; IR-NOT:      phi
; IR:          body:
; IR:          br i1 %null, label %out, label %then
; CHECK-LABEL: twice:
; CHECK:       leax ,x
; CHECK-NEXT:  beq
; CHECK-NOT:   ld{{[ab]}} #1
; CHECK:       leax ,x
; CHECK-NEXT:  beq
; CHECK-NOT:   ld{{[ab]}} #1
; CHECK:       .Lfunc_end1:
define void @twice(ptr %p, i16 %n, ptr %q) {
entry:
  %null = icmp eq ptr %p, null
  br i1 %null, label %body, label %rhs
rhs:
  %c = icmp ult i16 %n, 40
  br i1 %c, label %body, label %out
body:
  store i8 5, ptr %q, align 1
  br i1 %null, label %out, label %then
then:
  store i8 2, ptr %p, align 1
  br label %out
out:
  ret void
}
