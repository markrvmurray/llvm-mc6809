; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s

; A condition a branch has tested is known on each of its edges. Returned
; from a block both edges reach, it was compared again there and its 0/1
; built from the flags. It is now the constant each way in brings.

; bool ring_put(struct ring *r, uint8_t c) {
;   uint8_t next = r->head + 1;
;   if (next == r->tail) return false;
;   r->buf[r->head] = c; r->head = next; return true; }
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
