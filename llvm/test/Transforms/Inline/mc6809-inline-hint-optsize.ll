; REQUIRES: mc6809-registered-target
; RUN: opt -mtriple=mc6809 -passes=inline -S < %s | FileCheck %s --check-prefixes=CHECK,MC6809
; RUN: opt -passes=inline -S < %s | FileCheck %s --check-prefixes=CHECK,GENERIC
;
; A callee marked inlinehint is inlined up to a much larger cost than one
; that is not (325 against 225, or against 50 in a caller built for size).
; On the 6809 a caller built for size does not give it that: the helper
; below, too big for such a caller were it unmarked, stays a call there.
; Any other caller still inlines it, and with no target the hint counts
; everywhere but in a minsize caller, as it always has.

define void @helper(ptr %p, i16 %v) inlinehint {
entry:
  %a = getelementptr i8, ptr %p, i16 2
  %b = getelementptr i8, ptr %p, i16 4
  %c = getelementptr i8, ptr %p, i16 6
  %d = getelementptr i8, ptr %p, i16 8
  %x0 = load volatile i16, ptr %p
  %y0 = add i16 %x0, %v
  store volatile i16 %y0, ptr %a
  %x1 = load volatile i16, ptr %a
  %y1 = xor i16 %x1, %v
  store volatile i16 %y1, ptr %b
  %x2 = load volatile i16, ptr %b
  %y2 = sub i16 %x2, %v
  store volatile i16 %y2, ptr %c
  %x3 = load volatile i16, ptr %c
  %y3 = or i16 %x3, %v
  store volatile i16 %y3, ptr %d
  %x4 = load volatile i16, ptr %d
  %y4 = and i16 %x4, %v
  store volatile i16 %y4, ptr %p
  %x5 = load volatile i16, ptr %p
  %y5 = add i16 %x5, %y4
  store volatile i16 %y5, ptr %a
  %x6 = load volatile i16, ptr %a
  %y6 = xor i16 %x6, %y5
  store volatile i16 %y6, ptr %b
  %x7 = load volatile i16, ptr %b
  %y7 = sub i16 %x7, %y6
  store volatile i16 %y7, ptr %c
  %x8 = load volatile i16, ptr %c
  %y8 = or i16 %x8, %y7
  store volatile i16 %y8, ptr %d
  %x9 = load volatile i16, ptr %d
  %y9 = and i16 %x9, %y8
  store volatile i16 %y9, ptr %p
  ret void
}

; An unmarked twin, to show that the helper is over the size threshold.
define void @plain_helper(ptr %p, i16 %v) {
entry:
  %a = getelementptr i8, ptr %p, i16 2
  %b = getelementptr i8, ptr %p, i16 4
  %c = getelementptr i8, ptr %p, i16 6
  %d = getelementptr i8, ptr %p, i16 8
  %x0 = load volatile i16, ptr %p
  %y0 = add i16 %x0, %v
  store volatile i16 %y0, ptr %a
  %x1 = load volatile i16, ptr %a
  %y1 = xor i16 %x1, %v
  store volatile i16 %y1, ptr %b
  %x2 = load volatile i16, ptr %b
  %y2 = sub i16 %x2, %v
  store volatile i16 %y2, ptr %c
  %x3 = load volatile i16, ptr %c
  %y3 = or i16 %x3, %v
  store volatile i16 %y3, ptr %d
  %x4 = load volatile i16, ptr %d
  %y4 = and i16 %x4, %v
  store volatile i16 %y4, ptr %p
  %x5 = load volatile i16, ptr %p
  %y5 = add i16 %x5, %y4
  store volatile i16 %y5, ptr %a
  %x6 = load volatile i16, ptr %a
  %y6 = xor i16 %x6, %y5
  store volatile i16 %y6, ptr %b
  %x7 = load volatile i16, ptr %b
  %y7 = sub i16 %x7, %y6
  store volatile i16 %y7, ptr %c
  %x8 = load volatile i16, ptr %c
  %y8 = or i16 %x8, %y7
  store volatile i16 %y8, ptr %d
  %x9 = load volatile i16, ptr %d
  %y9 = and i16 %x9, %y8
  store volatile i16 %y9, ptr %p
  ret void
}

; CHECK-LABEL: define void @for_size(
; MC6809:        call void @helper(
; MC6809-NEXT:   call void @helper(
; GENERIC-NOT:   call void @helper(
; CHECK:         call void @plain_helper(
; CHECK-NEXT:    ret void
define void @for_size(ptr %p, ptr %q, i16 %v) optsize {
entry:
  call void @helper(ptr %p, i16 %v)
  call void @helper(ptr %q, i16 %v)
  call void @plain_helper(ptr %q, i16 %v)
  ret void
}

; CHECK-LABEL: define void @for_speed(
; CHECK-NOT:     call void @helper(
; CHECK:         ret void
define void @for_speed(ptr %p, ptr %q, i16 %v) {
entry:
  call void @helper(ptr %p, i16 %v)
  call void @helper(ptr %q, i16 %v)
  ret void
}

; CHECK-LABEL: define void @for_least_size(
; CHECK:         call void @helper(
; CHECK-NEXT:    call void @helper(
; CHECK:         ret void
define void @for_least_size(ptr %p, ptr %q, i16 %v) minsize optsize {
entry:
  call void @helper(ptr %p, i16 %v)
  call void @helper(ptr %q, i16 %v)
  ret void
}
