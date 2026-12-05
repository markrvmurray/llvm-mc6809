; RUN: opt < %s -passes=instcombine -S | FileCheck %s

; An arithmetic shift that leaves only copies of the sign bit is the full
; shift. The difference of two zero-extended bytes lies in (-256, 256), so
; in i16 it has eight sign bits, and shifting it right by eight leaves the
; borrow: -1 if a < b, else 0.

define i16 @borrow(i8 %a, i8 %b) {
; CHECK-LABEL: @borrow(
; CHECK-NEXT:    [[TMP1:%.*]] = icmp ult i8 [[A:%.*]], [[B:%.*]]
; CHECK-NEXT:    [[R:%.*]] = sext i1 [[TMP1]] to i16
; CHECK-NEXT:    ret i16 [[R]]
;
  %za = zext i8 %a to i16
  %zb = zext i8 %b to i16
  %d = sub i16 %za, %zb
  %r = ashr i16 %d, 8
  ret i16 %r
}

; The longer shift drops bits that an exact shift by eight would keep, so
; it is not exact. (The difference has another use, so it stays a shift.)
declare void @use(i16)

define i16 @borrow_exact(i8 %a, i8 %b) {
; CHECK-LABEL: @borrow_exact(
; CHECK:         [[R:%.*]] = ashr i16 [[D:%.*]], 15
; CHECK-NEXT:    ret i16 [[R]]
;
  %za = zext i8 %a to i16
  %zb = zext i8 %b to i16
  %d = sub i16 %za, %zb
  call void @use(i16 %d)
  %r = ashr exact i16 %d, 8
  ret i16 %r
}

; Seven leaves a bit that is not the sign.
define i16 @short_shift(i8 %a, i8 %b) {
; CHECK-LABEL: @short_shift(
; CHECK-NEXT:    [[ZA:%.*]] = zext i8 [[A:%.*]] to i16
; CHECK-NEXT:    [[ZB:%.*]] = zext i8 [[B:%.*]] to i16
; CHECK-NEXT:    [[D:%.*]] = sub nsw i16 [[ZA]], [[ZB]]
; CHECK-NEXT:    [[R:%.*]] = ashr i16 [[D]], 7
; CHECK-NEXT:    ret i16 [[R]]
;
  %za = zext i8 %a to i16
  %zb = zext i8 %b to i16
  %d = sub i16 %za, %zb
  %r = ashr i16 %d, 7
  ret i16 %r
}

; A sign-extended byte may be negative: the difference lies in
; (-384, 384), with seven sign bits.
define i16 @signed_operand(i8 %a, i8 %b) {
; CHECK-LABEL: @signed_operand(
; CHECK-NEXT:    [[SA:%.*]] = sext i8 [[A:%.*]] to i16
; CHECK-NEXT:    [[ZB:%.*]] = zext i8 [[B:%.*]] to i16
; CHECK-NEXT:    [[D:%.*]] = sub nsw i16 [[SA]], [[ZB]]
; CHECK-NEXT:    [[R:%.*]] = ashr i16 [[D]], 8
; CHECK-NEXT:    ret i16 [[R]]
;
  %sa = sext i8 %a to i16
  %zb = zext i8 %b to i16
  %d = sub i16 %sa, %zb
  %r = ashr i16 %d, 8
  ret i16 %r
}
