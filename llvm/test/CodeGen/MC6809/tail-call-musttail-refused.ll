; RUN: not --crash llc -mtriple=mc6809 -O2 < %s 2>&1 | FileCheck %s
;
; A `musttail` call that cannot be made as a jump is an error, not a quiet
; ordinary call: here the block passed by value is a copy the caller makes,
; in space it pushes, which a jump cannot do.

; CHECK: musttail call cannot be made as a jump

declare i16 @gb(ptr byval([2 x i8]), i16)

define i16 @must_by_value(ptr byval([2 x i8]) %s, i16 %b) {
  %r = musttail call i16 @gb(ptr byval([2 x i8]) %s, i16 %b)
  ret i16 %r
}
