; RUN: not --crash llc -mtriple=mc6809 -O2 < %s 2>&1 | FileCheck %s
;
; A `musttail` call that cannot be made as a jump is an error, not a quiet
; ordinary call: here the second argument would have to be stored over the
; caller's own, which is never done.

; CHECK: musttail call cannot be made as a jump

declare i16 @g3(i16, i16, i16)

define i16 @must_store(i16 %a, i16 %b, i16 %c) {
  %r = musttail call i16 @g3(i16 %a, i16 %c, i16 %b)
  ret i16 %r
}
