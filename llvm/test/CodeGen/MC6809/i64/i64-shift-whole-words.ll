; RUN: llc -mtriple=mc6809 -mcpu=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H6309

; A long long shifted by a whole number of 16-bit words is its words moved.
; The C library's floating-point code takes a double apart this way: the
; high half is the value shifted right by 32, and a half goes back with a
; shift left by 32. Each was a call to __lshrdi3 or __ashldi3 with the long
; long passed in memory, so copysign made three calls to move a sign bit.

define i32 @high_half(i64 %x) {
; CHECK-LABEL: high_half:
; CHECK-NOT:     lbsr
; H6309:         ldq 2,s
; H6309-NEXT:    stq ,x
; H6309-NEXT:    rts
; M6809:         rts
  %s = lshr i64 %x, 32
  %t = trunc i64 %s to i32
  ret i32 %t
}

define i16 @top_word(i64 %x) {
; CHECK-LABEL: top_word:
; CHECK:       ; %bb.0:
; CHECK-NEXT:    ldx 2,s
; CHECK-NEXT:    rts
  %s = lshr i64 %x, 48
  %t = trunc i64 %s to i16
  ret i16 %t
}

define i64 @right_one_word(i64 %x) {
; CHECK-LABEL: right_one_word:
; CHECK-NOT:     lbsr
; CHECK:         rts
  %s = lshr i64 %x, 16
  ret i64 %s
}

define i64 @left_two_words(i64 %x) {
; CHECK-LABEL: left_two_words:
; CHECK-NOT:     lbsr
; H6309:         ldq #0
; H6309-NEXT:    stq 4,x
; H6309-NEXT:    ldq 6,s
; H6309-NEXT:    stq ,x
; H6309-NEXT:    rts
; M6809:         rts
  %s = shl i64 %x, 32
  ret i64 %s
}

; The words shifted in are copies of the sign.
define i64 @signed_right_three_words(i64 %x) {
; CHECK-LABEL: signed_right_three_words:
; CHECK-NOT:     lbsr
; CHECK:         sex
; CHECK:         rts
  %s = ashr i64 %x, 48
  ret i64 %s
}

define double @copy_sign(double %x, double %y) {
; CHECK-LABEL: copy_sign:
; CHECK-NOT:     lbsr
; CHECK:         {{rts|puls u,pc}}
  %xb = bitcast double %x to i64
  %xh = lshr i64 %xb, 32
  %xhi = trunc nuw i64 %xh to i32
  %yb = bitcast double %y to i64
  %yh = lshr i64 %yb, 32
  %yhi = trunc nuw i64 %yh to i32
  %mag = and i32 %xhi, 2147483647
  %sign = and i32 %yhi, -2147483648
  %hi = or disjoint i32 %sign, %mag
  %lo = and i64 %xb, 4294967295
  %hiw = zext i32 %hi to i64
  %his = shl nuw i64 %hiw, 32
  %r = or disjoint i64 %his, %lo
  %d = bitcast i64 %r to double
  ret double %d
}

; By an odd number of bytes it is its bytes moved, on the 6809. On the 6309
; a long's bytes come out of Q one at a time and moving them is larger than
; the call, which stays.
define i64 @right_one_byte(i64 %x) {
; CHECK-LABEL: right_one_byte:
; M6809-NOT:     lbsr
; H6309:         lbsr __lshrdi3
; CHECK:         {{rts|puls .*pc}}
  %s = lshr i64 %x, 8
  ret i64 %s
}

define i64 @left_three_bytes(i64 %x) {
; CHECK-LABEL: left_three_bytes:
; M6809-NOT:     lbsr
; H6309:         lbsr __ashldi3
; CHECK:         {{rts|puls .*pc}}
  %s = shl i64 %x, 24
  ret i64 %s
}

; The sign's fill byte is the top byte shifted right seven times.
define i64 @signed_right_five_bytes(i64 %x) {
; CHECK-LABEL: signed_right_five_bytes:
; M6809-NOT:     lbsr
; M6809:         asra
; M6809-NOT:     lbsr
; H6309:         lbsr __ashrdi3
; CHECK:         {{rts|puls .*pc}}
  %s = ashr i64 %x, 40
  ret i64 %s
}

; With those seven shifts the call is the smaller: a function built for
; size alone makes it. An unsigned shift is still its bytes moved.
define i64 @right_one_byte_smallest(i64 %x) minsize optsize {
; CHECK-LABEL: right_one_byte_smallest:
; M6809-NOT:     lbsr
; H6309:         lbsr __lshrdi3
; CHECK:         {{rts|puls .*pc}}
  %s = lshr i64 %x, 8
  ret i64 %s
}

define i64 @signed_right_one_byte_smallest(i64 %x) minsize optsize {
; CHECK-LABEL: signed_right_one_byte_smallest:
; CHECK:         lbsr __ashrdi3
  %s = ashr i64 %x, 8
  ret i64 %s
}

; A shift by anything else is still the library's.
define i64 @right_three_bits(i64 %x) {
; CHECK-LABEL: right_three_bits:
; CHECK:         lbsr __lshrdi3
  %s = lshr i64 %x, 3
  ret i64 %s
}

define i64 @left_by_a_variable(i64 %x, i16 %n) {
; CHECK-LABEL: left_by_a_variable:
; CHECK:         lbsr __ashldi3
  %w = zext i16 %n to i64
  %s = shl i64 %x, %w
  ret i64 %s
}
