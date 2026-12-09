; RUN: opt -mtriple=mc6809 -mcpu=mc6809 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefixes=CHECK,M6809
; RUN: opt -mtriple=mc6809 -mcpu=hd6309 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefixes=CHECK,H6309
; REQUIRES: mc6809-registered-target

; On the 6309 two longs are compared by a call to __cmpsi2 or __ucmpsi2, and
; the inliner charges the compare as a call. A long compared with a constant
; is not a call there: it is subtracted in Q, or its bytes are ORed together
; for a test against zero. Charged as a call all the same, a test of a
; float's bits (two masks, two compares with zero) cost more than the
; threshold at -Os on the 6309 and was left out of line, where the 6809
; inlined it.

; CHECK-DAG: 'float_is_subnormal' inlined into 'a'
; CHECK-DAG: 'float_is_subnormal' inlined into 'b'

; Three compares of longs with each other are three calls on the 6309 and
; six word compares on the 6809.
; M6809-DAG: 'in_range' inlined into 'a'
; M6809-DAG: 'in_range' inlined into 'b'
; H6309-DAG: 'in_range' not inlined into 'a' because too costly to inline
; H6309-DAG: 'in_range' not inlined into 'b' because too costly to inline

define i16 @a(i32 %bits, i32 %lo, i32 %hi) optsize {
entry:
  %s = call i16 @float_is_subnormal(i32 %bits)
  %r = call i16 @in_range(i32 %bits, i32 %lo, i32 %hi)
  %t = add i16 %s, %r
  ret i16 %t
}

define i16 @b(i32 %bits, i32 %lo, i32 %hi) optsize {
entry:
  %x = xor i32 %bits, 1
  %s = call i16 @float_is_subnormal(i32 %x)
  %r = call i16 @in_range(i32 %x, i32 %lo, i32 %hi)
  %t = add i16 %s, %r
  ret i16 %t
}

define i16 @float_is_subnormal(i32 %u) optsize {
entry:
  %exponent = and i32 %u, 2139095040
  %no_exponent = icmp eq i32 %exponent, 0
  br i1 %no_exponent, label %fraction, label %done

fraction:
  %mantissa = and i32 %u, 8388607
  %some = icmp ne i32 %mantissa, 0
  %ext = zext i1 %some to i16
  br label %done

done:
  %r = phi i16 [ 0, %entry ], [ %ext, %fraction ]
  ret i16 %r
}

define i16 @in_range(i32 %x, i32 %lo, i32 %hi) optsize {
entry:
  %above = icmp sge i32 %x, %lo
  %below = icmp sle i32 %x, %hi
  %apart = icmp ne i32 %lo, %hi
  %both = and i1 %above, %below
  %all = and i1 %both, %apart
  %r = zext i1 %all to i16
  ret i16 %r
}
