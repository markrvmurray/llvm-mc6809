; RUN: opt -mtriple=mc6809 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefix=WIDTH
; RUN: opt -mtriple=mc6809 -mcpu=hd6309 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefix=WIDTH
; RUN: opt -mtriple=mc6809 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output -mc6809-inline-cost-by-width=false %s 2>&1 | FileCheck %s --check-prefix=FLAT
; REQUIRES: mc6809-registered-target

; The body of a function is charged by the 16-bit words it works on, so the
; call that inlining removes has to be credited the same way: a double is
; passed as four words, not as one instruction. A test of a double's bits
; (two masks and two compares of a long long) costs less inline than the
; four words pushed to call it, and inlining it lets a test of a constant
; fold away altogether.
;
; The same count is charged for a call that stays in the inlined body: a
; function of one word that passes five long longs on would put twenty
; words of argument at each of its callers, where calling it puts one.

; WIDTH-DAG: 'is_subnormal' inlined into 'a' with (cost=35, threshold=50)
; WIDTH-DAG: 'is_subnormal' inlined into 'b' with (cost=35, threshold=50)
; WIDTH-DAG: 'widen_and_pass' not inlined into 'a' because too costly to inline (cost=95, threshold=75)
; WIDTH-DAG: 'widen_and_pass' not inlined into 'b' because too costly to inline (cost=95, threshold=75)

; FLAT-DAG: 'is_subnormal' inlined into 'a'
; FLAT-DAG: 'is_subnormal' inlined into 'b'
; FLAT-DAG: 'widen_and_pass' inlined into 'a'
; FLAT-DAG: 'widen_and_pass' inlined into 'b'

declare void @five_long_longs(i64, i64, i64, i64, i64)

define i16 @a(double %d, i16 %w) optsize {
entry:
  %s = call i16 @is_subnormal(double %d)
  call void @widen_and_pass(i16 %w)
  ret i16 %s
}

define i16 @b(double %d, i16 %w) optsize {
entry:
  %n = fneg double %d
  %s = call i16 @is_subnormal(double %n)
  %v = xor i16 %w, 1
  call void @widen_and_pass(i16 %v)
  ret i16 %s
}

define i16 @is_subnormal(double %x) optsize {
entry:
  %bits = bitcast double %x to i64
  %exponent = and i64 %bits, 9218868437227405312
  %no_exponent = icmp eq i64 %exponent, 0
  br i1 %no_exponent, label %fraction, label %done

fraction:
  %mantissa = and i64 %bits, 4503599627370495
  %some = icmp ne i64 %mantissa, 0
  %ext = zext i1 %some to i16
  br label %done

done:
  %r = phi i16 [ 0, %entry ], [ %ext, %fraction ]
  ret i16 %r
}

define void @widen_and_pass(i16 %x) optsize {
entry:
  %wide = zext i16 %x to i64
  call void @five_long_longs(i64 %wide, i64 %wide, i64 %wide, i64 %wide, i64 %wide)
  ret void
}
