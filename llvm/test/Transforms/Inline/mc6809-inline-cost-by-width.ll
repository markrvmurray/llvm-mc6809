; RUN: opt -mtriple=mc6809 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefixes=WIDTH,M6809
; RUN: opt -mtriple=mc6809 -mcpu=hd6309 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output %s 2>&1 | FileCheck %s --check-prefixes=WIDTH,H6309
; RUN: opt -mtriple=mc6809 -passes='cgscc(inline)' -pass-remarks=inline -pass-remarks-missed=inline -disable-output -mc6809-inline-cost-by-width=false %s 2>&1 | FileCheck %s --check-prefix=FLAT
; REQUIRES: mc6809-registered-target

; The inliner charges a flat cost for each instruction it cannot simplify
; away. On the 6809 an operation on a long long is four 16-bit operations,
; and its shift and compare are library calls with every operand passed in
; memory. Counted a flat one each, a loop over the bits of a long long
; looked no dearer than the same loop over a short, and was copied into
; every caller of a function built for size. (The shift by one bit in this
; loop is no longer a call, but it is still charged as one: charged by its
; width, the loop came in under the threshold, and copied into three callers
; it was 520 bytes on the 6809 at -Os against 242 left as a function.) The
; loop over a short is still
; inlined, and so is a long shifted by a whole number of bytes, which is
; its bytes moved, a long long shifted by a whole number of words, and a
; long shifted right by 31, which is its sign. A long long shifted by an
; odd number of bytes is its bytes moved on the 6809; on the 6309, where
; that is larger than the call, it is the call.

; WIDTH-DAG: 'count_ones_ull' not inlined into 'a' because too costly to inline
; WIDTH-DAG: 'count_ones_ull' not inlined into 'b' because too costly to inline
; WIDTH-DAG: 'count_ones_us' inlined into 'a'
; WIDTH-DAG: 'count_ones_us' inlined into 'b'
; WIDTH-DAG: 'high_word' inlined into 'a'
; WIDTH-DAG: 'high_word' inlined into 'b'
; WIDTH-DAG: 'high_words' inlined into 'a'
; WIDTH-DAG: 'high_words' inlined into 'b'
; WIDTH-DAG: 'signs' inlined into 'a'
; WIDTH-DAG: 'signs' inlined into 'b'
; M6809-DAG: 'odd_bytes' inlined into 'a'
; M6809-DAG: 'odd_bytes' inlined into 'b'
; H6309-DAG: 'odd_bytes' not inlined into 'a' because too costly to inline
; H6309-DAG: 'odd_bytes' not inlined into 'b' because too costly to inline

; FLAT-DAG: 'count_ones_ull' inlined into 'a'
; FLAT-DAG: 'count_ones_ull' inlined into 'b'
; FLAT-DAG: 'count_ones_us' inlined into 'a'
; FLAT-DAG: 'count_ones_us' inlined into 'b'

define i16 @a(i64 %v, i16 zeroext %w, i32 %l) optsize {
entry:
  %c1 = call i16 @count_ones_ull(i64 %v)
  %c2 = call i16 @count_ones_us(i16 zeroext %w)
  %c3 = call i16 @high_word(i32 %l)
  %c4 = call i16 @high_words(i64 %v)
  %c5 = call i16 @signs(i32 %l, i32 %l)
  %c6 = call i16 @odd_bytes(i64 %v)
  %s1 = add i16 %c1, %c2
  %s2 = add i16 %s1, %c3
  %s3 = add i16 %s2, %c4
  %s4 = add i16 %s3, %c5
  %s5 = add i16 %s4, %c6
  ret i16 %s5
}

define i16 @b(i64 %v, i16 zeroext %w, i32 %l) optsize {
entry:
  %x = xor i64 %v, 1
  %c1 = call i16 @count_ones_ull(i64 %x)
  %y = xor i16 %w, 1
  %c2 = call i16 @count_ones_us(i16 zeroext %y)
  %z = xor i32 %l, 1
  %c3 = call i16 @high_word(i32 %z)
  %c4 = call i16 @high_words(i64 %x)
  %c5 = call i16 @signs(i32 %z, i32 %l)
  %c6 = call i16 @odd_bytes(i64 %x)
  %s1 = add i16 %c1, %c2
  %s2 = add i16 %s1, %c3
  %s3 = add i16 %s2, %c4
  %s4 = add i16 %s3, %c5
  %s5 = add i16 %s4, %c6
  ret i16 %s5
}

define internal i16 @count_ones_ull(i64 %value) optsize {
entry:
  br label %for.cond

for.cond:
  %count = phi i16 [ 0, %entry ], [ %next, %for.body ]
  %bit = phi i64 [ 1, %entry ], [ %shl, %for.body ]
  %done = icmp eq i64 %bit, 0
  br i1 %done, label %for.end, label %for.body

for.body:
  %and = and i64 %value, %bit
  %clear = icmp eq i64 %and, 0
  %inc = add nsw i16 %count, 1
  %next = select i1 %clear, i16 %count, i16 %inc
  %shl = shl i64 %bit, 1
  br label %for.cond

for.end:
  ret i16 %count
}

define internal i16 @count_ones_us(i16 zeroext %value) optsize {
entry:
  br label %for.cond

for.cond:
  %count = phi i16 [ 0, %entry ], [ %next, %for.body ]
  %bit = phi i16 [ 1, %entry ], [ %shl, %for.body ]
  %done = icmp eq i16 %bit, 0
  br i1 %done, label %for.end, label %for.body

for.body:
  %and = and i16 %value, %bit
  %clear = icmp eq i16 %and, 0
  %inc = add nsw i16 %count, 1
  %next = select i1 %clear, i16 %count, i16 %inc
  %shl = shl i16 %bit, 1
  br label %for.cond

for.end:
  ret i16 %count
}

define internal i16 @high_word(i32 %l) optsize {
entry:
  %h = lshr i32 %l, 16
  %t = trunc i32 %h to i16
  %m = and i16 %t, 255
  %s = shl i16 %m, 2
  %r = xor i16 %s, %t
  %r0 = add i16 %r, 3
  %r1 = xor i16 %r0, 4
  %r2 = or i16 %r1, 5
  %r3 = sub i16 %r2, 6
  %r4 = and i16 %r3, 7
  %r5 = add i16 %r4, 8
  %r6 = xor i16 %r5, 9
  %r7 = or i16 %r6, 10
  %r8 = sub i16 %r7, 11
  %r9 = and i16 %r8, 12
  %r10 = add i16 %r9, 13
  %r11 = xor i16 %r10, 14
  ret i16 %r11
}

define internal i16 @high_words(i64 %ll) optsize {
entry:
  %h = lshr i64 %ll, 32
  %top = lshr i64 %ll, 48
  %th = trunc i64 %h to i16
  %tt = trunc i64 %top to i16
  %r = xor i16 %th, %tt
  ret i16 %r
}

define internal i16 @signs(i32 %p, i32 %q) optsize {
entry:
  %ps = ashr i32 %p, 31
  %qs = ashr i32 %q, 31
  %pb = lshr i32 %p, 31
  %m = xor i32 %ps, %qs
  %n = xor i32 %m, %pb
  %r = trunc i32 %n to i16
  ret i16 %r
}

define internal i16 @odd_bytes(i64 %ll) optsize {
entry:
  %h = lshr i64 %ll, 8
  %top = lshr i64 %ll, 40
  %th = trunc i64 %h to i16
  %tt = trunc i64 %top to i16
  %r = xor i16 %th, %tt
  ret i16 %r
}
