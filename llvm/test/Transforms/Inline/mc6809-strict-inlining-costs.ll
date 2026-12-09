; REQUIRES: mc6809-registered-target, mos-registered-target
; RUN: opt -mtriple=mc6809 -passes='cgscc(inline)' -pass-remarks=inline \
; RUN:   -pass-remarks-missed=inline -S %s -o /dev/null 2>&1 | FileCheck %s --check-prefix=BOOST
; RUN: opt -mtriple=mos -passes='cgscc(inline)' -pass-remarks=inline \
; RUN:   -pass-remarks-missed=inline -S %s -o /dev/null 2>&1 | FileCheck %s --check-prefix=STRICT
;
; A callee that calls through a function pointer its caller passes as a
; constant. The inliner gives it a bonus for the indirect call it would make
; direct: what inlining the target would save, here 185. A target whose
; TTI asks for strict inlining costs (MOS) gets no bonus, and the call is
; charged as a call. The 6809 keeps the bonus: without it picolibc's
; test-memchr-simple is 12% slower at -Os, and nothing is smaller.
;
; BOOST:  'apply' inlined into 'caller1' with (cost=185, threshold=337)
; STRICT: 'apply' not inlined into 'caller1' because too costly to inline (cost=395, threshold=337)

define internal i16 @cmp(i16 %a, i16 %b) {
  %d = sub i16 %a, %b
  ret i16 %d
}

define internal i16 @apply(ptr %f, i16 %x, i16 %y) {
  %r = call i16 %f(i16 %x, i16 %y)
  %t0 = xor i16 %r, %y
  %t1 = or i16 %t0, %x
  %t2 = add i16 %t1, %y
  %t3 = sub i16 %t2, %x
  %t4 = and i16 %t3, %y
  %t5 = xor i16 %t4, %x
  %t6 = or i16 %t5, %y
  %t7 = add i16 %t6, %x
  %t8 = sub i16 %t7, %y
  %t9 = and i16 %t8, %x
  %t10 = xor i16 %t9, %y
  %t11 = or i16 %t10, %x
  %t12 = add i16 %t11, %y
  %t13 = sub i16 %t12, %x
  %t14 = and i16 %t13, %y
  %t15 = xor i16 %t14, %x
  %t16 = or i16 %t15, %y
  %t17 = add i16 %t16, %x
  %t18 = sub i16 %t17, %y
  %t19 = and i16 %t18, %x
  %t20 = xor i16 %t19, %y
  %t21 = or i16 %t20, %x
  %t22 = add i16 %t21, %y
  %t23 = sub i16 %t22, %x
  %t24 = and i16 %t23, %y
  %t25 = xor i16 %t24, %x
  %t26 = or i16 %t25, %y
  %t27 = add i16 %t26, %x
  %t28 = sub i16 %t27, %y
  %t29 = and i16 %t28, %x
  %t30 = xor i16 %t29, %y
  %t31 = or i16 %t30, %x
  %t32 = add i16 %t31, %y
  %t33 = sub i16 %t32, %x
  %t34 = and i16 %t33, %y
  %t35 = xor i16 %t34, %x
  %t36 = or i16 %t35, %y
  %t37 = add i16 %t36, %x
  %t38 = sub i16 %t37, %y
  %t39 = and i16 %t38, %x
  %t40 = xor i16 %t39, %y
  %t41 = or i16 %t40, %x
  %t42 = add i16 %t41, %y
  %t43 = sub i16 %t42, %x
  %t44 = and i16 %t43, %y
  %t45 = xor i16 %t44, %x
  %t46 = or i16 %t45, %y
  %t47 = add i16 %t46, %x
  %t48 = sub i16 %t47, %y
  %t49 = and i16 %t48, %x
  %t50 = xor i16 %t49, %y
  %t51 = or i16 %t50, %x
  %t52 = add i16 %t51, %y
  %t53 = sub i16 %t52, %x
  %t54 = and i16 %t53, %y
  %t55 = xor i16 %t54, %x
  %t56 = or i16 %t55, %y
  %t57 = add i16 %t56, %x
  %t58 = sub i16 %t57, %y
  %t59 = and i16 %t58, %x
  %t60 = xor i16 %t59, %y
  %t61 = or i16 %t60, %x
  %t62 = add i16 %t61, %y
  %t63 = sub i16 %t62, %x
  %t64 = and i16 %t63, %y
  %t65 = xor i16 %t64, %x
  %t66 = or i16 %t65, %y
  %t67 = add i16 %t66, %x
  %t68 = sub i16 %t67, %y
  %t69 = and i16 %t68, %x
  %t70 = xor i16 %t69, %y
  %t71 = or i16 %t70, %x
  %t72 = add i16 %t71, %y
  %t73 = sub i16 %t72, %x
  %t74 = and i16 %t73, %y
  %t75 = xor i16 %t74, %x
  %t76 = or i16 %t75, %y
  %t77 = add i16 %t76, %x
  %t78 = sub i16 %t77, %y
  %t79 = and i16 %t78, %x
  ret i16 %t79
}

define i16 @caller1(i16 %x, i16 %y) {
  %r = call i16 @apply(ptr @cmp, i16 %x, i16 %y)
  ret i16 %r
}

define i16 @caller2(i16 %x, i16 %y) {
  %r = call i16 @apply(ptr @cmp, i16 %x, i16 %y)
  ret i16 %r
}
