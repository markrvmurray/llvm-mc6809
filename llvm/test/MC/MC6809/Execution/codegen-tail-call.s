; RUN: llc -global-isel -global-isel-abort=1 -O1 -mtriple=mc6809 \
; RUN:   %S/Inputs/codegen-tail-call.ll -o %t-raw.s 2>/dev/null
; RUN: grep 'lbra[[:space:]]*is_odd' %t-raw.s
; RUN: grep 'lbra[[:space:]]*widen' %t-raw.s
; RUN: grep 'jmp[[:space:]]*,x' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[4,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[2,s\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook\]' %t-raw.s
; RUN: grep -c 'tfr[[:space:]]*d,pc' %t-raw.s | grep -x 1
; RUN: grep 'jmp[[:space:]]*\[d,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook1\]' %t-raw.s
; RUN: not grep 'jsr' %t-raw.s
; RUN: grep 'lbra[[:space:]]*pong' %t-raw.s
; RUN: grep 'lbra[[:space:]]*bytes3' %t-raw.s
; RUN: grep 'lbra[[:space:]]*gli' %t-raw.s
; RUN: grep 'lbra[[:space:]]*__divhi3' %t-raw.s
; RUN: grep -v '\.directpage' %t-raw.s > %t-funcs.s
; RUN: %clang6809 -Oz -c -o %t-harness.o %S/Inputs/harness-tail-call.c
; RUN: echo '.include "runtime.inc"' > %t-all.s
; RUN: echo '.include "mc6809rt.s"' >> %t-all.s
; RUN: cat %t-funcs.s >> %t-all.s
; RUN: llvm-mc -triple=mc6809 -I %S/Inputs --filetype=obj -o %t.o %t-all.s
; RUN: ld.lld -T %S/Inputs/link.ld %t.o %t-harness.o -o %t.elf
; RUN: llvm-objcopy -O ihex %t.elf %t.hex
; RUN: %usim09batch --timeout=5000000 %t.hex | FileCheck %s
;
; RUN: llc -global-isel -global-isel-abort=1 -O2 -mtriple=mc6809 \
; RUN:   %S/Inputs/codegen-tail-call.ll -o %t-raw.s 2>/dev/null
; RUN: grep 'lbra[[:space:]]*is_odd' %t-raw.s
; RUN: grep 'lbra[[:space:]]*widen' %t-raw.s
; RUN: grep 'jmp[[:space:]]*,x' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[4,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[2,s\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook\]' %t-raw.s
; RUN: grep -c 'tfr[[:space:]]*d,pc' %t-raw.s | grep -x 1
; RUN: grep 'jmp[[:space:]]*\[d,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook1\]' %t-raw.s
; RUN: not grep 'jsr' %t-raw.s
; RUN: grep 'lbra[[:space:]]*pong' %t-raw.s
; RUN: grep 'lbra[[:space:]]*bytes3' %t-raw.s
; RUN: grep 'lbra[[:space:]]*gli' %t-raw.s
; RUN: grep 'lbra[[:space:]]*__divhi3' %t-raw.s
; RUN: grep -v '\.directpage' %t-raw.s > %t-funcs.s
; RUN: %clang6809 -Oz -c -o %t-harness.o %S/Inputs/harness-tail-call.c
; RUN: echo '.include "runtime.inc"' > %t-all.s
; RUN: echo '.include "mc6809rt.s"' >> %t-all.s
; RUN: cat %t-funcs.s >> %t-all.s
; RUN: llvm-mc -triple=mc6809 -I %S/Inputs --filetype=obj -o %t.o %t-all.s
; RUN: ld.lld -T %S/Inputs/link.ld %t.o %t-harness.o -o %t.elf
; RUN: llvm-objcopy -O ihex %t.elf %t.hex
; RUN: %usim09batch --timeout=5000000 %t.hex | FileCheck %s
;
; RUN: llc -global-isel -global-isel-abort=1 -O2 -mcpu=hd6309 -mtriple=mc6809 \
; RUN:   %S/Inputs/codegen-tail-call.ll -o %t-raw.s 2>/dev/null
; RUN: grep 'lbra[[:space:]]*is_odd' %t-raw.s
; RUN: grep 'lbra[[:space:]]*widen' %t-raw.s
; RUN: grep 'jmp[[:space:]]*,x' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[4,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[2,s\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook\]' %t-raw.s
; RUN: grep -c 'tfr[[:space:]]*d,pc' %t-raw.s | grep -x 1
; RUN: grep 'jmp[[:space:]]*\[d,x\]' %t-raw.s
; RUN: grep 'jmp[[:space:]]*\[hook1\]' %t-raw.s
; RUN: not grep 'jsr' %t-raw.s
; RUN: grep 'lbra[[:space:]]*pong' %t-raw.s
; RUN: grep 'lbra[[:space:]]*bytes3' %t-raw.s
; RUN: grep 'lbra[[:space:]]*gli' %t-raw.s
; RUN: grep -v '\.directpage' %t-raw.s > %t-funcs.s
; RUN: %clang6809 -Oz -c -o %t-harness.o %S/Inputs/harness-tail-call.c
; RUN: echo '.include "runtime.inc"' > %t-all.s
; RUN: echo '.include "mc6809rt.s"' >> %t-all.s
; RUN: cat %t-funcs.s >> %t-all.s
; RUN: llvm-mc -triple=mc6809 -mcpu=hd6309 -I %S/Inputs --filetype=obj -o %t.o %t-all.s
; RUN: ld.lld -T %S/Inputs/link.ld %t.o %t-harness.o -o %t.elf
; RUN: llvm-objcopy -O ihex %t.elf %t.hex
; RUN: %usim09batch --hd6309 --timeout=5000000 %t.hex | FileCheck %s
;
; REQUIRES: usim
;
; Codegen execution test: calls in tail position made as jumps. Two functions
; call each other 20,000 deep, which only fits the stack because no return
; address is pushed; a caller with a frame and a saved register jumps out of
; it; arguments on the stack are passed on where they lie; and a long result
; is written by the callee through the pointer the caller was handed. A
; divide jumps to its library routine. Calls through a pointer read their
; target in the jump, from the object in X, from the stack or from a global;
; or jump through X, or through D when X carries an argument. A table entry
; chosen at run time is read by the jump, and a handler tested in another
; block is read again by the jump, through a return shared with the test.
; Arguments on the stack that change are written over the caller's own: two
; functions calling each other 20,000 deep with two such words, which as
; calls would need 120,000 bytes of stack; bytes in each other's places; and
; a long changed while the word after it stays in X.

; CHECK: BEEF
; CHECK-NEXT: 4E20
; CHECK-NEXT: 0000
; CHECK-NEXT: 1234
; CHECK-NEXT: 060F
; CHECK-NEXT: 1235
; CHECK-NEXT: 000369E0
; CHECK-NEXT: FF72
; CHECK-NEXT: 0090
; CHECK-NEXT: EDCC
; CHECK-NEXT: FEFB
; CHECK-NEXT: 4321
; CHECK-NEXT: 0333
; CHECK-NEXT: F001
; CHECK-NEXT: 0FFF
; CHECK-NEXT: 0A00
; CHECK-NEXT: 0C22
; CHECK-NEXT: FF00
; CHECK-NEXT: 0000
; CHECK-NEXT: AA40
; CHECK-NEXT: AE3D
; CHECK-NEXT: 1754
; CHECK-NEXT: 2359
