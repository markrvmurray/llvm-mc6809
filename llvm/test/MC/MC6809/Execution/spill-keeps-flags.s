; RUN: llc -mtriple=mc6809 -start-before=greedy %S/Inputs/spill-keeps-flags.mir -o %t-raw.s 2>/dev/null
; RUN: grep -v '\.directpage' %t-raw.s > %t-funcs.s
; RUN: %clang6809 -Oz -c -I %S/Inputs -o %t-harness.o %S/Inputs/harness-spill-keeps-flags.c
; RUN: echo '.include "runtime.inc"' > %t-all.s
; RUN: echo '.include "mc6809rt.s"' >> %t-all.s
; RUN: cat %t-funcs.s >> %t-all.s
; RUN: llvm-mc -triple=mc6809 -I %S/Inputs --filetype=obj -o %t.o %t-all.s
; RUN: ld.lld -T %S/Inputs/link.ld %t.o %t-harness.o -o %t.elf
; RUN: llvm-objcopy -O ihex %t.elf %t.hex
; RUN: %usim09batch --timeout=5000000 %t.hex | FileCheck %s
;
; REQUIRES: usim
;
; A reload, or a constant loaded again, that the register allocator puts
; between a compare and the branch on it leaves the branch going the way the
; compare decided: the flags are saved round the load, with the reload's slot
; found one byte further from S. Where only the carry is taken from the
; compare the load is plain, and the carry is still the compare's.
;
; CHECK: 8007
; CHECK-NEXT: 1110
; CHECK-NEXT: 0703
