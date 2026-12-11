; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -stop-after=instruction-select -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false -o - %s | FileCheck %s --check-prefixes=ASM,ELF,FOLD
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs -asm-verbose=false -o - %s | FileCheck %s --check-prefixes=ASM,ELF,PLAIN
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false -o - %s | FileCheck %s --check-prefixes=ASM,ELF,FOLD
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs -asm-verbose=false -o - %s | FileCheck %s --check-prefixes=ASM,OS9

; The stack protector: a function with an array among its locals keeps a copy
; of __stack_chk_guard between them and what was pushed on the way in, and
; calls __stack_chk_fail if the copy has changed when it is about to return.
;
; The guard is read twice, on the way in and again for the test, and both
; reads are volatile: neither can be taken for the other, so the value the
; copy is tested against never spends the function's body in a register or a
; frame slot.

declare void @use(ptr)
declare i16 @g1(i16)

; The copy lies just past the 8-byte buffer, at 8,s, with the pushed register
; and the return address beyond it. The copy is read into the accumulator
; and the compare reads the guard itself; at -O0 the guard is read into the
; accumulator and compared with the copy, put by.
;
; A call in tail position stays a jump, made after the test.
;
; MIR-LABEL: name: guarded
; MIR:       stackProtector: '%stack.0.StackGuardSlot'
; MIR:       [[IN:%[0-9]+]]:index16 = Load_iPtr_Sym @__stack_chk_guard, {{.*}} :: (volatile load (p0) from @__stack_chk_guard, align 1)
; MIR-NEXT:  Store_iPtr_Mem [[IN]], %stack.0.StackGuardSlot, 0,
; MIR:       [[COPY:%[0-9]+]]:acc16 = Load_i16_Mem %stack.0.StackGuardSlot, 0,
; MIR-NEXT:  [[OUT:%[0-9]+]]:acc16 = Load_i16_Sym @__stack_chk_guard, {{.*}} :: (volatile load (s16) from @__stack_chk_guard, align 1)
; MIR-NEXT:  CompareBranch_i16_Reg 6, [[OUT]], [[COPY]],
; MIR:       LongBranchSubroutine &__stack_chk_fail
; MIR:       TailJump @g1
;
; ASM-LABEL: guarded:
; ASM:         leas -{{10|12}},s
; ELF:         ldx __stack_chk_guard
; OS9:         leay mc6809_os9_data(__stack_chk_guard),u
; OS9-NEXT:    ldx ,y
; ASM-NEXT:    stx [[#SLOT:]],s
; ASM-NEXT:    leax {{[0-9]*}},s
; ASM-NEXT:    lbsr use
; ASM-NEXT:    ldd [[#SLOT]],s
; FOLD-NEXT:   cmpd __stack_chk_guard
; PLAIN-NEXT:  std <__rs0
; PLAIN-NEXT:  ldd __stack_chk_guard
; PLAIN-NEXT:  cmpd <__rs0
; OS9-NEXT:    cmpd ,y
; ASM-NEXT:    b{{ne|eq}}
; ASM-DAG:     lbra g1
; ASM-DAG:     lbsr __stack_chk_fail
define i16 @guarded(i16 %a) sspstrong {
entry:
  %buf = alloca [8 x i8], align 1
  call void @use(ptr %buf)
  %r = tail call i16 @g1(i16 %a)
  ret i16 %r
}

; Nothing to protect, nothing added.
;
; MIR-LABEL: name: bare
; MIR-NOT:   __stack_chk
; MIR:       TailJump @g1
;
; ASM-LABEL: bare:
; ASM-NEXT:    lbra g1
define i16 @bare(i16 %a) sspstrong {
entry:
  %r = tail call i16 @g1(i16 %a)
  ret i16 %r
}

; Asked for outright, with no locals at all: the copy is the whole frame.
;
; MIR-LABEL: name: always
; MIR:       Load_iPtr_Sym @__stack_chk_guard, {{.*}} :: (volatile load (p0) from @__stack_chk_guard, align 1)
; MIR:       Load_i16_Sym @__stack_chk_guard, {{.*}} :: (volatile load (s16) from @__stack_chk_guard, align 1)
; MIR-NOT:   LOAD_STACK_GUARD
;
; ASM-LABEL: always:
; ASM:         ld{{[dxyu]}} {{.*}}__stack_chk_guard
; ASM-NEXT:    st{{[dxyu]}} ,s
; FOLD:        ldd ,s
; FOLD-NEXT:   cmpd __stack_chk_guard
; PLAIN:       ldd __stack_chk_guard
; PLAIN-NEXT:  cmpd <__rs1
; OS9:         cmpd ,y
; ASM:         lbsr __stack_chk_fail
define i16 @always(i16 %a) sspreq {
entry:
  %r = add i16 %a, 1
  ret i16 %r
}

; The accumulator holds the result across the test: the copy is compared in
; an index register that is free (in W on the 6309), not through the direct
; page with D pushed and pulled round the compare.
;
; ASM-LABEL: result_in_d:
; ASM:         lbsr g8
; FOLD-NEXT:   ld[[R:[xw]]] 8,s
; FOLD-NEXT:   cmp[[R]] __stack_chk_guard
; FOLD-NEXT:   bne
; OS9-NEXT:    ldx 8,s
; OS9-NEXT:    cmpx ,y
; OS9-NEXT:    bne
; ASM:         lbsr __stack_chk_fail
declare zeroext i8 @g8()
define i16 @result_in_d() sspstrong {
entry:
  %buf = alloca [8 x i8], align 1
  call void @use(ptr %buf)
  %b = call zeroext i8 @g8()
  %r = zext i8 %b to i16
  ret i16 %r
}
