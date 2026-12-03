; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O0 -stop-after=instruction-select -o - %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O0 < %s | FileCheck %s --check-prefix=ASM
; RUN: llc -mtriple=mc6809 -O0 -stop-after=instruction-select -o - %s | FileCheck %s --check-prefix=MIR16

; `ldq [n,s]` reads memory twice: the pointer in its stack slot, and then the
; value through it. The instruction selector folds the load of the pointer into
; the load through it, and the folded instruction has to say that it reads the
; slot. When it carried only the memory operand of the outer load, nothing told
; the scheduler that the store of the pointer to the slot must come first, and
; it came nine instructions later: the load went through whatever the slot held
; before.

define i16 @sign32(ptr %p) {
; MIR-LABEL: name: sign32
; MIR:       Load_i32_MemIndirect %stack.{{[0-9]+}}.p.addr, 0
; MIR-SAME:  (load (p0) from %ir.p.addr
; MIR-SAME:  (load (s32) from %ir.0
;
; ASM-LABEL: sign32:
; ASM:       stx [[SLOT:[0-9]+]],s
; ASM:       ldq {{\[}}[[SLOT]],s]
entry:
  %retval = alloca i16
  %p.addr = alloca ptr
  %v = alloca i32
  store ptr %p, ptr %p.addr
  %0 = load ptr, ptr %p.addr
  %1 = load i32, ptr %0
  store i32 %1, ptr %v
  %2 = load i32, ptr %v
  %cmp = icmp slt i32 %2, 0
  br i1 %cmp, label %if.then, label %if.end

if.then:
  store i16 -1, ptr %retval
  br label %return

if.end:
  %3 = load i32, ptr %v
  %cmp1 = icmp sgt i32 %3, 0
  br i1 %cmp1, label %if.then2, label %if.end3

if.then2:
  store i16 1, ptr %retval
  br label %return

if.end3:
  store i16 0, ptr %retval
  br label %return

return:
  %4 = load i16, ptr %retval
  ret i16 %4
}

; The 16-bit form, on the 6809, and a store through the pointer.
define void @copy16(ptr %p, ptr %q) {
; MIR16-LABEL: name: copy16
; MIR16:       Load_i16_MemIndirect %stack.{{[0-9]+}}.p.addr, 0
; MIR16-SAME:  (load (p0) from %ir.p.addr
; MIR16-SAME:  (load (s16) from %ir.0
; MIR16:       Store_i16_MemIndirect {{.*}}%stack.{{[0-9]+}}.q.addr, 0
; MIR16-SAME:  (load (p0) from %ir.q.addr
; MIR16-SAME:  (store (s16) into %ir.1
entry:
  %p.addr = alloca ptr
  %q.addr = alloca ptr
  store ptr %p, ptr %p.addr
  store ptr %q, ptr %q.addr
  %0 = load ptr, ptr %p.addr
  %v = load i16, ptr %0
  %1 = load ptr, ptr %q.addr
  store i16 %v, ptr %1
  ret void
}
