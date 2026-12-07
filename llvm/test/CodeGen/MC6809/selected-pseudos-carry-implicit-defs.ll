; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -stop-after=instruction-select %s -o - | FileCheck %s --check-prefixes=CHECK,ABS
; RUN: llc -mtriple=mc6809 -O2 -relocation-model=pic -verify-machineinstrs -stop-after=instruction-select %s -o - | FileCheck %s --check-prefixes=CHECK,PIC
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs -stop-after=instruction-select %s -o - | FileCheck %s --check-prefixes=CHECK,OS9

; Instructions the selector turns into target pseudos in place carry the
; condition-code defs their descriptions declare: ldx/stx/leax and andb set
; flags, and without the defs liveness would carry the flags across them.
; Nothing reads those flags yet, so the defs are dead, as the imported
; patterns make them; a live one would stop the allocator rematerialising
; the instruction (an OS-9 data address spilled instead of recomputed).
; The machine verifier checks every declared implicit operand is present.

@g = global ptr null

; CHECK-LABEL: name: load_ptr
; CHECK:       Load_iPtr_Mem %{{[0-9]+}}, 0, implicit-def dead $nz, implicit-def dead $v
define ptr @load_ptr(ptr %p) {
  %v = load ptr, ptr %p
  ret ptr %v
}

; CHECK-LABEL: name: store_ptr
; CHECK:       Store_iPtr_Mem %{{[0-9]+}}, %{{[0-9]+}}, 0, implicit-def dead $nz, implicit-def dead $v
define void @store_ptr(ptr %p, ptr %v) {
  store ptr %v, ptr %p
  ret void
}

; CHECK-LABEL: name: addr_of_global
; ABS:         Load_iPtr_Imm @g, implicit-def dead $nz, implicit-def dead $v
; PIC:         Lea_iPtr_Sym @g, implicit-def dead $z
; OS9:         Lea_iPtr_OS9Sym target-flags(os9-bss) @g, implicit-def dead $z
define ptr @addr_of_global() {
  ret ptr @g
}

; CHECK-LABEL: name: mask
; CHECK:       AND_i8_Imm %{{[0-9]+}}, 15, implicit-def {{(dead )?}}$nz, implicit-def {{(dead )?}}$v
define i8 @mask(i8 %x) {
  %r = and i8 %x, 15
  ret i8 %r
}
