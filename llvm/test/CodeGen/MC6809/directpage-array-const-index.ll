; RUN: llc -mtriple=mc6809 -O1 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; A direct-page array reached at a run-time index and at constant indexes.
;
;   static unsigned char da[4] __directpage;
;   void g(unsigned char i, unsigned char y) { da[i & 3] = y; da[3] = da[2] + y; }
;
; The run-time index keeps the array whole, so da[2] and da[3] are elements
; at an offset, and their addresses are computed: a direct-page pointer is
; one byte, the object's place in the page. The load of da[2] has one use,
; the add, and the selector folded it into the add as a memory operand with
; that byte standing as the operand's index register. Register allocation
; then needed a byte copied into an index register, which nothing does, and
; the copy came out as a placeholder that assembled as SWI3.
;
; The load is now selected on its own, like any other at a computed
; direct-page address: the full address is formed from the page's base and
; used as the index. And a copy between registers that nothing can perform
; stops the compilation instead of assembling.

@da = internal unnamed_addr addrspace(1) global [4 x i8] zeroinitializer, align 1

define void @g(i8 zeroext %i, i8 zeroext %y) {
; CHECK-LABEL: g:
; CHECK-NOT:   swi
; CHECK:       __dp_base_addr
; CHECK-NOT:   swi
; CHECK:       {{rts|puls .*pc}}
entry:
  %0 = and i8 %i, 3
  %arrayidx = getelementptr inbounds nuw i8, ptr addrspace(1) @da, i8 %0
  store i8 %y, ptr addrspace(1) %arrayidx, align 1
  %1 = load i8, ptr addrspace(1) getelementptr inbounds nuw (i8, ptr addrspace(1) @da, i8 2), align 1
  %add = add i8 %1, %y
  store i8 %add, ptr addrspace(1) getelementptr inbounds nuw (i8, ptr addrspace(1) @da, i8 3), align 1
  ret void
}

; The same with nothing but the two constant indexes, which is the least
; that showed the fault: here the load's value already had a register class
; from the add, and selecting the load on its own must not widen it.
define void @two_constants(i8 %y) {
; CHECK-LABEL: two_constants:
; CHECK-NOT:   swi
; CHECK:       __dp_base_addr
; CHECK-NOT:   swi
; CHECK:       {{rts|puls .*pc}}
entry:
  %e = load i8, ptr addrspace(1) getelementptr inbounds ([4 x i8], ptr addrspace(1) @da, i16 0, i16 2), align 1
  %e2 = add i8 %e, %y
  store i8 %e2, ptr addrspace(1) getelementptr inbounds ([4 x i8], ptr addrspace(1) @da, i16 0, i16 3), align 1
  ret void
}
