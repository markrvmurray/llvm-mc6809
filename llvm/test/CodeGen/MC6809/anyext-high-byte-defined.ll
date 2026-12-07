; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs < %s | FileCheck %s
;
; An 8-bit count of trailing zeros widens the byte with its high half left
; as it was, then sets bit 8 (`ora #1`) as a stop for the 16-bit count. The
; any-extend emits no code for the high byte, but must still say it defines
; it: otherwise the OR reads A where nothing defined it, and the verifier
; (and any pass trusting liveness) sees a read of a dead register.

; CHECK-LABEL: cttz8:
; CHECK:       ora #1
; CHECK-NEXT:  tfr d,x
; CHECK-NEXT:  lbsr __ctzhi2
define i8 @cttz8(i8 %v) {
  %c = call i8 @llvm.cttz.i8(i8 %v, i1 false)
  ret i8 %c
}
declare i8 @llvm.cttz.i8(i8, i1)
