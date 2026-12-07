; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,MC6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,HD6309
;
; An address is an index-register value, and with X taken it is given U,
; which the function then has to save and restore. When all that happens to
; it there is that it is handed to D for arithmetic (`tfr u,d`), it is in D
; from the start: no transfer, and no U to save.

@gp = external global ptr
@gq = external global ptr

; CHECK-LABEL: mask_into:
; CHECK-NOT:    {{pshs|tfr}}
; CHECK:        ldd gp
; MC6809-NEXT:  andb 3,s
; MC6809-NEXT:  anda 2,s
; HD6309-NEXT:  andd 2,s
; CHECK-NEXT:   std ,x
; CHECK-NEXT:   rts
define void @mask_into(ptr %a, i16 %m) {
  %p = load ptr, ptr @gp
  %i = ptrtoint ptr %p to i16
  %v = and i16 %i, %m
  store i16 %v, ptr %a
  ret void
}

; Stepped and stored back before it is handed over.
; CHECK-LABEL: stepped:
; CHECK-NOT:    {{pshs|tfr}}
; CHECK:        ldd gp
; CHECK-NEXT:   addd #1
; CHECK-NEXT:   std gp
; MC6809-NEXT:  andb 3,s
; MC6809-NEXT:  anda 2,s
; HD6309-NEXT:  andd 2,s
; CHECK-NEXT:   std ,x
; CHECK-NEXT:   rts
define void @stepped(ptr %a, i16 %m) {
  %p = load ptr, ptr @gp
  %q = getelementptr inbounds i8, ptr %p, i16 1
  store ptr %q, ptr @gp
  %i = ptrtoint ptr %q to i16
  %v = and i16 %i, %m
  store i16 %v, ptr %a
  ret void
}

; The address is wanted again after D has gone on to hold something else:
; the two are two values and stay in two registers.
; CHECK-LABEL: both_ways:
; CHECK:        ldu gp
; CHECK-NEXT:   tfr u,d
; CHECK:        std ,x
; CHECK-NEXT:   stu gq
define void @both_ways(ptr %a, i16 %m) {
  %p = load ptr, ptr @gp
  %i = ptrtoint ptr %p to i16
  %v = and i16 %i, %m
  store i16 %v, ptr %a
  store ptr %p, ptr @gq
  ret void
}

; U is used as an address on the way: D cannot be.
; CHECK-LABEL: through_field:
; CHECK:        ldu 6,u
; CHECK-NEXT:   tfr u,d
define void @through_field(ptr %a, ptr %o, i16 %m) {
  %s = getelementptr inbounds ptr, ptr %o, i16 3
  %p = load ptr, ptr %s
  %i = ptrtoint ptr %p to i16
  %v = and i16 %i, %m
  store i16 %v, ptr %a
  ret void
}
