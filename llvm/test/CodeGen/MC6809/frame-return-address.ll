; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs %s -o - | FileCheck %s --check-prefixes=CHECK,BARE
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs %s -o - | FileCheck %s --check-prefix=O0
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs %s -o - | FileCheck %s --check-prefix=NATIVE
; RUN: sed -e '/^; BARE-ONLY/,$d' %s | llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs -o - | FileCheck %s --check-prefixes=CHECK,OS9

; llvm.returnaddress(0) (__builtin_return_address) is a load of the return
; address from where the call left it: at S on entry, below the incoming
; stack arguments, and so beyond the function's frame and its saved
; registers once those are on the stack. llvm.frameaddress(0)
; (__builtin_frame_address) is the frame pointer, which taking it gives the
; function: U, or Y on OS-9. Neither was lowered before, and the compiler
; stopped with "unable to legalize instruction".

declare ptr @llvm.returnaddress(i32)
declare ptr @llvm.frameaddress.p0(i32)
declare void @use(ptr)

; No frame: the return address is at S.
; CHECK-LABEL: ra:
; CHECK:      ldx ,s
; CHECK-NEXT: rts
; O0-LABEL: ra:
; O0:      ldx ,s
; O0-NEXT: rts
define ptr @ra() {
  %r = call ptr @llvm.returnaddress(i32 0)
  ret ptr %r
}

; Eight bytes of frame lie between.
; CHECK-LABEL: ra_frame:
; CHECK:      leas -8,s
; CHECK:      lbsr use
; CHECK-NEXT: ldx 8,s
; CHECK-NEXT: leas 8,s
; CHECK-NEXT: rts
define ptr @ra_frame() {
  %x = alloca [8 x i8]
  call void @use(ptr %x)
  %r = call ptr @llvm.returnaddress(i32 0)
  ret ptr %r
}

; And a saved register as well: the argument is kept across the call.
; CHECK-LABEL: ra_saved:
; BARE:       pshs u
; OS9:        pshs y
; CHECK-NEXT: leas -8,s
; CHECK:      ldx 10,s
; CHECK-NEXT: leas 8,s
; BARE-NEXT:  puls u,pc
; OS9-NEXT:   puls y,pc
define ptr @ra_saved(ptr %a) {
  %x = alloca [8 x i8]
  call void @use(ptr %x)
  call void @use(ptr %a)
  %r = call ptr @llvm.returnaddress(i32 0)
  ret ptr %r
}

; The second and third arguments are on the stack, at 2,s and 4,s: the
; return address is below them, not among them.
; CHECK-LABEL: ra_args:
; CHECK-DAG: ldd 2,s
; CHECK-DAG: ldx ,s
; CHECK:     leax d,x
; CHECK:     rts
define ptr @ra_args(i16 %a, i16 %b, i16 %c) {
  %r = call ptr @llvm.returnaddress(i32 0)
  %p = getelementptr i8, ptr %r, i16 %b
  ret ptr %p
}

; Taking the frame address gives the function a frame pointer, set to S
; when the frame is made, and that is the address. There is no frame here,
; so S is still where the frame pointer points when the function returns,
; and is not set from it.
; CHECK-LABEL: fa:
; BARE:      pshs u
; BARE-NEXT: leau ,s
; BARE-NEXT: leax ,u
; BARE-NEXT: puls u,pc
; OS9:       pshs y
; OS9-NEXT:  leay ,s
; OS9-NEXT:  leax ,y
; OS9-NEXT:  puls y,pc
define ptr @fa() {
  %r = call ptr @llvm.frameaddress.p0(i32 0)
  ret ptr %r
}

; With locals and a call the frame pointer still is where S was.
; CHECK-LABEL: fa_frame:
; BARE:  leau ,s
; BARE:  lbsr use
; BARE:  leax ,u
; BARE:  leas ,u
; OS9:   leay ,s
; OS9:   lbsr use
; OS9:   leax ,y
; OS9:   leas ,y
define ptr @fa_frame() {
  %x = alloca [8 x i8]
  call void @use(ptr %x)
  %r = call ptr @llvm.frameaddress.p0(i32 0)
  ret ptr %r
}

; BARE-ONLY: interrupt handlers, which OS-9 has none of.

@where = external global ptr

; An interrupt stacks the machine state, and the PC it will return to is
; the last of it: after CC, A, B, DP, X, Y and U (ten bytes), or on a 6309
; in native mode with E and F as well (twelve).
; BARE-LABEL: irq:
; BARE:      ldx 10,s
; BARE:      rti
; NATIVE-LABEL: irq:
; NATIVE:    ldx 12,s
; NATIVE:    rti
define void @irq() "interrupt" {
  %r = call ptr @llvm.returnaddress(i32 0)
  store volatile ptr %r, ptr @where
  ret void
}

; A fast interrupt stacks CC and the PC only. The handler saves X itself.
; BARE-LABEL: firq:
; BARE:      pshs x
; BARE-NEXT: ldx 3,s
; BARE:      rti
define void @firq() "interrupt"="firq" {
  %r = call ptr @llvm.returnaddress(i32 0)
  store volatile ptr %r, ptr @where
  ret void
}
