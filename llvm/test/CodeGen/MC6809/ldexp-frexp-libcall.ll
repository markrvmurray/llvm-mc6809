; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs %s -o - | FileCheck %s
; RUN: llc -mtriple=mc6809 -O0 -verify-machineinstrs %s -o - | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs %s -o - | FileCheck %s

; llvm.ldexp and llvm.frexp are calls of the C library's functions. The
; optimizer forms llvm.ldexp from a multiply by a power of two under
; fast-math (x * exp2(n), pow(2, n)), and __builtin_ldexp and
; __builtin_frexp give both at any level. ldexp goes through the generic
; libcall rule; frexp, whose exponent comes back through a pointer, through
; a custom one that reads it from a temporary.

; CHECK-LABEL: ldexp_f32:
; CHECK: lbsr ldexpf{{$}}
define float @ldexp_f32(float %x, i16 %n) {
  %r = call float @llvm.ldexp.f32.i16(float %x, i16 %n)
  ret float %r
}

; CHECK-LABEL: ldexp_f64:
; CHECK: lbsr ldexp{{$}}
define double @ldexp_f64(double %x, i16 %n) {
  %r = call double @llvm.ldexp.f64.i16(double %x, i16 %n)
  ret double %r
}

; The flags fast-math puts on it change nothing.
; CHECK-LABEL: ldexp_fast:
; CHECK: lbsr ldexp{{$}}
define double @ldexp_fast(double %x, i16 %n) {
  %r = call fast double @llvm.ldexp.f64.i16(double %x, i16 %n)
  ret double %r
}

; A narrower exponent is sign-extended to an int.
; CHECK-LABEL: ldexp_i8:
; CHECK: sex
; CHECK: lbsr ldexpf{{$}}
define float @ldexp_i8(float %x, i8 %n) {
  %r = call float @llvm.ldexp.f32.i8(float %x, i8 %n)
  ret float %r
}

; The exponent is read from the temporary after the call, and stored.
; CHECK-LABEL: frexp_f32:
; CHECK: lbsr frexpf{{$}}
; CHECK: ld{{[dxyu]}} {{[0-9]*}},s
; CHECK: st{{[dxyu]}} ,{{[xyu]}}
define float @frexp_f32(float %x, ptr %e) {
  %r = call { float, i16 } @llvm.frexp.f32.i16(float %x)
  %m = extractvalue { float, i16 } %r, 0
  %n = extractvalue { float, i16 } %r, 1
  store i16 %n, ptr %e
  ret float %m
}

; The exponent is stored through the pointer, held in a register or still
; in its slot.
; CHECK-LABEL: frexp_f64:
; CHECK: lbsr frexp{{$}}
; CHECK: ld{{[dxyu]}} {{[0-9]*}},s
; CHECK: st{{[dxyu]}} {{,[xyu]|\[[0-9]+,s\]}}
define double @frexp_f64(double %x, ptr %e) {
  %r = call { double, i16 } @llvm.frexp.f64.i16(double %x)
  %m = extractvalue { double, i16 } %r, 0
  %n = extractvalue { double, i16 } %r, 1
  store i16 %n, ptr %e
  ret double %m
}

declare float @llvm.ldexp.f32.i16(float, i16)
declare double @llvm.ldexp.f64.i16(double, i16)
declare float @llvm.ldexp.f32.i8(float, i8)
declare { float, i16 } @llvm.frexp.f32.i16(float)
declare { double, i16 } @llvm.frexp.f64.i16(double)
