; RUN: llc -O2 -asm-verbose=false -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -O2 -stop-after=instruction-select -verify-machineinstrs -o - %s | FileCheck %s --check-prefix=SEL

; A pointer loaded or stored at a base plus a constant (`p->next`) takes the
; constant as its offset, as an integer there does. It was an add made in a
; register of its own and an access through that: for a base still wanted
; a copy as well (`tfr x,u ; leau 4,u ; ldu ,u`), usually put right after
; the registers had been chosen, and for members of a local an address made
; for each (`leau 3,x ; ldy #0 ; sty ,u`).

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

declare void @use(ptr)
declare i16 @put(i16)

; SEL-LABEL: name: field
; SEL-NOT:     LEAPtrAdd_Imm
; SEL:         Load_iPtr_Mem %{{[0-9]+}}, 4
; CHECK-LABEL: field:
; CHECK:         ldx 4,x
; CHECK-NEXT:    rts
define ptr @field(ptr %p) {
entry:
  %next = getelementptr inbounds nuw i8, ptr %p, i16 4
  %0 = load ptr, ptr %next, align 1
  ret ptr %0
}

; The base is returned, so it is wanted past the load.
; SEL-LABEL: name: base_kept
; SEL-NOT:     LEAPtrAdd_Imm
; SEL:         Load_iPtr_Mem %{{[0-9]+}}, 4
define ptr @base_kept(ptr %p, ptr %out) {
entry:
  %next = getelementptr inbounds nuw i8, ptr %p, i16 4
  %0 = load ptr, ptr %next, align 1
  store ptr %0, ptr %out, align 1
  ret ptr %p
}

; SEL-LABEL: name: field_set
; SEL-NOT:     LEAPtrAdd_Imm
; SEL:         Store_iPtr_Mem %{{[0-9]+}}, %{{[0-9]+}}, 6
define void @field_set(ptr %p, ptr %q) {
entry:
  %next = getelementptr inbounds nuw i8, ptr %p, i16 6
  store volatile ptr %q, ptr %next, align 1
  ret void
}

; Members of a local: each store is at its place in the frame, and the only
; address made is the one handed on.
; CHECK-LABEL: members:
; CHECK:         leax ,s
; CHECK-NOT:     lea
; CHECK:         st{{[xyud]}} 1,s
; CHECK-NOT:     lea
; CHECK:         st{{[xyud]}} 3,s
; CHECK-NOT:     lea
; CHECK:         st{{[xyud]}} 5,s
; CHECK-NEXT:    lbsr use
define void @members(ptr %b) {
entry:
  %f = alloca [7 x i8], align 1
  store i8 1, ptr %f, align 1
  %put = getelementptr inbounds nuw i8, ptr %f, i16 1
  store ptr @put, ptr %put, align 1
  %get = getelementptr inbounds nuw i8, ptr %f, i16 3
  store ptr null, ptr %get, align 1
  %buf = getelementptr inbounds nuw i8, ptr %f, i16 5
  store ptr %b, ptr %buf, align 1
  call void @use(ptr %f)
  ret void
}
