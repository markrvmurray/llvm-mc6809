; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-carry-masks %s -o - | FileCheck %s

; What MC6809CarryMasks leaves for CodeGenPrepare.

; Where the select picks 0, x may be poison: it is frozen before the AND.
define i8 @andpoison(i8 %x, i8 noundef %a, i8 noundef %b) {
; CHECK-LABEL: define i8 @andpoison(
; CHECK:         %x.fr = freeze i8 %x
; CHECK:         %r = and i8 %r.mask, %x.fr
entry:
  %c = icmp ult i8 %a, %b
  %r = select i1 %c, i8 %x, i8 0
  ret i8 %r
}

; A value that cannot be poison is not frozen.
define i8 @andnoundef(i8 noundef %x, i8 noundef %a, i8 noundef %b) {
; CHECK-LABEL: define i8 @andnoundef(
; CHECK-NOT:     freeze
; CHECK:         %r = and i8 %r.mask, %x
entry:
  %c = icmp ult i8 %a, %b
  %r = select i1 %c, i8 %x, i8 0
  ret i8 %r
}
