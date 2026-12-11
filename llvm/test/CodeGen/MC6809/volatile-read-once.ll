; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; A volatile read is made once. Selection used to let the instruction that
; uses the value read the memory itself, and count on the load, then without
; a use, being deleted as dead; a volatile load never is, so the memory was
; read by the load and again by its user. Each function below reads its
; volatile location as many times as it has loads, and no more.

declare i16 @g1(i16)

; --- Through a pointer: memory-mapped I/O ---

; CHECK-LABEL: through_pointer:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|addb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i8 @through_pointer(ptr %p, i8 %b) {
  %v = load volatile i8, ptr %p
  %r = add i8 %v, %b
  ret i8 %r
}

; CHECK-LABEL: at_offset:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|addb)}} 3,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i8 @at_offset(ptr %p, i8 %b) {
  %q = getelementptr i8, ptr %p, i16 3
  %v = load volatile i8, ptr %q
  %r = add i8 %v, %b
  ret i8 %r
}

; CHECK-LABEL: masked:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|andb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i8 @masked(ptr %p, i8 %b) {
  %v = load volatile i8, ptr %p
  %r = and i8 %v, %b
  ret i8 %r
}

; CHECK-LABEL: compared:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|subb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i16 @compared(ptr %p, i8 %b) {
  %v = load volatile i8, ptr %p
  %c = icmp eq i8 %v, %b
  %r = zext i1 %c to i16
  ret i16 %r
}

; A device register at a fixed address.
; CHECK-LABEL: at_address:
; CHECK:       ldx #-191
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|addb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i8 @at_address(i8 %b) {
  %v = load volatile i8, ptr inttoptr (i16 -191 to ptr)
  %r = add i8 %v, %b
  ret i8 %r
}

; The pointer is volatile too: it is read once, and so is what it points at.
; CHECK-LABEL: pointer_to_pointer:
; CHECK:       ldx ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|addb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i8 @pointer_to_pointer(ptr %p, i8 %b) {
  %q = load volatile ptr, ptr %p
  %v = load volatile i8, ptr %q
  %r = add i8 %v, %b
  ret i8 %r
}

; Read, changed and written back: one read and one write.
; CHECK-LABEL: set_bits:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       {{(lda|orb)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       st{{[ab]}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define void @set_bits(ptr %p, i8 %b) {
  %v = load volatile i8, ptr %p
  %r = or i8 %v, %b
  store volatile i8 %r, ptr %p
  ret void
}

; A read whose value is not used is still made.
; CHECK-LABEL: read_and_dropped:
; CHECK:       {{(ld[ab]|tst)}} ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define void @read_and_dropped(ptr %p) {
  %v = load volatile i8, ptr %p
  ret void
}

; A word.
; CHECK-LABEL: word_through_pointer:
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       ldd ,x
; CHECK-NOT:   {{ [0-9]*,x}}
; CHECK:       rts
define i16 @word_through_pointer(ptr %p, i16 %b) {
  %v = load volatile i16, ptr %p
  %r = add i16 %v, %b
  ret i16 %r
}

; --- A volatile local ---

; CHECK-LABEL: local:
; CHECK:       stb ,s
; CHECK-NEXT:  ldb ,s
; CHECK-NOT:   {{ ,s$}}
; CHECK:       rts
define i8 @local(i8 %a, i8 %b) {
  %v = alloca i8
  store volatile i8 %a, ptr %v
  %x = load volatile i8, ptr %v
  %r = add i8 %x, %b
  ret i8 %r
}

; The value is widened and added to a word that has to be fetched.
; CHECK-LABEL: local_widened:
; CHECK:       stb ,s
; CHECK-NEXT:  ldb ,s
; CHECK-NOT:   {{ ,s$}}
; CHECK:       lbra g1
define i16 @local_widened(i16 %a, i16 %b) {
  %v = alloca i8
  %t = trunc i16 %a to i8
  store volatile i8 %t, ptr %v
  %x = load volatile i8, ptr %v
  %z = zext i8 %x to i16
  %s = add nsw i16 %b, %z
  %r = tail call i16 @g1(i16 %s)
  ret i16 %r
}

; CHECK-LABEL: local_compared:
; CHECK:       stb ,s
; CHECK-NEXT:  ldb ,s
; CHECK-NOT:   {{ ,s$}}
; CHECK:       rts
define i16 @local_compared(i16 %a) {
  %v = alloca i8
  %t = trunc i16 %a to i8
  store volatile i8 %t, ptr %v
  %x = load volatile i8, ptr %v
  %c = icmp eq i8 %x, 3
  %r = zext i1 %c to i16
  ret i16 %r
}

; Two reads in the source are two reads, not three.
; CHECK-LABEL: local_twice:
; CHECK:       stb ,s
; CHECK-NEXT:  ldb ,s
; CHECK-NEXT:  {{(lda|addb)}} ,s
; CHECK-NOT:   {{ ,s$}}
; CHECK:       rts
define i8 @local_twice(i8 %a) {
  %v = alloca i8
  store volatile i8 %a, ptr %v
  %x = load volatile i8, ptr %v
  %y = load volatile i8, ptr %v
  %r = add i8 %x, %y
  ret i8 %r
}
