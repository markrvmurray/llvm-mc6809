; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefixes=CHECK,MC6809
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefixes=CHECK,HD6309

; A volatile read is made once, and the selector sees to that by never
; letting the instruction that uses the value read the memory for itself:
; the load is always an instruction of its own. With one accumulator to
; spare that cost a push and a pull (`lda ,x ; pshs a ; andb ,s+`). The
; load is folded into its user afterwards, where the load can be deleted as
; it is folded, when the user reads its operand with one instruction and
; nothing between the two touches memory.

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"

@REG = external global i8
@WREG = external global i16

; CHECK-LABEL: masked:
; CHECK-NEXT:    andb ,x
; CHECK-NEXT:    rts
define i8 @masked(ptr %p, i8 %b) {
  %a = load volatile i8, ptr %p, align 1
  %r = and i8 %a, %b
  ret i8 %r
}

; Taken from what was read: the read is taken from the byte, and the result
; negated, as it is for a plain read.
; CHECK-LABEL: taken_from:
; CHECK-NEXT:    subb ,x
; CHECK-NEXT:    negb
; CHECK-NEXT:    rts
define i8 @taken_from(ptr %p, i8 %b) {
  %a = load volatile i8, ptr %p, align 1
  %r = sub i8 %a, %b
  ret i8 %r
}

; CHECK-LABEL: register:
; CHECK-NEXT:    addb REG
; CHECK-NEXT:    rts
define i8 @register(i8 %b) {
  %a = load volatile i8, ptr @REG, align 1
  %r = add i8 %a, %b
  ret i8 %r
}

; Once each time round.
; CHECK-LABEL: summed:
; CHECK:       [[LOOP:.LBB[0-9_]+]]:
; CHECK-NEXT:    addb ,x
; CHECK-NEXT:    deca
; CHECK-NEXT:    bne [[LOOP]]
define i8 @summed(i8 %n) {
entry:
  %none = icmp eq i8 %n, 0
  br i1 %none, label %out, label %loop

loop:
  %k = phi i8 [ %n, %entry ], [ %k1, %loop ]
  %s = phi i8 [ 0, %entry ], [ %s1, %loop ]
  %a = load volatile i8, ptr inttoptr (i16 -192 to ptr), align 1
  %s1 = add i8 %s, %a
  %k1 = add i8 %k, -1
  %done = icmp eq i8 %k1, 0
  br i1 %done, label %out, label %loop

out:
  %r = phi i8 [ 0, %entry ], [ %s1, %loop ]
  ret i8 %r
}

; A word compared is one instruction's read.
; CHECK-LABEL: word_compared:
; CHECK-NEXT:    cmpx WREG
; CHECK-NOT:     WREG
; CHECK:         rts
define i1 @word_compared(i16 %b) {
  %a = load volatile i16, ptr @WREG, align 1
  %r = icmp eq i16 %a, %b
  ret i1 %r
}

; A word's bitwise forms are two byte instructions on the 6809, low byte
; first, where the load reads the high byte first: the load stays.
; MC6809-LABEL: word_masked:
; MC6809-NEXT:   ldd ,x
; MC6809-NEXT:   andb 3,s
; MC6809-NEXT:   anda 2,s
; HD6309-LABEL: word_masked:
; HD6309-NEXT:   ldd ,x
; HD6309-NEXT:   andd 2,s
define i16 @word_masked(ptr %p, i16 %b) {
  %a = load volatile i16, ptr %p, align 1
  %r = and i16 %a, %b
  ret i16 %r
}

; The read keeps its place ahead of a store.
; CHECK-LABEL: before_a_store:
; CHECK:         ldb ,x
; CHECK:         st{{[af]}} [4,s]
; CHECK-NOT:     ,x
; CHECK:         puls
define i8 @before_a_store(ptr %p, ptr %q, i8 %b) {
  %a = load volatile i8, ptr %p, align 1
  store volatile i8 0, ptr %q, align 1
  %r = add i8 %a, %b
  ret i8 %r
}

; Two reads keep their order: the first is not moved past the second to
; where it is used.
; CHECK-LABEL: in_order:
; CHECK:         lda ,x
; CHECK-NEXT:    addb [4,s]
; CHECK-NOT:     ,x
; CHECK:         puls
define i8 @in_order(ptr %p, ptr %q, i8 %b) {
  %a = load volatile i8, ptr %p, align 1
  %c = load volatile i8, ptr %q, align 1
  %t = add i8 %c, %b
  %r = xor i8 %t, %a
  ret i8 %r
}
