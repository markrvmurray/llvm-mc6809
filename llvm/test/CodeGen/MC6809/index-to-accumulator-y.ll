; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=mc6809-unknown-os9 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefix=CHECK
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,PLAIN

; In an OS-9 module U is reserved, so a 16-bit value banked as an index value
; goes to Y when X is taken, and Y has to be saved. When D is free wherever
; the value lives, it is kept in D, as U's value is elsewhere, and Y is not
; saved.

; CHECK-LABEL: inc_word:
; CHECK-NOT:   pshs
; CHECK:       ldd 4,s
; CHECK-NEXT:  addd #1
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  rts
define void @inc_word(ptr %p, i16 %a, i16 %n) {
  %m = add i16 %n, 1
  store i16 %m, ptr %p
  ret void
}

; Not where a direct-page register is loaded or stored while the value would
; be in D: that access would then go through the stack (`pshs a,b ; ldd
; <__rs0 ; std 2,x ; puls a,b`). Both halves of the long are loaded before
; either is stored; the one not in a direct-page register keeps an index
; register of its own.
; (Checked on the plain 6809, where this shape arises.)
; PLAIN-LABEL: copy_long:
; PLAIN:       ldd 8,s
; PLAIN-NEXT:  ldy 6,s
; PLAIN-NEXT:  std 2,x
; PLAIN-NEXT:  sty ,x
define i32 @copy_long(ptr %xdrs, ptr %ip) {
entry:
  %temp = alloca i32, align 1
  %x_private = getelementptr inbounds nuw i8, ptr %xdrs, i16 6
  %0 = load ptr, ptr %x_private, align 1
  %call = call i16 @fread(ptr nonnull %temp, i16 4, i16 1, ptr %0)
  %ok = icmp eq i16 %call, 1
  br i1 %ok, label %copy, label %done
copy:
  %1 = load i32, ptr %temp, align 1
  store i32 %1, ptr %ip, align 1
  br label %done
done:
  %r = phi i32 [ 1, %copy ], [ 0, %entry ]
  ret i32 %r
}

declare i16 @fread(ptr, i16, i16, ptr)
