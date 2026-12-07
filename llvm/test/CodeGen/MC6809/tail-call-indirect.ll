; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
;
; A call in tail position through a pointer is a jump like one to a named
; function. The target has to be held in a register up to the jump, and U
; and Y will not do: the epilogue ahead of the jump restores them. It goes in
; X when no argument travels there (`jmp ,x`), and otherwise in D when none
; travels in B (`tfr d,pc`).

@handler = external global ptr

; No argument: the target is in X.
; CHECK-LABEL: through_x:
; CHECK:       ldx handler
; CHECK-NEXT:  jmp ,x
define void @through_x() {
  %f = load ptr, ptr @handler
  tail call void %f()
  ret void
}

; Only a byte argument, in B: X is still free.
; CHECK-LABEL: byte_argument:
; CHECK:       ldx handler
; CHECK-NEXT:  jmp ,x
define void @byte_argument(i8 %c) {
  %f = load ptr, ptr @handler
  tail call void %f(i8 %c)
  ret void
}

; A word argument travels in X, so the target is in D.
; CHECK-LABEL: through_d:
; CHECK:       ldd handler
; CHECK-NEXT:  tfr d,pc
define i16 @through_d(i16 %x) {
  %f = load ptr, ptr @handler
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; The usual shape: a table of operations reached from the object, which is
; also the first argument. The second argument is in place on the stack.
; CHECK-LABEL: method:
; CHECK:       ldd 4,x
; CHECK-NEXT:  tfr d,pc
define i16 @method(ptr %obj, i16 %n) {
  %slot = getelementptr inbounds ptr, ptr %obj, i16 2
  %f = load ptr, ptr %slot
  %r = tail call i16 %f(ptr %obj, i16 %n)
  ret i16 %r
}

; The target is read after the function's other call: nothing has to keep it.
; CHECK-LABEL: after_call:
; CHECK:       lbsr gv
; CHECK-NEXT:  ldx handler
; CHECK-NEXT:  jmp ,x
define void @after_call() {
  call void @gv()
  %f = load ptr, ptr @handler
  tail call void %f()
  ret void
}

; The target is an argument, tested first: it is in X throughout.
; CHECK-LABEL: if_set:
; CHECK-NOT:   jsr
; CHECK:       jmp ,x
define void @if_set(ptr %f) {
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  tail call void %f()
  ret void
done:
  ret void
}

; The target is the caller's own second argument, on the stack: read into D.
; CHECK-LABEL: apply:
; CHECK:       ldd 2,s
; CHECK-NEXT:  tfr d,pc
define i16 @apply(i16 %x, ptr %f) {
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; A long result: the pointer for it is passed on in X, so the target is in D.
; CHECK-LABEL: long_result:
; CHECK:       ldd handler
; CHECK-NEXT:  tfr d,pc
define i32 @long_result(i32 %a) {
  %f = load ptr, ptr @handler
  %r = tail call i32 %f(i32 %a)
  ret i32 %r
}

; --- Ordinary calls ---

; A word in X and a byte in B: no register is left for the target.
; CHECK-LABEL: word_and_byte:
; CHECK:       jsr
; CHECK-NOT:   jmp
; CHECK-NOT:   tfr d,pc
; CHECK:       {{rts|puls .*pc}}
define i16 @word_and_byte(ptr %p, i8 %c) {
  %f = load ptr, ptr @handler
  %r = tail call i16 %f(ptr %p, i8 %c)
  ret i16 %r
}

; The argument on the stack is not the caller's own.
; CHECK-LABEL: stack_changed:
; CHECK:       jsr
; CHECK-NOT:   jmp
; CHECK-NOT:   tfr d,pc
; CHECK:       {{rts|puls .*pc}}
define i16 @stack_changed(ptr %obj, i16 %n) {
  %f = load ptr, ptr @handler
  %m = add i16 %n, 1
  %r = tail call i16 %f(ptr %obj, i16 %m)
  ret i16 %r
}

; The target has to be kept over a call, in U: moving it to X and restoring U
; before the jump would take two bytes more than the call does.
; CHECK-LABEL: kept_over_call:
; CHECK:       lbsr gv
; CHECK-NEXT:  jsr ,u
; CHECK-NEXT:  puls u,pc
define void @kept_over_call(ptr %f) {
  call void @gv()
  tail call void %f()
  ret void
}

; X carries the argument, and the target is not read for the jump alone: it
; is an address in an index register, not to be had in D for nothing.
; CHECK-LABEL: tested_first:
; CHECK:       jsr
; CHECK-NOT:   tfr d,pc
define i16 @tested_first(i16 %x) {
  %f = load ptr, ptr @handler
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
done:
  ret i16 0
}

declare void @gv()
