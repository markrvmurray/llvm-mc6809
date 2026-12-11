; LLVM IR for the tail-call execution test.

@steps = global i16 0

; Two functions that call each other in tail position, 20,000 deep. The count
; travels in X; `tag` is on the stack and is passed on where it lies. As calls
; these would need 40,000 bytes of return addresses, in a 16 KB stack.
define i16 @is_even(i16 %n, i16 %tag) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %more
done:
  ret i16 %tag
more:
  %s = load i16, ptr @steps
  %s1 = add i16 %s, 1
  store i16 %s1, ptr @steps
  %m = add i16 %n, -1
  %r = tail call i16 @is_odd(i16 %m, i16 %tag)
  ret i16 %r
}

define i16 @is_odd(i16 %n, i16 %tag) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %more
done:
  ret i16 0
more:
  %s = load i16, ptr @steps
  %s1 = add i16 %s, 1
  store i16 %s1, ptr @steps
  %m = add i16 %n, -1
  %r = tail call i16 @is_even(i16 %m, i16 %tag)
  ret i16 %r
}

declare i16 @scale(i16, i8)
declare void @fill(ptr, i16)

; A caller with locals and a saved register: both are gone before the jump,
; and the callee's result goes straight back to this function's caller.
define i16 @framed(i16 %x, i8 %k) {
  %buf = alloca [6 x i16]
  call void @fill(ptr %buf, i16 %x)
  %p = getelementptr [6 x i16], ptr %buf, i16 0, i16 5
  %v = load i16, ptr %p
  %w = add i16 %v, %x
  %r = tail call i16 @scale(i16 %w, i8 %k)
  ret i16 %r
}

declare i16 @mix(i32, i16, i8)

; A long passed on in pieces where they lie, a word that is not changed and a
; byte that is.
define i16 @forward(i32 %l, i16 %w, i8 %b) {
  %c = add i8 %b, 1
  %r = tail call i16 @mix(i32 %l, i16 %w, i8 %c)
  ret i16 %r
}

declare i32 @widen(i32, i16)

; A long result: the callee writes it through the pointer this function was
; handed, which is passed on in X after a call that used X.
define i32 @long_forward(i32 %l, i16 %w) {
  call void @fill(ptr @scratch, i16 %w)
  %r = tail call i32 @widen(i32 %l, i16 %w)
  ret i32 %r
}

@scratch = global [6 x i16] zeroinitializer

; The divide is a library routine that takes its operands where this function
; has them.
define i16 @quotient(i16 %a, i16 %b) {
  %q = sdiv i16 %a, %b
  ret i16 %q
}

; Through a pointer. With only a byte argument the target stays in X, where
; it arrived.
define i16 @pick(ptr %f, i8 %k) {
  %r = tail call i16 %f(i8 %k)
  ret i16 %r
}

; A word argument takes X: the target, this function's own second argument,
; is read from the stack by the jump.
define i16 @apply(i16 %v, ptr %f) {
  %r = tail call i16 %f(i16 %v)
  ret i16 %r
}

; The same out of a frame, with a register to restore on the way: both are
; gone by the jump, and the argument is where it was on entry.
define i16 @apply_framed(i16 %v, ptr %f) {
  %buf = alloca [6 x i16]
  call void @fill(ptr %buf, i16 %v)
  %p = getelementptr [6 x i16], ptr %buf, i16 0, i16 5
  %w = load i16, ptr %p
  %r = tail call i16 %f(i16 %w)
  ret i16 %r
}

; An operation found in the object it is applied to, with a second argument
; passed on where it lies: the jump reads the target from the object.
define i16 @dispatch(ptr %obj, i16 %n) {
  %slot = getelementptr inbounds ptr, ptr %obj, i16 2
  %f = load ptr, ptr %slot
  %r = tail call i16 %f(ptr %obj, i16 %n)
  ret i16 %r
}

; A handler in a global, read by the jump. X and B both carry arguments.
@hook = global ptr null

define i16 @through_hook(i16 %v, i8 %k) {
  %f = load ptr, ptr @hook
  %r = tail call i16 %f(i16 %v, i8 %k)
  ret i16 %r
}

; The handler is read before memory is written, so the jump cannot read it
; again, and X carries the argument: the target goes to D, and from D to the
; program counter.
@hook1 = global ptr null

define i16 @noted(i16 %v) {
  %f = load ptr, ptr @hook1
  store i16 %v, ptr @steps
  %r = tail call i16 %f(i16 %v)
  ret i16 %r
}

; An entry of a table chosen at run time: the jump reads the entry, at the
; table plus the index in D.
@ops = external global [3 x ptr]

define i16 @by_index(i16 %i) {
  %slot = getelementptr inbounds [3 x ptr], ptr @ops, i16 0, i16 %i
  %f = load ptr, ptr %slot
  %r = tail call i16 %f()
  ret i16 %r
}

; A handler tested before it is called, with one return for both ways:
; nothing between the test and the call writes to memory, so the jump reads
; the handler again.
define i16 @if_hooked(i16 %v) {
entry:
  %f = load ptr, ptr @hook1
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  %r = tail call i16 %f(i16 %v)
  br label %done
done:
  %p = phi i16 [ 0, %entry ], [ %r, %go ]
  ret i16 %p
}

; Two functions that call each other in tail position, 20,000 deep, with two
; words on the stack that change at every step: each is written over the
; caller's own, where the callee reads it. As calls this would need 120,000
; bytes of stack.
define i16 @ping(i16 %n, i16 %a, i16 %b) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %more
done:
  %d = sub i16 %a, %b
  ret i16 %d
more:
  %m = add i16 %n, -1
  %a1 = add i16 %a, 1
  %r = tail call i16 @pong(i16 %m, i16 %b, i16 %a1)
  ret i16 %r
}

define i16 @pong(i16 %n, i16 %a, i16 %b) {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %more
done:
  %s = add i16 %a, %b
  ret i16 %s
more:
  %m = add i16 %n, -1
  %b3 = add i16 %b, 3
  %r = tail call i16 @ping(i16 %m, i16 %b3, i16 %a)
  ret i16 %r
}

; Bytes in each other's places, and a long that is changed while the word
; after it, in X, is not.
declare i16 @bytes3(i8, i8, i8)

define i16 @bytes_exchanged(i8 %a, i8 %b, i8 %c) {
  %r = tail call i16 @bytes3(i8 %a, i8 %c, i8 %b)
  ret i16 %r
}

declare i16 @gli(i32, i16)

define i16 @long_bumped(i16 %x, i32 %l) {
  %m = add i32 %l, 65537
  %r = tail call i16 @gli(i32 %m, i16 %x)
  ret i16 %r
}
