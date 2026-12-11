; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,ABS
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,ABS
; RUN: llc -mtriple=mc6809 -O2 -relocation-model=pic -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,PIC
; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=OS9
;
; A call in tail position through a pointer is a jump like one to a named
; function. A target read from memory is read by the jump itself: from a
; global, from the object in X, or from among the function's own arguments on
; the stack. Any other target has to be held in a register up to the jump,
; and U and Y will not do: the epilogue ahead of the jump restores them. It
; goes in X when no argument travels there (`jmp ,x`), and otherwise in D when
; none travels in B (`tfr d,pc`).

@handler = external global ptr
@table = external global [8 x ptr]
@count = external global i16

; --- Read by the jump ---

; From a global. In an OS-9 module the global is in the data area, reached
; from U at an offset the linker works out, and U, the data pointer, is
; still that at the jump.
; CHECK-LABEL: from_global:
; CHECK-NEXT:  {{.*}}%bb.0
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
; OS9-LABEL:   from_global:
; OS9-NEXT:  {{.*}}%bb.0
; OS9-NEXT:    jmp [mc6809_os9_data(handler),u]
define void @from_global() {
  %f = load ptr, ptr @handler
  tail call void %f()
  ret void
}

; From a known place in a table.
; CHECK-LABEL: from_table:
; CHECK-NEXT:  {{.*}}%bb.0
; ABS-NEXT:    jmp [table+6]
; PIC-NEXT:    jmp [table+6,pc]
define void @from_table() {
  %slot = getelementptr inbounds [8 x ptr], ptr @table, i16 0, i16 3
  %f = load ptr, ptr %slot
  tail call void %f()
  ret void
}

; No register has to hold the target, so a word in X and a byte in B are both
; free to carry arguments.
; CHECK-LABEL: word_and_byte:
; CHECK-NEXT:  {{.*}}%bb.0
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
define i16 @word_and_byte(ptr %p, i8 %c) {
  %f = load ptr, ptr @handler
  %r = tail call i16 %f(ptr %p, i8 %c)
  ret i16 %r
}

; A long result: the pointer for it is passed on in X.
; CHECK-LABEL: long_result:
; CHECK-NEXT:  {{.*}}%bb.0
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
define i32 @long_result(i32 %a) {
  %f = load ptr, ptr @handler
  %r = tail call i32 %f(i32 %a)
  ret i32 %r
}

; The target is read after the function's other call.
; CHECK-LABEL: after_call:
; CHECK:       lbsr gv
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
define void @after_call() {
  call void @gv()
  %f = load ptr, ptr @handler
  tail call void %f()
  ret void
}

; The usual shape: an operation found in the object it is applied to, which
; is the first argument. The second argument is in place on the stack.
; CHECK-LABEL: method:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  jmp [4,x]
; OS9-LABEL:   method:
; OS9-NEXT:  {{.*}}%bb.0
; OS9-NEXT:    jmp [4,x]
define i16 @method(ptr %obj, i16 %n) {
  %slot = getelementptr inbounds ptr, ptr %obj, i16 2
  %f = load ptr, ptr %slot
  %r = tail call i16 %f(ptr %obj, i16 %n)
  ret i16 %r
}

; The same with the operation first in the object, and a byte argument too.
; CHECK-LABEL: method_at_start:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  jmp [,x]
define i16 @method_at_start(ptr %obj, i8 %c) {
  %f = load ptr, ptr %obj
  %r = tail call i16 %f(ptr %obj, i8 %c)
  ret i16 %r
}

; The object is kept over a call in U. It is an argument, so it goes back to
; X anyway, and U is restored before the jump.
; CHECK-LABEL: method_after_call:
; CHECK:       lbsr gv
; CHECK-NEXT:  {{tfr u,x|leax ,u}}
; CHECK-NEXT:  puls u
; CHECK-NEXT:  jmp [4,x]
define i16 @method_after_call(ptr %obj, i16 %n) {
  call void @gv()
  %slot = getelementptr inbounds ptr, ptr %obj, i16 2
  %f = load ptr, ptr %slot
  %r = tail call i16 %f(ptr %obj, i16 %n)
  ret i16 %r
}

; The object is not an argument of the call, and X is free: it stays there.
; CHECK-LABEL: from_object:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  jmp [6,x]
define void @from_object(ptr %obj) {
  %slot = getelementptr inbounds ptr, ptr %obj, i16 3
  %f = load ptr, ptr %slot
  tail call void %f()
  ret void
}

; The object is itself found in another.
; CHECK-LABEL: from_next_object:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  ldx 12,x
; CHECK-NEXT:  jmp [6,x]
define void @from_next_object(ptr %obj) {
  %link = getelementptr inbounds ptr, ptr %obj, i16 6
  %next = load ptr, ptr %link
  %slot = getelementptr inbounds ptr, ptr %next, i16 3
  %f = load ptr, ptr %slot
  tail call void %f()
  ret void
}

; The target is the caller's own second argument, on the stack. By the jump S
; is as the function found it, the return address first.
; CHECK-LABEL: apply:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  jmp [2,s]
; OS9-LABEL:   apply:
; OS9-NEXT:  {{.*}}%bb.0
; OS9-NEXT:    jmp [2,s]
define i16 @apply(i16 %x, ptr %f) {
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; The same from a function with a saved register and space of its own: both
; are gone by the jump.
; CHECK-LABEL: apply_after_call:
; CHECK:       lbsr gw
; CHECK:       puls u
; CHECK-NEXT:  jmp [2,s]
define i16 @apply_after_call(i16 %x, ptr %f) {
  call void @gw(i16 %x)
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; CHECK-LABEL: apply_with_space:
; CHECK:       leas -8,s
; CHECK:       leas 8,s
; CHECK-NEXT:  jmp [4,s]
define i16 @apply_with_space(i16 %x, i16 %y, ptr %f) {
  %space = alloca [4 x i16]
  store volatile i16 %x, ptr %space
  %v = load volatile i16, ptr %space
  %r = tail call i16 %f(i16 %v, i16 %y)
  ret i16 %r
}

; --- Held in a register ---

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

; Uses made up to keep variables in sight of the debugger are not calls that
; the target would have to be kept over.
; CHECK-LABEL: if_set_with_notes:
; CHECK-NOT:   jsr
; CHECK:       jmp ,x
define void @if_set_with_notes(ptr %f, i16 %v) {
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  tail call void %f()
  ret void
done:
  notail call void (...) @llvm.fake.use(i16 %v)
  notail call void (...) @llvm.fake.use(ptr %f)
  ret void
}

; A table entry chosen at run time: the jump reads the entry, at the table
; plus the index in D.
; CHECK-LABEL: dispatch:
; CHECK-NOT:   ldx d,x
; CHECK:       jmp [d,x]
; OS9-LABEL:   dispatch:
; OS9:         leax mc6809_os9_data(table),u
; OS9-NEXT:    jmp [d,x]
define void @dispatch(i16 %i) {
  %slot = getelementptr inbounds [8 x ptr], ptr @table, i16 0, i16 %i
  %f = load ptr, ptr %slot
  tail call void %f()
  ret void
}

; The object is kept over a call in U and is not an argument: the target is
; read from there into X.
; CHECK-LABEL: from_object_after_call:
; CHECK:       lbsr gv
; CHECK-NEXT:  ldx 6,u
; CHECK-NEXT:  puls u
; CHECK-NEXT:  jmp ,x
define void @from_object_after_call(ptr %obj) {
  call void @gv()
  %slot = getelementptr inbounds ptr, ptr %obj, i16 3
  %f = load ptr, ptr %slot
  tail call void %f()
  ret void
}

; Memory is written between the read and the jump, so the jump cannot read
; the target again. X carries the argument: the target is read into D.
; CHECK-LABEL: read_before_store:
; CHECK:       ldd handler
; CHECK:       {{st[xu]}} count
; CHECK:       tfr d,pc
define i16 @read_before_store(i16 %x) {
  %f = load ptr, ptr @handler
  store i16 %x, ptr @count
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; A read that must happen once, where it is written.
; CHECK-LABEL: read_once:
; CHECK:       ldd handler
; CHECK-NEXT:  tfr d,pc
define i16 @read_once(i16 %x) {
  %f = load volatile ptr, ptr @handler
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
}

; The argument on the stack is changed: it is written over the caller's
; own, and the target is still read by the jump.
; CHECK-LABEL: stack_changed:
; CHECK-NEXT:  {{.*}}%bb.0
; CHECK-NEXT:  ldd 2,s
; CHECK-NEXT:  addd #1
; CHECK-NEXT:  std 2,s
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
; OS9-LABEL:   stack_changed:
; OS9-NOT:     jsr
; OS9:         jmp [mc6809_os9_data(handler),u]
define i16 @stack_changed(ptr %obj, i16 %n) {
  %f = load ptr, ptr @handler
  %m = add i16 %n, 1
  %r = tail call i16 %f(ptr %obj, i16 %m)
  ret i16 %r
}

; --- Ordinary calls ---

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

; X carries the argument, and the target is tested in another block first.
; Nothing between can write to memory, so the jump reads the target again
; where the test read it.
; CHECK-LABEL: tested_first:
; CHECK:       ldd handler
; CHECK-NEXT:  beq
; CHECK-NEXT:  {{.*}}%bb.
; ABS-NEXT:    jmp [handler]
; PIC-NEXT:    jmp [handler,pc]
; CHECK-NOT:   jsr
; OS9-LABEL:   tested_first:
; OS9:         jmp [mc6809_os9_data(handler),u]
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

; The same with a store on the way, which may change the target: it is not
; read again, and with X taken it is kept for the call.
; CHECK-LABEL: tested_first_then_stored:
; CHECK:       jsr
; CHECK-NOT:   jmp [handler
define i16 @tested_first_then_stored(i16 %x, ptr %p) {
  %f = load ptr, ptr @handler
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  store i16 0, ptr %p
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
done:
  ret i16 0
}

; A call on the way.
; CHECK-LABEL: tested_first_then_called:
; CHECK:       jsr
; CHECK-NOT:   jmp [handler
define i16 @tested_first_then_called(i16 %x) {
  %f = load ptr, ptr @handler
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  call void @gv()
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
done:
  ret i16 0
}

; The block of the jump is reached two ways, one of them past a store: the
; target is not read again.
; CHECK-LABEL: tested_first_two_ways:
; CHECK-NOT:   jmp [handler
define i16 @tested_first_two_ways(i16 %x, ptr %p, i8 %c) {
  %f = load ptr, ptr @handler
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %test
test:
  %z = icmp eq i8 %c, 0
  br i1 %z, label %go, label %write
write:
  store i16 0, ptr %p
  br label %go
go:
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
done:
  ret i16 0
}

; A volatile read is made once.
; CHECK-LABEL: tested_first_volatile:
; CHECK-NOT:   jmp [handler
define i16 @tested_first_volatile(i16 %x) {
  %f = load volatile ptr, ptr @handler
  %none = icmp eq ptr %f, null
  br i1 %none, label %done, label %go
go:
  %r = tail call i16 %f(i16 %x)
  ret i16 %r
done:
  ret i16 0
}

; A word in X and a byte in B, and a target that is not in memory: no
; register is left for it.
; CHECK-LABEL: no_register_left:
; CHECK:       jsr
; CHECK-NOT:   jmp
; CHECK-NOT:   tfr d,pc
; CHECK:       {{rts|puls .*pc}}
define i16 @no_register_left(ptr %p, i8 %c, i16 %i) {
  %slot = getelementptr inbounds [8 x ptr], ptr @table, i16 0, i16 %i
  %f = load ptr, ptr %slot
  %r = tail call i16 %f(ptr %p, i8 %c)
  ret i16 %r
}

declare void @gv()
declare void @gw(i16)
declare void @llvm.fake.use(...)

; The target is this function's own argument on the stack, and the argument
; after it is written over that slot: the jump does not read the target from
; there (`jmp [2,s]` would find the new argument), but takes it in D, read
; before the slot is written.
; CHECK-LABEL: target_slot_written:
; CHECK-NOT:   jmp [2,s]
; CHECK:       tfr d,pc
define i16 @target_slot_written(i16 %v, ptr %f, i16 %w) {
  %n = add i16 %w, 1
  %r = tail call i16 %f(i16 %v, i16 %n)
  ret i16 %r
}
