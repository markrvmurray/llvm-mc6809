; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -mc6809-tail-calls=0 < %s | FileCheck %s --check-prefix=OFF
;
; A call in tail position is made as a jump when the callee can run in the
; caller's place: the frame, if there is one, is taken down first, and the
; callee returns straight to the caller's caller.
;
; The caller's caller pops the arguments it pushed, so the callee may use no
; more argument space than the caller was given. Nothing is ever stored in
; that space either: an argument passed on the stack must be the very argument
; the caller received in those bytes. Anything else stays an ordinary call.

; OFF-NOT: lbra

declare i16 @g1(i16)
declare i16 @g2(ptr, i8)
declare i16 @g3(i16, i16, i16)
declare void @gv()
declare i8 @gc(i8, i8)
declare i16 @gi(i32, i64, i8)
declare i16 @gli(i32, i16)
declare i16 @gvar(ptr, ...)
declare void @gbyval(ptr byval([4 x i8]))
declare { i8, i8 } @gpair()

; The argument travels in X.
; CHECK-LABEL: reg_word:
; CHECK:       leax 1,x
; CHECK-NEXT:  lbra g1
define i16 @reg_word(i16 %x) {
  %y = add i16 %x, 1
  %r = tail call i16 @g1(i16 %y)
  ret i16 %r
}

; One argument in X and one in B.
; CHECK-LABEL: reg_word_and_byte:
; CHECK:       incb
; CHECK-NEXT:  lbra g2
define i16 @reg_word_and_byte(ptr %p, i8 %c) {
  %d = add i8 %c, 1
  %r = tail call i16 @g2(ptr %p, i8 %d)
  ret i16 %r
}

; CHECK-LABEL: no_arguments:
; CHECK-NOT:   lbsr
; CHECK:       lbra gv
define void @no_arguments(i16 %a, i16 %b) {
  tail call void @gv()
  ret void
}

; The two arguments on the stack are passed on as they came.
; CHECK-LABEL: stack_in_place:
; CHECK-NOT:   ,s
; CHECK:       lbra g3
define i16 @stack_in_place(i16 %a, i16 %b, i16 %c) {
  %r = tail call i16 @g3(i16 %a, i16 %b, i16 %c)
  ret i16 %r
}

; A byte on the stack occupies one byte, and is in place like a word.
; CHECK-LABEL: stack_byte_in_place:
; CHECK-NOT:   ,s
; CHECK:       lbra gc
define i8 @stack_byte_in_place(i8 %a, i8 %b) {
  %r = tail call i8 @gc(i8 %a, i8 %b)
  ret i8 %r
}

; A long and a long long are passed in pieces, all on the stack; every piece
; is in place. The byte travels in B.
; CHECK-LABEL: stack_split_in_place:
; CHECK:       incb
; CHECK-NEXT:  lbra gi
define i16 @stack_split_in_place(i32 %a, i64 %b, i8 %c) {
  %d = add i8 %c, 1
  %r = tail call i16 @gi(i32 %a, i64 %b, i8 %d)
  ret i16 %r
}

; The word after a long still travels in X: only the long's pieces are on the
; stack.
; CHECK-LABEL: word_after_long:
; CHECK:       leax 1,x
; CHECK-NEXT:  lbra gli
define i16 @word_after_long(i32 %l, i16 %w) {
  %v = add i16 %w, 1
  %r = tail call i16 @gli(i32 %l, i16 %v)
  ret i16 %r
}

; The callee takes its one argument in X: it needs none of the caller's
; argument space, whatever is in it.
; CHECK-LABEL: stack_to_register:
; CHECK:       ldx 4,s
; CHECK-NEXT:  lbra g1
define i16 @stack_to_register(i16 %a, i16 %b, i16 %c) {
  %r = tail call i16 @g1(i16 %c)
  ret i16 %r
}

; Every argument of a variable-argument call goes on the stack. This one is
; where the callee's first argument belongs.
; CHECK-LABEL: variadic_callee_in_place:
; CHECK-NOT:   ,s
; CHECK:       lbra gvar
define i16 @variadic_callee_in_place(i16 %x, ptr %f) {
  %r = tail call i16 (ptr, ...) @gvar(ptr %f)
  ret i16 %r
}

; A variable-argument caller received even its named argument on the stack.
; CHECK-LABEL: variadic_caller:
; CHECK:       ldx 2,s
; CHECK-NEXT:  lbra g1
define i16 @variadic_caller(i16 %a, ...) {
  %r = tail call i16 @g1(i16 %a)
  ret i16 %r
}

; The frame is taken down and the saved register restored ahead of the jump.
; CHECK-LABEL: with_frame:
; CHECK:       pshs u
; CHECK:       lbsr gv
; CHECK:       {{tfr u,x|leax ,u}}
; CHECK-NEXT:  puls u
; CHECK-NEXT:  lbra g1
define i16 @with_frame(i16 %x) {
  call void @gv()
  %r = tail call i16 @g1(i16 %x)
  ret i16 %r
}

; CHECK-LABEL: with_locals:
; CHECK:       leas -[[N:[0-9]+]],s
; CHECK:       lbsr g2
; CHECK:       leas [[N]],s
; CHECK-NEXT:  lbra g1
define i16 @with_locals(i16 %x) {
  %buf = alloca [5 x i8]
  %c = call i16 @g2(ptr %buf, i8 0)
  %r = tail call i16 @g1(i16 %c)
  ret i16 %r
}

; A value chosen between two goes to B once it is chosen; the pointer stays
; in X throughout.
; CHECK-LABEL: selected_byte:
; CHECK-NOT:   x
; CHECK:       lbra g2
define i16 @selected_byte(ptr %p, i8 %a, i8 %b, i16 %c) {
  %z = icmp eq i16 %c, 0
  %v = select i1 %z, i8 %b, i8 %a
  %r = tail call i16 @g2(ptr %p, i8 %v)
  ret i16 %r
}

; An argument of the function's own that the jump hands over in a register
; is read from the stack where the jump is made. Read on entry, it would
; have to be kept in U over the call before.
; CHECK-LABEL: word_after_call:
; CHECK-NOT:   pshs
; CHECK:       lbsr g1
; CHECK-NEXT:  ldx 2,s
; CHECK-NEXT:  lbra g1
define i16 @word_after_call(i16 %a, i8 %b, i16 %c) {
  %x = call i16 @g1(i16 %a)
  %r = tail call i16 @g1(i16 %c)
  ret i16 %r
}

; --- Ordinary calls ---

; The second argument would have to be stored over the caller's own.
; CHECK-LABEL: stack_changed:
; CHECK:       lbsr g3
; CHECK-NOT:   lbra
define i16 @stack_changed(i16 %a, i16 %b, i16 %c) {
  %d = add i16 %b, 1
  %r = tail call i16 @g3(i16 %a, i16 %d, i16 %c)
  ret i16 %r
}

; The right values, in each other's places.
; CHECK-LABEL: stack_exchanged:
; CHECK:       lbsr g3
; CHECK-NOT:   lbra
define i16 @stack_exchanged(i16 %a, i16 %b, i16 %c) {
  %r = tail call i16 @g3(i16 %a, i16 %c, i16 %b)
  ret i16 %r
}

; The callee needs four bytes of arguments; the caller was given none, and its
; own caller would pop none.
; CHECK-LABEL: stack_needed:
; CHECK:       lbsr g3
; CHECK-NOT:   lbra
define i16 @stack_needed(i16 %a) {
  %r = tail call i16 @g3(i16 %a, i16 1, i16 2)
  ret i16 %r
}

; A long is changed, so the call is an ordinary one, and the word after the
; long still travels in X: it is not pushed with the long's pieces.
; CHECK-LABEL: word_after_changed_long:
; CHECK:       leas -4,s
; CHECK-NOT:   leas
; CHECK:       lbsr gli
; CHECK-NEXT:  leas 4,s
define i16 @word_after_changed_long(i16 %x, i32 %l) {
  %m = add i32 %l, 1
  %r = tail call i16 @gli(i32 %m, i16 %x)
  ret i16 %r
}

; A variable-argument callee takes its first argument on the stack, where
; this caller has its second.
; CHECK-LABEL: variadic_callee_not_in_place:
; CHECK:       lbsr gvar
; CHECK-NOT:   lbra
define i16 @variadic_callee_not_in_place(ptr %f, i16 %a) {
  %r = tail call i16 (ptr, ...) @gvar(ptr %f, i16 %a)
  ret i16 %r
}

; A block passed by value is a fresh copy.
; CHECK-LABEL: by_value:
; CHECK:       lbsr gbyval
; CHECK-NOT:   lbra
define void @by_value(ptr byval([4 x i8]) %s) {
  tail call void @gbyval(ptr byval([4 x i8]) %s)
  ret void
}

; The second byte of this result comes back on the stack, in space the
; caller of a function that returns nothing never made.
; CHECK-LABEL: result_on_stack:
; CHECK:       lbsr gpair
; CHECK-NOT:   lbra
define void @result_on_stack() {
  %r = tail call { i8, i8 } @gpair()
  ret void
}

; An interrupt handler returns with RTI, which the callee would not.
; CHECK-LABEL: handler:
; CHECK:       lbsr gv
; CHECK-NOT:   lbra
; CHECK:       rti
define void @handler() "interrupt" {
  tail call void @gv()
  ret void
}

; -fno-optimize-sibling-calls.
; CHECK-LABEL: disabled:
; CHECK:       lbsr g1
; CHECK-NOT:   lbra
define i16 @disabled(i16 %x) "disable-tail-calls"="true" {
  %r = tail call i16 @g1(i16 %x)
  ret i16 %r
}

; Not marked as a tail call: the caller's frame may be in use by the callee.
; CHECK-LABEL: unmarked:
; CHECK:       lbsr g1
; CHECK-NOT:   lbra
define i16 @unmarked(i16 %x) {
  %r = call i16 @g1(i16 %x)
  ret i16 %r
}
