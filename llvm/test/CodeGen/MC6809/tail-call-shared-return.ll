; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=codegenprepare < %s | FileCheck %s --check-prefix=IR
; RUN: llc -mtriple=mc6809 -O2 -mc6809-tail-calls=0 -stop-after=codegenprepare < %s | FileCheck %s --check-prefix=OFF
;
; `if (a) return g(b); return b + 1;` reaches code selection with one return
; that both paths jump to, so the call is not the last thing in its block.
; When the call would be made as a jump, the return is given a copy of its
; own next to the call, and the call becomes the jump. When it would not, the
; return is left shared: a copy would only be more code.

declare i16 @g1(i16)
declare i16 @g2(i16, i16)
declare void @gv()
declare i32 @gl(i32)

; CHECK-LABEL: either:
; CHECK:       lbra g1
; CHECK:       leax 1,x
; CHECK-NEXT:  rts
; IR-LABEL: define i16 @either(
; IR:         %c = tail call i16 @g1(i16 %b)
; IR-NEXT:    ret i16 %c
; OFF-LABEL: define i16 @either(
; OFF:        %c = tail call i16 @g1(i16 %b)
; OFF-NEXT:   br label %done
define i16 @either(i16 %b, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %else, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  br label %done
else:
  %d = add i16 %b, 1
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %d, %else ]
  ret i16 %r
}

; A use made up to keep a variable in sight of the debugger, as `-Og` adds
; ahead of every return, comes to no code: the call is still the last thing
; done. The made-up use stays with the other path.
; CHECK-LABEL: with_note:
; CHECK:       lbra g1
; CHECK:       leax 1,x
; IR-LABEL: define i16 @with_note(
; IR:         %c = tail call i16 @g1(i16 %b)
; IR-NEXT:    ret i16 %c
; IR:         notail call void (...) @llvm.fake.use(i8 %a)
; IR-NEXT:    ret i16 %d
define i16 @with_note(i16 %b, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %else, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  br label %done
else:
  %d = add i16 %b, 1
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %d, %else ]
  notail call void (...) @llvm.fake.use(i8 %a)
  ret i16 %r
}

; Nothing to return.
; CHECK-LABEL: maybe:
; CHECK:       lbra gv
; IR-LABEL: define void @maybe(
; IR:         tail call void @gv()
; IR-NEXT:    ret void
define void @maybe(i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  tail call void @gv()
  br label %done
done:
  ret void
}

; The second word is this function's own, passed on where it lies.
; CHECK-LABEL: pass_on:
; CHECK:       leax 1,x
; CHECK-NEXT:  lbra g2
; IR-LABEL: define i16 @pass_on(
; IR:         %c = tail call i16 @g2(i16 %b1, i16 %n)
; IR-NEXT:    ret i16 %c
define i16 @pass_on(i16 %b, i16 %n, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %b1 = add i16 %b, 1
  %c = tail call i16 @g2(i16 %b1, i16 %n)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %n, %entry ]
  ret i16 %r
}

; A long result, through the pointer this function was handed.
; CHECK-LABEL: either_long:
; CHECK:       lbra gl
; IR-LABEL: define i32 @either_long(
; IR:         %c = tail call i32 @gl(i32 %v)
; IR-NEXT:    ret i32 %c
define i32 @either_long(i32 %v, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i32 @gl(i32 %v)
  br label %done
done:
  %r = phi i32 [ %c, %then ], [ %v, %entry ]
  ret i32 %r
}

; The second word is changed: it is written over this function's own, and
; the return is copied for the jump.
; CHECK-LABEL: changed:
; CHECK:       {{std|stw}} 2,s
; CHECK-NEXT:  lbra g2
; IR-LABEL: define i16 @changed(
; IR:         %c = tail call i16 @g2(i16 %b, i16 %e)
; IR-NEXT:    ret i16 %c
define i16 @changed(i16 %b, i16 %n, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %e = add i16 %n, 2
  %c = tail call i16 @g2(i16 %b, i16 %e)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %n, %entry ]
  ret i16 %r
}

; --- The return stays shared ---

; The callee's second word lands on two bytes of this function's: no slot
; of its own is that word.
; CHECK-LABEL: byte_slots:
; CHECK:       lbsr g2
; CHECK-NOT:   lbra
; IR-LABEL: define i16 @byte_slots(
; IR:         %c = tail call i16 @g2(i16 %b, i16 %w)
; IR-NEXT:    br label %done
define i16 @byte_slots(i16 %b, i8 %a, i8 %p, i8 %q) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %w = zext i8 %p to i16
  %c = tail call i16 @g2(i16 %b, i16 %w)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %b, %entry ]
  ret i16 %r
}

; The same where size is asked for: writing the argument keeps the frame,
; and a copy of the return would not be paid for.
; CHECK-LABEL: changed_for_size:
; CHECK:       lbsr g2
; CHECK-NOT:   lbra
; IR-LABEL: define i16 @changed_for_size(
; IR:         %c = tail call i16 @g2(i16 %b, i16 %e)
; IR-NEXT:    br label %done
define i16 @changed_for_size(i16 %b, i16 %n, i8 %a) optsize {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %e = add i16 %n, 2
  %c = tail call i16 @g2(i16 %b, i16 %e)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %n, %entry ]
  ret i16 %r
}

; This function has no second word of its own for the callee's.
; CHECK-LABEL: more_stack:
; CHECK:       lbsr g2
; CHECK-NOT:   lbra
; IR-LABEL: define i16 @more_stack(
; IR:         %c = tail call i16 @g2(i16 %b, i16 %b)
; IR-NEXT:    br label %done
define i16 @more_stack(i16 %b, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @g2(i16 %b, i16 %b)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %b, %entry ]
  ret i16 %r
}

; A long result, from a function whose own is a word.
; CHECK-LABEL: narrowed:
; CHECK:       lbsr gl
; CHECK-NOT:   lbra
; IR-LABEL: define void @narrowed(
; IR:         %c = tail call i32 @gl(i32 %v)
; IR-NEXT:    br label %done
define void @narrowed(i32 %v, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i32 @gl(i32 %v)
  br label %done
done:
  ret void
}

; Through a pointer that comes to X straight, with no other call: the return
; is copied and the call is a jump.
; CHECK-LABEL: through_pointer:
; CHECK:       jmp ,x
; CHECK-NOT:   jsr
; IR-LABEL: define void @through_pointer(
; IR:         tail call void %f()
; IR-NEXT:    ret void
define void @through_pointer(ptr %f, i8 %a) {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  tail call void %f()
  br label %done
done:
  ret void
}

; An operation the compiler calls a library routine for: the routine is
; jumped to.
; CHECK-LABEL: counted:
; CHECK:       lbra __ctzhi2
; CHECK:       ldx #16
; CHECK-NEXT:  rts
; IR-LABEL: define i16 @counted(
; IR:         %c = tail call{{.*}} i16 @llvm.cttz.i16(i16 %b, i1 true)
; IR-NEXT:    ret i16 %c
define i16 @counted(i16 %b) {
entry:
  %t = icmp eq i16 %b, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @llvm.cttz.i16(i16 %b, i1 true)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ 16, %entry ]
  ret i16 %r
}

; The call's result is what is returned, but the call is not the last thing
; done.
; IR-LABEL: define i16 @then_stored(
; IR:         store i16 %b, ptr %p
; IR-NEXT:    br label %done
define i16 @then_stored(i16 %b, ptr %p) {
entry:
  %t = icmp eq i16 %b, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  store i16 %b, ptr %p
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ 0, %entry ]
  ret i16 %r
}

; --- Built for size ---

; No other call: nothing is saved, the copy of the return is one `rts`, and
; the jump is a byte shorter than the call and the return were.
; IR-LABEL: define i16 @small_alone(
; IR:         %c = tail call i16 @g1(i16 %b)
; IR-NEXT:    ret i16 %c
define i16 @small_alone(i16 %b, i8 %a) minsize optsize {
entry:
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %b, %entry ]
  ret i16 %r
}

; Another call first: the registers kept over it would be restored twice.
; CHECK-LABEL: small_after_call:
; CHECK:       lbsr gv
; CHECK:       lbsr g1
; CHECK-NOT:   lbra
; IR-LABEL: define i16 @small_after_call(
; IR:         %c = tail call i16 @g1(i16 %b)
; IR-NEXT:    br label %done
define i16 @small_after_call(i16 %b, i8 %a) minsize optsize {
entry:
  call void @gv()
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %b, %entry ]
  ret i16 %r
}

; The same not built for size: the jump, at two bytes more.
; CHECK-LABEL: fast_after_call:
; CHECK:       lbsr gv
; CHECK:       lbra g1
; IR-LABEL: define i16 @fast_after_call(
; IR:         %c = tail call i16 @g1(i16 %b)
; IR-NEXT:    ret i16 %c
define i16 @fast_after_call(i16 %b, i8 %a) {
entry:
  call void @gv()
  %t = icmp eq i8 %a, 0
  br i1 %t, label %done, label %then
then:
  %c = tail call i16 @g1(i16 %b)
  br label %done
done:
  %r = phi i16 [ %c, %then ], [ %b, %entry ]
  ret i16 %r
}

declare i16 @llvm.cttz.i16(i16, i1)
declare void @llvm.fake.use(...)
