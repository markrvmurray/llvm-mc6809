; The compiler's CFI passes scripts/mc6809-cfi: callee-saved pushes, a frame
; allocated and released, a temporary pushed and taken back in the body, a
; block laid out after a return, and blocks laid out after a jump through a
; register (`tfr d,pc`, a call through a pointer made in tail position),
; which is where its path ends.  Under -O0 too, where nothing is tidied.
;
; RUN: llc -mtriple=mc6809 -O2 --force-dwarf-frame-section -filetype=obj -o %t.o %s
; RUN: %python %S/../../../../scripts/mc6809-cfi check --require %t.o | FileCheck %s
; RUN: llc -mtriple=mc6809 -O0 --force-dwarf-frame-section -filetype=obj -o %t.O0.o %s
; RUN: %python %S/../../../../scripts/mc6809-cfi check --require %t.O0.o | FileCheck %s
; CHECK: mc6809-cfi: 1 object(s), 3 FDE(s), {{[0-9]+}} instruction(s) followed, 0 problem(s)

@sink = global i16 0
declare i16 @leaf(i16)
declare void @take(ptr, i16)

define i16 @middle(i16 %a, i16 %b) {
  %s = add i16 %a, %b
  %r = call i16 @leaf(i16 %s)
  store i16 %r, ptr @sink
  %t = add i16 %r, %a
  ret i16 %t
}

define void @early(i16 %a) {
  %buf = alloca [4 x i16]
  call void @take(ptr %buf, i16 %a)
  %c = icmp eq i16 %a, 0
  br i1 %c, label %quick, label %slow
quick:
  ret void
slow:
  call void @take(ptr %buf, i16 %a)
  call void @take(ptr %buf, i16 %a)
  ret void
}

; A call through a table chosen by a switch, in tail position: the jump
; `tfr d,pc` follows `puls u`, and the next block, reached only by a branch
; taken while U was still pushed, starts with the frame it had then.
define i16 @through(ptr %x, ptr %lp) {
entry:
  %op = load i16, ptr %x
  switch i16 %op, label %none [
    i16 1, label %put
    i16 0, label %get
    i16 2, label %one
  ]
put:
  %ops = getelementptr inbounds i8, ptr %x, i16 2
  %t = load ptr, ptr %ops
  %pf = getelementptr inbounds i8, ptr %t, i16 2
  %f = load ptr, ptr %pf
  %r = tail call i16 %f(ptr %x, ptr %lp)
  ret i16 %r
get:
  %ops2 = getelementptr inbounds i8, ptr %x, i16 2
  %t2 = load ptr, ptr %ops2
  %g = load ptr, ptr %t2
  %r2 = tail call i16 %g(ptr %x, ptr %lp)
  ret i16 %r2
one:
  ret i16 1
none:
  ret i16 0
}
