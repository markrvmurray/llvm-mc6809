; RUN: opt -mtriple=mc6809 -passes='loop(indvars)' -S < %s | FileCheck %s --check-prefix=IR
; RUN: opt -mtriple=mc6809 -O2 < %s | llc -mtriple=mc6809 -O2 -relocation-model=static -o - | FileCheck %s --check-prefix=ASM

; A loop that walks a string to its terminator, with the byte used in the
; loop. Where the string is a constant the count is known (puts inlined
; beside its argument is this), and induction variable simplification would
; test the pointer against the string's end, which the loop strength reducer
; then makes a counter: one more value, kept on the stack across the call.
; A load sets the flags by what it loads, so the test as written is a
; branch and nothing else, and it stays.
;
; A load of more than 16 bits is not such a test, and is not tried here:
; with or without this, its count is not found.

@str = private unnamed_addr constant [26 x i8] c"memalignment tests passed\00"
@out = external global i8

declare void @tick()

; IR-LABEL: define i16 @walk(
; IR:         %c = load i8, ptr %p
; IR-NEXT:    %end = icmp eq i8 %c, 0
; IR-NEXT:    br i1 %end, label %done, label %body

; The loop is the call, the test of what it returned, the load and its
; branch: no counter, and nothing stored to the stack or loaded from it.
; ASM-LABEL: walk:
; ASM:       [[LOOP:\.LBB[0-9_]+]]:
; ASM-NOT:   ,s
; ASM:       jsr ,u
; ASM-NEXT:  cmpx #0
; ASM-NEXT:  blt
; ASM-NOT:   ,s
; ASM:       ldb ,y+
; ASM-NEXT:  bne [[LOOP]]
define i16 @walk(ptr %put) {
entry:
  br label %loop

loop:
  %p = phi ptr [ @str, %entry ], [ %next, %body ]
  %c = load i8, ptr %p, align 1
  %end = icmp eq i8 %c, 0
  br i1 %end, label %done, label %body

body:
  %next = getelementptr inbounds i8, ptr %p, i16 1
  %r = call i16 %put(i8 zeroext %c, ptr @out)
  %bad = icmp slt i16 %r, 0
  br i1 %bad, label %fail, label %loop

done:
  ret i16 0

fail:
  ret i16 -1
}

; The byte is loaded for the test alone. Testing something else lets the
; load go, so the test is replaced as before.
; IR-LABEL: define void @count(
; IR-NOT:     icmp eq i8 %c, 0
; IR:         br i1 %{{.*}}, label %done, label %body
define void @count() {
entry:
  br label %loop

loop:
  %p = phi ptr [ @str, %entry ], [ %next, %body ]
  %c = load i8, ptr %p, align 1
  %end = icmp eq i8 %c, 0
  br i1 %end, label %done, label %body

body:
  %next = getelementptr inbounds i8, ptr %p, i16 1
  call void @tick()
  br label %loop

done:
  ret void
}
