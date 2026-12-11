; RUN: llc -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s | FileCheck %s

; On OS-9 a function with a frame pointer has X as its one index register,
; and what would have lived in an index register lives in D or the direct
; page. A value that X has in it all the same -- an address just formed
; there, a pointer a call returned -- is stored, or compared, from X.

declare void @g(ptr)
declare void @h(i16, ptr, ptr)
declare ptr @f()

; The addresses of two locals, passed on the stack.
; CHECK-LABEL: two:
; CHECK:       leax -2,y
; CHECK-NEXT:  stx ,s
; CHECK-NEXT:  leax -4,y
; CHECK-NEXT:  stx 2,s
; CHECK-NEXT:  ldx #1
; CHECK-NEXT:  lbsr h
define void @two() "frame-pointer"="all" optsize {
entry:
  %v = alloca i16, align 1
  %w = alloca i16, align 1
  call void @h(i16 1, ptr nonnull %v, ptr nonnull %w)
  ret void
}

; A pointer returned in X, compared there and passed on in it.
; CHECK-LABEL: same:
; CHECK:       lbsr f
; CHECK-NEXT:  cmpx #100
; CHECK-NEXT:  beq
; CHECK-NOT:   tfr
; CHECK:       lbra g
define void @same() "frame-pointer"="all" optsize {
entry:
  %call = tail call ptr @f()
  %cmp = icmp eq ptr %call, inttoptr (i16 100 to ptr)
  br i1 %cmp, label %if.then, label %if.end

if.then:
  tail call void @g(ptr nonnull %call)
  br label %if.end

if.end:
  ret void
}
