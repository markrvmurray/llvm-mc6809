; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809-unknown-os9 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,O2
; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809-unknown-os9 -O0 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -global-isel -global-isel-abort=1 -mtriple=mc6809-unknown-os9 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s --check-prefixes=CHECK,H63

; On OS-9 U is the base of the process's data, so the frame pointer is Y. A
; function has one when it needs one (a variable-sized object) or is asked
; to ("frame-pointer"="all", which clang emits for -fno-omit-frame-pointer),
; and is then left with X as its only index register: what would have used
; two is done with one.

target triple = "mc6809-unknown-os9"

declare void @take(ptr, i16)
declare void @take_two(ptr, ptr)

; A variable-sized object: Y holds the frame, and S, which the object moved
; by an amount known only at run time, is put back from it.
; CHECK-LABEL: dynamic:
; CHECK:       pshs y
; CHECK-NEXT:  {{tfr s,y|leay ,s}}
; CHECK:       lbsr take
; CHECK:       {{tfr y,s|leas ,y}}
; CHECK-NEXT:  puls y
define void @dynamic(i16 %n) {
  %buf = alloca i8, i16 %n
  call void @take(ptr %buf, i16 %n)
  ret void
}

; Asked for one: the locals are addressed from Y.
; Y is pushed first and points at the caller's Y, with the return address
; next to it; the frame is allocated after that, the area for the stack
; argument with it, and given up by `leas ,y`.
; CHECK-LABEL: asked:
; CHECK:       pshs y
; CHECK-NEXT:  {{tfr s,y|leay ,s}}
; CHECK-NEXT:  leas -10,s
; CHECK-NEXT:  stx ,s
; CHECK-NEXT:  leax -8,y
; CHECK-NEXT:  lbsr take
; CHECK-NEXT:  {{tfr y,s|leas ,y}}
; CHECK-NEXT:  puls y,pc
define void @asked(i16 %n) "frame-pointer"="all" {
  %buf = alloca [4 x i16]
  call void @take(ptr %buf, i16 %n)
  ret void
}

; Neither: no frame pointer, and Y is not touched.
; CHECK-LABEL: plain:
; CHECK-NOT:   y
; CHECK:       lbsr take
; CHECK-NOT:   y
; CHECK:       rts
define void @plain(i16 %n) {
  %buf = alloca [4 x i16]
  call void @take(ptr %buf, i16 %n)
  ret void
}

; A pointer stored through a pointer is `stx ,y` with two index registers.
; With one, the pointer stored goes by way of D.
; CHECK-LABEL: through_pointer:
; CHECK:       {{tfr s,y|leay ,s}}
; CHECK-NEXT:  ldd 4,y
; CHECK-NEXT:  std ,x
; CHECK-NEXT:  puls y,pc
define void @through_pointer(ptr %pp, ptr %p) "frame-pointer"="all" {
  store ptr %p, ptr %pp
  ret void
}

; A pointer compared with one in memory: in D, against the word the
; argument on the stack points at.
; O2-LABEL: same:
; O2:       leay ,s
; O2-NEXT:  tfr x,d
; O2-NEXT:  cmpd [4,y]
define i16 @same(ptr %p, ptr %q) "frame-pointer"="all" {
  %a = load ptr, ptr %q
  %c = icmp eq ptr %p, %a
  %r = zext i1 %c to i16
  ret i16 %r
}

; Two pointers that both move: each lives in a direct-page register and
; takes its turn in X. The word copied has D, and the count waits in the
; direct page (in W on the 6309): with the count in D, D was pushed and
; pulled around the load and around the store.
; O2-LABEL: copy:
; O2:       leay ,s
; O2:       ldx <__rs2
; O2-NEXT:  ldd ,x++
; O2-NEXT:  stx <__rs2
; O2-NEXT:  ldx <__rs1
; O2-NEXT:  std ,x++
; O2-NEXT:  stx <__rs1
; O2-NEXT:  ldd <__rs0
; O2-NEXT:  addd #-1
; O2-NEXT:  std <__rs0
; O2-NEXT:  bne
; H63-LABEL: copy:
; H63:      ldx <__rs1
; H63-NEXT: ldd ,x++
; H63-NEXT: stx <__rs1
; H63-NEXT: ldx <__rs0
; H63-NEXT: std ,x++
; H63-NEXT: stx <__rs0
; H63-NEXT: addw #-1
; H63-NEXT: bne
define void @copy(ptr %to, ptr %from, i16 %n) "frame-pointer"="all" {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %s = getelementptr i16, ptr %from, i16 %i
  %d = getelementptr i16, ptr %to, i16 %i
  %v = load i16, ptr %s
  store i16 %v, ptr %d
  %next = add nuw i16 %i, 1
  %more = icmp ne i16 %next, %n
  br i1 %more, label %loop, label %done

done:
  ret void
}

; Two words in flight at once, a swap: D holds one word at a time, so the
; one stored first is asked for it, and the other waits in the direct page.
; No push or pull of D; the count goes to the direct page on the 6809, to W
; on the 6309.
; CHECK-LABEL: swap:
; CHECK-NOT:   pshs d
; CHECK-NOT:   puls d
; O2:          ldx <__rs1
; O2-NEXT:     ldd ,x
; O2-NEXT:     std <__rs3
; O2-NEXT:     ldx <__rs2
; O2-NEXT:     ldd ,x
; O2-NEXT:     ldx <__rs1
; O2-NEXT:     std ,x++
; O2-NEXT:     stx <__rs1
; O2-NEXT:     ldx <__rs2
; O2-NEXT:     ldd <__rs3
; O2-NEXT:     std ,x++
; O2-NEXT:     stx <__rs2
; O2-NEXT:     ldd <__rs0
; O2-NEXT:     addd #-1
; O2-NEXT:     std <__rs0
; O2-NEXT:     bne
; H63:         ldx <__rs0
; H63-NEXT:    ldd ,x
; H63-NEXT:    std <__rs2
; H63-NEXT:    ldx <__rs1
; H63-NEXT:    ldd ,x
; H63-NEXT:    ldx <__rs0
; H63-NEXT:    std ,x++
; H63-NEXT:    stx <__rs0
; H63-NEXT:    ldx <__rs1
; H63-NEXT:    ldd <__rs2
; H63-NEXT:    std ,x++
; H63-NEXT:    stx <__rs1
; H63-NEXT:    addw #-1
; H63-NEXT:    bne
; CHECK:       .Lfunc_end
define void @swap(ptr %a, ptr %b, i16 %n) "frame-pointer"="all" {
entry:
  %z = icmp eq i16 %n, 0
  br i1 %z, label %done, label %loop

loop:
  %i = phi i16 [ 0, %entry ], [ %next, %loop ]
  %pa = getelementptr i16, ptr %a, i16 %i
  %pb = getelementptr i16, ptr %b, i16 %i
  %va = load i16, ptr %pa
  %vb = load i16, ptr %pb
  store i16 %vb, ptr %pa
  store i16 %va, ptr %pb
  %next = add nuw i16 %i, 1
  %more = icmp ne i16 %next, %n
  br i1 %more, label %loop, label %done

done:
  ret void
}

; A word moved once, outside any loop, is not asked for D either: what is
; kept across the second call stays where it was.
; O2-LABEL: once:
; O2:       addd #7
; O2-NEXT:  std <__rs1
; O2-NEXT:  ldd [4,y]
; O2-NEXT:  std [-2,y]
; O2-NEXT:  ldx <__rs1
define i16 @once(ptr %to, ptr %from, i16 %n) "frame-pointer"="all" {
  %m = call i16 @next(i16 %n)
  %k = add i16 %m, 7
  %v = load i16, ptr %from
  store i16 %v, ptr %to
  %r = call i16 @next(i16 %k)
  ret i16 %r
}

declare i16 @next(i16)

; A call through a pointer with a pointer for its first argument: the
; argument has X, so the address called is put in the frame and the call
; goes through it.
; CHECK-LABEL: indirect:
; CHECK:       {{tfr s,y|leay ,s}}
; O2-NOT:      tfr
; CHECK-DAG:   {{stx|std}} -2,y
; CHECK-DAG:   ldx 4,y
; CHECK:       jsr [-2,y]
; CHECK-NEXT:  {{tfr y,s|leas ,y}}
; CHECK-NEXT:  puls y,pc
define i16 @indirect(ptr %fn, ptr %arg) "frame-pointer"="all" {
  %r = call i16 %fn(ptr %arg)
  ret i16 %r
}

; With nothing passed in X the address called stays there.
; CHECK-LABEL: indirect_no_pointer:
; CHECK:       {{tfr s,y|leay ,s}}
; CHECK:       jsr ,x
define i16 @indirect_no_pointer(ptr %fn, i8 %arg) "frame-pointer"="all" {
  %r = call i16 %fn(i8 %arg)
  ret i16 %r
}

; Three accesses through one pointer: it stays in X for all of them.
; O2-LABEL: twice:
; O2:       leay ,s
; O2-NEXT:  ldd 2,x
; O2-NEXT:  addd ,x
; O2-NEXT:  std ,x
; O2-NEXT:  tfr d,x
define i16 @twice(ptr %p) "frame-pointer"="all" {
  %a = load i16, ptr %p
  %q = getelementptr i8, ptr %p, i16 2
  %b = load i16, ptr %q
  %s = add i16 %a, %b
  store i16 %s, ptr %p
  ret i16 %s
}

; The small objects of the frame lie nearest the frame pointer, where they
; cost no offset byte, and the arrays beyond them, whichever was declared
; first.
; O2-LABEL: ordered:
; O2:       leay ,s
; O2-NEXT:  leas -44,s
; O2-NEXT:  leax -2,y
; O2-NEXT:  stx ,s
; O2-NEXT:  leax -42,y
; O2-NEXT:  lbsr take_two
define void @ordered() "frame-pointer"="all" {
  %buf = alloca [40 x i8]
  %v = alloca i16
  call void @take_two(ptr %buf, ptr %v)
  ret void
}
