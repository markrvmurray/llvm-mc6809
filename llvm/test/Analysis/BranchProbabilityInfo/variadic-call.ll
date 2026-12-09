; RUN: opt < %s -passes='print<branch-prob>' -disable-output 2>&1 | FileCheck %s

; A call to a variadic function on one side of a branch is a message being
; printed, and that side is the unlikely one.

declare void @report(ptr, ...)
declare void @work(i32)

; CHECK-LABEL: for function 'message':
; CHECK: edge %entry -> %then probability is 0x1c000000 / 0x80000000 = 21.88%
; CHECK: edge %entry -> %end probability is 0x64000000 / 0x80000000 = 78.12%
define void @message(i32 %a, i32 %b) {
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %then, label %end

then:
  call void (ptr, ...) @report(ptr null, i32 %a)
  br label %end

end:
  ret void
}

; The call decides, where the comparison with zero alone would have made the
; message the likely side.
; CHECK-LABEL: for function 'message_if_not_zero':
; CHECK: edge %entry -> %then probability is 0x1c000000 / 0x80000000 = 21.88%
; CHECK: edge %entry -> %end probability is 0x64000000 / 0x80000000 = 78.12%
define void @message_if_not_zero(i32 %a) {
entry:
  %c = icmp ne i32 %a, 0
  br i1 %c, label %then, label %end

then:
  call void (ptr, ...) @report(ptr null, i32 %a)
  br label %end

end:
  ret void
}

; Called through a pointer, the function is variadic all the same.
; CHECK-LABEL: for function 'message_indirect':
; CHECK: edge %entry -> %end probability is 0x64000000 / 0x80000000 = 78.12%
; CHECK: edge %entry -> %else probability is 0x1c000000 / 0x80000000 = 21.88%
define void @message_indirect(ptr %f, i32 %a, i32 %b) {
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %end, label %else

else:
  call void (ptr, ...) %f(ptr null, i32 %a)
  br label %end

end:
  ret void
}

; A call to any other function says nothing: it may be the work of the loop.
; CHECK-LABEL: for function 'not_variadic':
; CHECK: edge %entry -> %then probability is 0x40000000 / 0x80000000 = 50.00%
; CHECK: edge %entry -> %end probability is 0x40000000 / 0x80000000 = 50.00%
define void @not_variadic(i32 %a, i32 %b) {
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %then, label %end

then:
  call void @work(i32 %a)
  br label %end

end:
  ret void
}

; A message on both sides says nothing.
; CHECK-LABEL: for function 'both_sides':
; CHECK: edge %entry -> %then probability is 0x40000000 / 0x80000000 = 50.00%
; CHECK: edge %entry -> %else probability is 0x40000000 / 0x80000000 = 50.00%
define void @both_sides(i32 %a, i32 %b) {
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %then, label %else

then:
  call void (ptr, ...) @report(ptr null, i32 %a)
  br label %end

else:
  call void (ptr, ...) @report(ptr null, i32 %b)
  br label %end

end:
  ret void
}

; Nor does a message printed whichever way the branch goes.
; CHECK-LABEL: for function 'either_way':
; CHECK: edge %entry -> %then probability is 0x40000000 / 0x80000000 = 50.00%
; CHECK: edge %entry -> %end probability is 0x40000000 / 0x80000000 = 50.00%
define void @either_way(i32 %a, i32 %b) {
entry:
  %c = icmp ult i32 %a, %b
  br i1 %c, label %then, label %end

then:
  call void @work(i32 %a)
  br label %end

end:
  call void (ptr, ...) @report(ptr null, i32 %b)
  ret void
}

; A loop that prints on every pass still goes round.
; CHECK-LABEL: for function 'printing_loop':
; CHECK: edge %loop -> %loop probability is 0x7c000000 / 0x80000000 = 96.88%
; CHECK: edge %loop -> %exit probability is 0x04000000 / 0x80000000 = 3.12%
define void @printing_loop(i32 %n) {
entry:
  br label %loop

loop:
  %i = phi i32 [ 0, %entry ], [ %next, %loop ]
  call void (ptr, ...) @report(ptr null, i32 %i)
  %next = add i32 %i, 1
  %c = icmp ult i32 %next, %n
  br i1 %c, label %loop, label %exit

exit:
  ret void
}
