; LLVM IR for the stack-protector execution test. Every function is `sspreq`:
; it keeps a copy of __stack_chk_guard between its locals and what was pushed
; on the way in, and calls __stack_chk_fail if the copy has changed by the
; time it returns.

@visit = external global ptr

; Clears an 8-byte buffer, copies n bytes into it and adds the 8 up. With n
; above 8 the copy runs on into the guard.
define i16 @copy_sum(ptr %src, i16 %n) #0 {
entry:
  %buf = alloca [8 x i8], align 1
  br label %clear

clear:
  %i = phi i16 [ 0, %entry ], [ %i.next, %clear ]
  %c = getelementptr i8, ptr %buf, i16 %i
  store volatile i8 0, ptr %c, align 1
  %i.next = add nuw nsw i16 %i, 1
  %cleared = icmp eq i16 %i.next, 8
  br i1 %cleared, label %copy.test, label %clear

copy.test:
  %none = icmp eq i16 %n, 0
  br i1 %none, label %sum, label %copy

copy:
  %j = phi i16 [ %j.next, %copy ], [ 0, %copy.test ]
  %from = getelementptr inbounds nuw i8, ptr %src, i16 %j
  %byte = load i8, ptr %from, align 1
  %to = getelementptr i8, ptr %buf, i16 %j
  store volatile i8 %byte, ptr %to, align 1
  %j.next = add nuw i16 %j, 1
  %copied = icmp eq i16 %j.next, %n
  br i1 %copied, label %sum, label %copy

sum:
  %s = phi i16 [ %s.next, %sum ], [ 0, %copy.test ], [ 0, %copy ]
  %k = phi i16 [ %k.next, %sum ], [ 0, %copy.test ], [ 0, %copy ]
  %at = getelementptr i8, ptr %buf, i16 %k
  %v = load volatile i8, ptr %at, align 1
  %wide = zext i8 %v to i16
  %s.next = add i16 %s, %wide
  %k.next = add nuw nsw i16 %k, 1
  %summed = icmp eq i16 %k.next, 8
  br i1 %summed, label %done, label %sum

done:
  ret i16 %s.next
}

; Arguments on the stack lie beyond the guard and what was pushed, and the
; long result goes through a pointer the caller passed.
define i32 @mix(i32 %a, i16 %w, i8 zeroext %b) #0 {
entry:
  %buf = alloca [4 x i8], align 1
  %f = load ptr, ptr @visit, align 1
  call void %f(ptr nonnull %buf)
  %w32 = zext i16 %w to i32
  %t0 = add i32 %a, %w32
  %b32 = zext i8 %b to i32
  %t1 = add i32 %t0, %b32
  %first = load i8, ptr %buf, align 1
  %f32 = zext i8 %first to i32
  %t2 = add i32 %t1, %f32
  ret i32 %t2
}

; Hands its buffer to a function that may do anything, the guard included.
define i16 @held(i16 %x) #0 {
entry:
  %buf = alloca [8 x i8], align 1
  %f = load ptr, ptr @visit, align 1
  call void %f(ptr nonnull %buf)
  %second = getelementptr inbounds nuw i8, ptr %buf, i16 1
  %v = load i8, ptr %second, align 1
  %wide = zext i8 %v to i16
  %r = add i16 %x, %wide
  ret i16 %r
}

; A byte comes back in B, which the test of the guard must leave alone.
define zeroext i8 @third(i16 %x) #0 {
entry:
  %buf = alloca [8 x i8], align 1
  %f = load ptr, ptr @visit, align 1
  call void %f(ptr nonnull %buf)
  %low = trunc i16 %x to i8
  %first = load i8, ptr %buf, align 1
  %r = xor i8 %low, %first
  ret i8 %r
}

; No locals at all: the guard is the whole frame.
define i16 @plain(i16 %x) #0 {
entry:
  %r = mul i16 %x, 3
  ret i16 %r
}

attributes #0 = { nounwind sspreq }
