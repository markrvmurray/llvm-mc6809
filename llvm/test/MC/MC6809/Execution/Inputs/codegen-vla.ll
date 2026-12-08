; Functions with variable-length arrays, for codegen-vla.s: from
; clang -O1 -Xclang -disable-llvm-passes, then opt -passes=sroa,simplifycfg,
; so every scope still saves the stack pointer on the way in and puts it back
; on the way out, the one before a return included.
;
;   unsigned whole(unsigned n) {
;     unsigned char b[n]; unsigned s = 0;
;     fill(b, n);
;     for (unsigned i = 0; i < n; i++) s += b[i];
;     return s;
;   }
;   unsigned churn(unsigned rounds, unsigned size) {
;     unsigned s = 0;
;     for (unsigned r = 0; r < rounds; r++) {
;       unsigned char b[size];
;       fill(b, size);
;       s += b[size - 1];
;     }
;     return s;
;   }
;   unsigned nested(unsigned n) {
;     unsigned char a[n]; unsigned s = 0;
;     fill(a, n);
;     for (unsigned i = 1; i < 4; i++) {
;       unsigned char b[n + i];
;       fill(b, n + i);
;       s += b[n + i - 1];
;     }
;     return s + a[0] + a[n - 1];
;   }
;   unsigned args(unsigned n, unsigned x, unsigned y) {
;     unsigned r = 0;
;     for (unsigned i = 0; i < 3; i++) {
;       unsigned char b[n];
;       fill(b, n);
;       r += four(x, y, b[0], b[n - 1]);
;     }
;     return r;
;   }

target triple = "mc6809-unknown-unknown"

define i16 @whole(i16 %n) {
entry:
  %0 = call ptr @llvm.stacksave.p0()
  %vla = alloca i8, i16 %n, align 1
  call void @fill(ptr %vla, i16 %n)
  br label %for.cond

for.cond:
  %s.0 = phi i16 [ 0, %entry ], [ %add, %for.body ]
  %i.0 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %cmp = icmp ult i16 %i.0, %n
  br i1 %cmp, label %for.body, label %for.end

for.body:
  %arrayidx = getelementptr inbounds nuw i8, ptr %vla, i16 %i.0
  %1 = load i8, ptr %arrayidx, align 1
  %conv = zext i8 %1 to i16
  %add = add i16 %s.0, %conv
  %inc = add i16 %i.0, 1
  br label %for.cond

for.end:
  call void @llvm.stackrestore.p0(ptr %0)
  ret i16 %s.0
}

declare ptr @llvm.stacksave.p0()

declare void @fill(ptr, i16)

declare void @llvm.stackrestore.p0(ptr)

define i16 @churn(i16 %rounds, i16 %size) {
entry:
  br label %for.cond

for.cond:
  %r.0 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %s.0 = phi i16 [ 0, %entry ], [ %add, %for.body ]
  %cmp = icmp ult i16 %r.0, %rounds
  br i1 %cmp, label %for.body, label %for.end

for.body:
  %0 = call ptr @llvm.stacksave.p0()
  %vla = alloca i8, i16 %size, align 1
  call void @fill(ptr %vla, i16 %size)
  %sub = sub i16 %size, 1
  %arrayidx = getelementptr inbounds nuw i8, ptr %vla, i16 %sub
  %1 = load i8, ptr %arrayidx, align 1
  %conv = zext i8 %1 to i16
  %add = add i16 %s.0, %conv
  call void @llvm.stackrestore.p0(ptr %0)
  %inc = add i16 %r.0, 1
  br label %for.cond

for.end:
  ret i16 %s.0
}

define i16 @nested(i16 %n) {
entry:
  %0 = call ptr @llvm.stacksave.p0()
  %vla = alloca i8, i16 %n, align 1
  call void @fill(ptr %vla, i16 %n)
  br label %for.cond

for.cond:
  %i.0 = phi i16 [ 1, %entry ], [ %inc, %for.body ]
  %s.0 = phi i16 [ 0, %entry ], [ %add5, %for.body ]
  %cmp = icmp ult i16 %i.0, 4
  br i1 %cmp, label %for.body, label %for.end

for.body:
  %add = add i16 %n, %i.0
  %1 = call ptr @llvm.stacksave.p0()
  %vla2 = alloca i8, i16 %add, align 1
  %add3 = add i16 %n, %i.0
  call void @fill(ptr %vla2, i16 %add3)
  %add4 = add i16 %n, %i.0
  %sub = sub i16 %add4, 1
  %arrayidx = getelementptr inbounds nuw i8, ptr %vla2, i16 %sub
  %2 = load i8, ptr %arrayidx, align 1
  %conv = zext i8 %2 to i16
  %add5 = add i16 %s.0, %conv
  call void @llvm.stackrestore.p0(ptr %1)
  %inc = add i16 %i.0, 1
  br label %for.cond

for.end:
  %arrayidx6 = getelementptr inbounds i8, ptr %vla, i16 0
  %3 = load i8, ptr %arrayidx6, align 1
  %conv7 = zext i8 %3 to i16
  %add8 = add i16 %s.0, %conv7
  %sub9 = sub i16 %n, 1
  %arrayidx10 = getelementptr inbounds nuw i8, ptr %vla, i16 %sub9
  %4 = load i8, ptr %arrayidx10, align 1
  %conv11 = zext i8 %4 to i16
  %add12 = add i16 %add8, %conv11
  call void @llvm.stackrestore.p0(ptr %0)
  ret i16 %add12
}

define i16 @args(i16 %n, i16 %x, i16 %y) {
entry:
  br label %for.cond

for.cond:
  %i.0 = phi i16 [ 0, %entry ], [ %inc, %for.body ]
  %r.0 = phi i16 [ 0, %entry ], [ %add, %for.body ]
  %cmp = icmp ult i16 %i.0, 3
  br i1 %cmp, label %for.body, label %for.end

for.body:
  %0 = call ptr @llvm.stacksave.p0()
  %vla = alloca i8, i16 %n, align 1
  call void @fill(ptr %vla, i16 %n)
  %arrayidx = getelementptr inbounds i8, ptr %vla, i16 0
  %1 = load i8, ptr %arrayidx, align 1
  %conv = zext i8 %1 to i16
  %sub = sub i16 %n, 1
  %arrayidx1 = getelementptr inbounds nuw i8, ptr %vla, i16 %sub
  %2 = load i8, ptr %arrayidx1, align 1
  %conv2 = zext i8 %2 to i16
  %call = call i16 @four(i16 %x, i16 %y, i16 %conv, i16 %conv2)
  %add = add i16 %r.0, %call
  call void @llvm.stackrestore.p0(ptr %0)
  %inc = add i16 %i.0, 1
  br label %for.cond

for.end:
  ret i16 %r.0
}

declare i16 @four(i16, i16, i16, i16)
