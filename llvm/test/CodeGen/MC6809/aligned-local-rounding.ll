; RUN: llc -mtriple=mc6809 -O0 -stop-after=mc6809-aligned-locals %s -o - | FileCheck %s
; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-aligned-locals %s -o - | FileCheck %s

; What the aligned-locals pass does to the IR, at every level. A local with
; an alignment becomes a byte array that much longer less one, unaligned,
; and its address the array's last spare byte rounded down. Every use takes
; the rounded address but a lifetime marker, which names the stack object.
; A local with no alignment, and one whose size is known only at run time,
; are left as they were.

declare void @use(ptr)

define void @one(i16 %n) {
; CHECK-LABEL: define void @one(
; CHECK:       %buf.room = alloca [12 x i8], align 1
; CHECK-NEXT:  [[LAST:%.*]] = getelementptr inbounds i8, ptr %buf.room, i16 7
; CHECK-NEXT:  %buf = call ptr @llvm.ptrmask.p0.i16(ptr [[LAST]], i16 -8)
; CHECK-NEXT:  %plain = alloca [5 x i8], align 1
; CHECK-NEXT:  call void @llvm.lifetime.start.p0(ptr %buf.room)
; CHECK-NEXT:  call void @use(ptr %buf)
; CHECK-NEXT:  store i8 1, ptr %buf, align 8
; CHECK-NEXT:  call void @use(ptr %plain)
; CHECK-NEXT:  call void @llvm.lifetime.end.p0(ptr %buf.room)
; CHECK-NEXT:  %vla = alloca i8, i16 %n, align 4
; CHECK-NEXT:  call void @use(ptr %vla)
entry:
  %buf = alloca [5 x i8], align 8
  %plain = alloca [5 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr %buf)
  call void @use(ptr %buf)
  store i8 1, ptr %buf, align 8
  call void @use(ptr %plain)
  call void @llvm.lifetime.end.p0(ptr %buf)
  %vla = alloca i8, i16 %n, align 4
  call void @use(ptr %vla)
  ret void
}

define void @wide() {
; CHECK-LABEL: define void @wide(
; CHECK:       %z.room = alloca [513 x i8], align 1
; CHECK-NEXT:  [[LAST:%.*]] = getelementptr inbounds i8, ptr %z.room, i16 511
; CHECK-NEXT:  %z = call ptr @llvm.ptrmask.p0.i16(ptr [[LAST]], i16 -512)
entry:
  %z = alloca i16, align 512
  call void @use(ptr %z)
  ret void
}
