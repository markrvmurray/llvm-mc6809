; RUN: llc -mtriple=mc6809 -O2 -asm-verbose=false < %s | FileCheck %s

; A loop that fills a buffer, counting down to zero. LEAX and LEAY set Z
; from their result, so a counter in X or Y is stepped and tested by
; `leax -1,x ; bne`. LEAU sets no flags: in U the counter costs a
; `cmpu #0` (4 bytes, 5 cycles) on every pass.
;
; Here q is kept across the loop in Y, r has left U by then, and the store
; pointer is the first to X. U is free, and the allocator would give it to
; the counter, both of its hinted registers being taken. The counter pays
; for U at each use and the pointer does not (`sta ,u+` is `sta ,x+`), so
; the counter takes X from the pointer, which is used less, and the pointer
; goes to U.

; CHECK-LABEL: f:
; CHECK:       ld[[C:[xy]]] #192
; CHECK:       sta ,[[P:[xyu]]]+
; CHECK-NOT:   cmpu
; CHECK:       lea[[C]] -1,[[C]]
; CHECK-NEXT:  bne

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809"
; Function Attrs: nounwind
define dso_local void @f() {
entry:
  %src = alloca [192 x i8], align 1
  call void @llvm.lifetime.start.p0(ptr nonnull %src)
  %call = tail call ptr @get()
  %call115 = tail call i16 @more(ptr noundef %call)
  %tobool.not16 = icmp eq i16 %call115, 0
  br i1 %tobool.not16, label %while.cond2.preheader, label %while.body
while.cond2.preheader:                            ; preds = %while.body, %entry
  %call317 = tail call i16 @more(ptr noundef %call)
  %tobool4.not18 = icmp eq i16 %call317, 0
  br i1 %tobool4.not18, label %while.end6, label %while.body5
while.body:                                       ; preds = %entry, %while.body
  tail call void @mid(ptr noundef %call)
  %call1 = tail call i16 @more(ptr noundef %call)
  %tobool.not = icmp eq i16 %call1, 0
  br i1 %tobool.not, label %while.cond2.preheader, label %while.body
while.body5:                                      ; preds = %while.cond2.preheader, %while.body5
  tail call void @mid(ptr noundef %call)
  %call3 = tail call i16 @more(ptr noundef %call)
  %tobool4.not = icmp eq i16 %call3, 0
  br i1 %tobool4.not, label %while.end6, label %while.body5
while.end6:                                       ; preds = %while.body5, %while.cond2.preheader
  %call7 = tail call ptr @get()
  tail call void @mid(ptr noundef %call)
  br label %for.body
for.cond.cleanup:                                 ; preds = %for.body
  call void @chk(ptr noundef %call7, ptr noundef nonnull %src)
  call void @llvm.lifetime.end.p0(ptr nonnull %src)
  ret void
for.body:                                         ; preds = %while.end6, %for.body
  %i.019 = phi i16 [ 0, %while.end6 ], [ %inc, %for.body ]
  %0 = trunc nuw i16 %i.019 to i8
  %1 = add nuw i8 %0, 10
  %conv = and i8 %1, 63
  %uglygep = getelementptr i8, ptr %src, i16 %i.019
  store i8 %conv, ptr %uglygep, align 1
  %inc = add nuw nsw i16 %i.019, 1
  %exitcond.not = icmp eq i16 %inc, 192
  br i1 %exitcond.not, label %for.cond.cleanup, label %for.body
}
; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.start.p0(ptr captures(none))
declare ptr @get()
declare i16 @more(ptr noundef)
declare void @mid(ptr noundef)
; Function Attrs: mustprogress nocallback nofree nosync nounwind willreturn memory(argmem: readwrite)
declare void @llvm.lifetime.end.p0(ptr captures(none))
declare void @chk(ptr noundef, ptr noundef)
