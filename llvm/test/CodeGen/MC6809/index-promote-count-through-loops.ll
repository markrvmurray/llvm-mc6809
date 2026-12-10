; RUN: llc -mtriple=mc6809 -O2 -stop-after=mc6809-fold-bank-cross < %s | FileCheck %s --check-prefix=MIR
; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs -asm-verbose=false < %s | FileCheck %s --check-prefix=ASM
;
; picolibc's memrchr: a byte loop up to an aligned address, a word loop,
; and a byte loop over what is left. One count runs through all three, and
; each is short of accumulators (the byte loops hold the byte they look for
; in B, the word loop works in D), so the count is stepped in Y from the
; first loop to the last and never goes to the accumulator bank between
; them. When the last loop was not counted as short, because it only reads
; its byte, the count crossed to the accumulator bank after the word loop
; and was stepped in a direct-page register in the last one.

; MIR-LABEL: bb.{{[0-9]+}}.while.end35:
; MIR:         %{{[0-9]+}}:index16 = PHI
; MIR-NEXT:    %{{[0-9]+}}:index16 = PHI
; MIR-NOT:     COPY
; MIR-LABEL: bb.{{[0-9]+}}.if.end38:

; ASM-LABEL: memrchr:
; ASM:       leay -1,y
; ASM-NEXT:  ldb 12,s
; ASM-NEXT:  cmpb -1,u
; ASM-NEXT:  bne
; ASM:       leau -4,u
; ASM-NEXT:  leay -4,y
; ASM-NEXT:  cmpy #3
; ASM-NEXT:  bhi
; ASM:       cmpb ,[[P:[xu]]]
; ASM:       lea[[P]] -1,[[P]]
; ASM-NEXT:  leay -1,y
; ASM-NEXT:  bne

target datalayout = "E-p:16:8-p1:8:8-S8-m:e-i1:8-i8:8-i16:8-i32:8-i64:8-f32:8-f64:8-a:0-n8:16"
target triple = "mc6809-unknown-unknown"
define dso_local ptr @memrchr(ptr noundef %src_void, i16 noundef %c, i16 noundef %length) #0 {
entry:
  %add.ptr = getelementptr inbounds nuw i8, ptr %src_void, i16 %length
  %0 = trunc i16 %c to i8
  br label %while.cond
while.cond:                                       ; preds = %if.end, %entry
  %length.addr.0 = phi i16 [ %length, %entry ], [ %dec, %if.end ]
  %add.ptr.pn = phi ptr [ %add.ptr, %entry ], [ %src.0, %if.end ]
  %src.0 = getelementptr inbounds i8, ptr %add.ptr.pn, i16 -1
  %1 = ptrtoint ptr %add.ptr.pn to i16
  %and = and i16 %1, 3
  %tobool.not = icmp eq i16 %and, 0
  br i1 %tobool.not, label %while.end, label %while.body
while.body:                                       ; preds = %while.cond
  %tobool3.not = icmp eq i16 %length.addr.0, 0
  br i1 %tobool3.not, label %cleanup, label %if.end
if.end:                                           ; preds = %while.body
  %dec = add i16 %length.addr.0, -1
  %2 = load i8, ptr %src.0, align 1
  %cmp = icmp eq i8 %2, %0
  br i1 %cmp, label %cleanup, label %while.cond
while.end:                                        ; preds = %while.cond
  %cmp9 = icmp ult i16 %length.addr.0, 4
  br i1 %cmp9, label %if.end38, label %if.then11
if.then11:                                        ; preds = %while.end
  %conv.mask = and i16 %c, 255
  %narrow = mul nuw i16 %conv.mask, 257
  %or = zext i16 %narrow to i32
  %or17 = mul nuw i32 %or, 65537
  br label %while.body26
while.body26:                                     ; preds = %if.end32, %if.then11
  %add.ptr.pn.pn87 = phi ptr [ %add.ptr.pn, %if.then11 ], [ %asrc.088, %if.end32 ]
  %length.addr.186 = phi i16 [ %length.addr.0, %if.then11 ], [ %sub33, %if.end32 ]
  %asrc.088 = getelementptr inbounds i8, ptr %add.ptr.pn.pn87, i16 -4
  %3 = load i32, ptr %asrc.088, align 1
  %xor = xor i32 %3, %or17
  %4 = sub i32 16843008, %xor
  %5 = or i32 %4, %xor
  %6 = and i32 %5, -2139062144
  %tobool30.not = icmp eq i32 %6, -2139062144
  br i1 %tobool30.not, label %if.end32, label %while.end35
if.end32:                                         ; preds = %while.body26
  %sub33 = add i16 %length.addr.186, -4
  %cmp24 = icmp ugt i16 %sub33, 3
  br i1 %cmp24, label %while.body26, label %while.end35
while.end35:                                      ; preds = %if.end32, %while.body26
  %length.addr.1.lcssa = phi i16 [ %length.addr.186, %while.body26 ], [ %sub33, %if.end32 ]
  %add.ptr.pn.pn.lcssa = phi ptr [ %add.ptr.pn.pn87, %while.body26 ], [ %asrc.088, %if.end32 ]
  %add.ptr37 = getelementptr inbounds i8, ptr %add.ptr.pn.pn.lcssa, i16 -1
  br label %if.end38
if.end38:                                         ; preds = %while.end35, %while.end
  %length.addr.2 = phi i16 [ %length.addr.0, %while.end ], [ %length.addr.1.lcssa, %while.end35 ]
  %src.1 = phi ptr [ %src.0, %while.end ], [ %add.ptr37, %while.end35 ]
  %tobool41.not90 = icmp eq i16 %length.addr.2, 0
  br i1 %tobool41.not90, label %cleanup, label %while.body42
while.body42:                                     ; preds = %if.end48, %if.end38
  %dec4092.in = phi i16 [ %dec4092, %if.end48 ], [ %length.addr.2, %if.end38 ]
  %src.291 = phi ptr [ %incdec.ptr49, %if.end48 ], [ %src.1, %if.end38 ]
  %7 = load i8, ptr %src.291, align 1
  %cmp45 = icmp eq i8 %7, %0
  br i1 %cmp45, label %cleanup, label %if.end48
if.end48:                                         ; preds = %while.body42
  %dec4092 = add i16 %dec4092.in, -1
  %incdec.ptr49 = getelementptr inbounds i8, ptr %src.291, i16 -1
  %tobool41.not = icmp eq i16 %dec4092, 0
  br i1 %tobool41.not, label %cleanup, label %while.body42
cleanup:                                          ; preds = %if.end48, %while.body42, %if.end38, %if.end, %while.body
  %retval.0 = phi ptr [ null, %if.end38 ], [ null, %if.end48 ], [ %src.291, %while.body42 ], [ %src.0, %if.end ], [ null, %while.body ]
  ret ptr %retval.0
}
