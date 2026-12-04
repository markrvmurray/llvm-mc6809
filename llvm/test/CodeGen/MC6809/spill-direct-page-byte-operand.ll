; RUN: llc -mtriple=mc6809 -O2 -verify-machineinstrs < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 -verify-machineinstrs < %s | FileCheck %s

; A byte operand of a carry-chain operation may be given a direct-page byte
; (class ACC8_AB_DP). When the allocator spilled such a byte, the spill code
; did not know the class and stopped at "Unexpected virtual register class".
; A spilled or reloaded byte of that class is now a byte in A or B.
; From picolibc's __ftox_engine (the float-to-hex printf engine), -Os.

; CHECK-LABEL: __ftox_engine:
; CHECK:       puls {{.*}}pc

; Function Attrs: minsize nofree norecurse nosync nounwind optsize memory(argmem: write)
define dso_local range(i16 0, -32768) i16 @__ftox_engine(i32 noundef %ufi, ptr nofree noundef writeonly captures(none) initializes((4, 5)) %dtoa, i16 noundef %prec, i8 noundef zeroext %case_convert) local_unnamed_addr minsize optsize {
entry:
  %flags = getelementptr inbounds nuw i8, ptr %dtoa, i16 4
  %ufi.lobit = lshr i32 %ufi, 31
  %storemerge = trunc nuw nsw i32 %ufi.lobit to i8
  store i8 %storemerge, ptr %flags, align 1
  %shr = lshr i32 %ufi, 23
  %0 = trunc nuw nsw i32 %shr to i16
  %conv = and i16 %0, 255
  %and2 = shl i32 %ufi, 1
  %shl = and i32 %and2, 16777214
  %tobool = icmp ne i32 %shl, 0
  %tobool3 = icmp ne i16 %conv, 0
  %or.cond = select i1 %tobool, i1 true, i1 %tobool3
  br i1 %or.cond, label %if.then4, label %if.end24

if.then4:                                         ; preds = %entry
  %cmp5 = icmp eq i16 %conv, 255
  br i1 %cmp5, label %if.then7, label %if.end18

if.then7:                                         ; preds = %if.then4
  %. = select i1 %tobool, i8 8, i8 4
  %1 = or disjoint i8 %., %storemerge
  store i8 %1, ptr %flags, align 1
  br label %cleanup82

if.end18:                                         ; preds = %if.then4
  br i1 %tobool3, label %if.else21, label %if.end24

if.else21:                                        ; preds = %if.end18
  %or22 = or disjoint i32 %shl, 16777216
  %2 = add nsw i16 %conv, -127
  br label %if.end24

if.end24:                                         ; preds = %if.else21, %if.end18, %entry
  %s.1 = phi i32 [ 0, %entry ], [ %or22, %if.else21 ], [ %shl, %if.end18 ]
  %exp.1 = phi i16 [ 0, %entry ], [ %2, %if.else21 ], [ -126, %if.end18 ]
  %conv25 = sext i16 %exp.1 to i32
  store i32 %conv25, ptr %dtoa, align 1
  %cmp27 = icmp slt i16 %prec, 0
  br i1 %cmp27, label %if.end55, label %if.else30

if.else30:                                        ; preds = %if.end24
  %cmp31 = icmp samesign ugt i16 %prec, 5
  br i1 %cmp31, label %if.end55, label %if.else34

if.else34:                                        ; preds = %if.else30
  %3 = shl nuw nsw i16 %prec, 2
  %sub37 = sub nuw nsw i16 23, %3
  %sh_prom = zext nneg i16 %sub37 to i32
  %shl38 = shl nuw nsw i32 1, %sh_prom
  %shl39 = shl nuw nsw i32 2, %sh_prom
  %sub40 = add nsw i32 %shl39, -1
  %not = sub nsw i32 0, %shl39
  %and42 = and i32 %s.1, %sub40
  %cmp43 = icmp samesign ugt i32 %and42, %shl38
  br i1 %cmp43, label %if.then51, label %lor.lhs.false45

lor.lhs.false45:                                  ; preds = %if.else34
  %shl36 = sub nuw nsw i16 24, %3
  %sh_prom46 = zext nneg i16 %shl36 to i32
  %4 = shl nuw nsw i32 1, %sh_prom46
  %5 = and i32 %s.1, %4
  %cmp49.not = icmp eq i32 %5, 0
  br i1 %cmp49.not, label %if.end52, label %if.then51

if.then51:                                        ; preds = %lor.lhs.false45, %if.else34
  %add = add nuw nsw i32 %s.1, %shl38
  br label %if.end52

if.end52:                                         ; preds = %if.then51, %lor.lhs.false45
  %s.2 = phi i32 [ %add, %if.then51 ], [ %s.1, %lor.lhs.false45 ]
  %and53 = and i32 %s.2, %not
  br label %if.end55

if.end55:                                         ; preds = %if.else30, %if.end24, %if.end52
  %prec.addr.0 = phi i16 [ %prec, %if.end52 ], [ 0, %if.end24 ], [ 6, %if.else30 ]
  %s.3 = phi i32 [ %and53, %if.end52 ], [ %s.1, %if.end24 ], [ %s.1, %if.else30 ]
  %conv70 = zext i8 %case_convert to i16
  %digits = getelementptr inbounds nuw i8, ptr %dtoa, i16 5
  %invariant.op = sub i16 39, %conv70
  br label %for.cond

for.cond:                                         ; preds = %cleanup, %if.end55
  %prec.addr.1 = phi i16 [ %prec.addr.0, %if.end55 ], [ %prec.addr.3, %cleanup ]
  %s.4 = phi i32 [ %s.3, %if.end55 ], [ %shr60, %cleanup ]
  %d.0 = phi i16 [ 6, %if.end55 ], [ %dec, %cleanup ]
  %cmp56 = icmp sgt i16 %d.0, -1
  br i1 %cmp56, label %for.body, label %cleanup82

for.body:                                         ; preds = %for.cond
  %6 = trunc i32 %s.4 to i16
  %conv59 = and i16 %6, 15
  %shr60 = lshr i32 %s.4, 4
  %cmp61 = icmp eq i16 %conv59, 0
  %cmp63 = icmp sgt i16 %d.0, %prec.addr.1
  %or.cond124 = select i1 %cmp61, i1 %cmp63, i1 false
  br i1 %or.cond124, label %cleanup, label %if.end66

if.end66:                                         ; preds = %for.body
  %cmp67 = icmp samesign ugt i16 %conv59, 9
  %add74.reass.reass = add i16 %conv59, %invariant.op
  %dig.0 = select i1 %cmp67, i16 %add74.reass.reass, i16 %conv59
  %7 = trunc i16 %dig.0 to i8
  %conv77 = add i8 %7, 48
  %arrayidx = getelementptr inbounds nuw i8, ptr %digits, i16 %d.0
  store i8 %conv77, ptr %arrayidx, align 1
  %prec.addr.2 = tail call i16 @llvm.smax.i16(i16 %d.0, i16 %prec.addr.1)
  br label %cleanup

cleanup:                                          ; preds = %for.body, %if.end66
  %prec.addr.3 = phi i16 [ %prec.addr.2, %if.end66 ], [ %prec.addr.1, %for.body ]
  %dec = add nsw i16 %d.0, -1
  br label %for.cond

cleanup82:                                        ; preds = %for.cond, %if.then7
  %retval.0 = phi i16 [ 0, %if.then7 ], [ %prec.addr.1, %for.cond ]
  ret i16 %retval.0
}

; Function Attrs: nocallback nocreateundeforpoison nofree nosync nounwind speculatable willreturn memory(none)
declare i16 @llvm.smax.i16(i16, i16)



