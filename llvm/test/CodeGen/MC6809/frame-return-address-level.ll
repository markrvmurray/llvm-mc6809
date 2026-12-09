; RUN: not llc -mtriple=mc6809 %s -o /dev/null 2>&1 | FileCheck %s

; Only the current function's frame and return address are known: a
; function keeps no link to its caller's frame. clang refuses a level other
; than 0 with the line it is on; from IR it is refused here, by name.

; CHECK: in function deep_return {{.*}}: llvm.returnaddress with a level other than 0: only the current function's is known
define ptr @deep_return() {
  %r = call ptr @llvm.returnaddress(i32 1)
  ret ptr %r
}

; CHECK: in function deep_frame {{.*}}: llvm.frameaddress with a level other than 0: only the current function's is known
define ptr @deep_frame() {
  %r = call ptr @llvm.frameaddress.p0(i32 3)
  ret ptr %r
}

declare ptr @llvm.returnaddress(i32)
declare ptr @llvm.frameaddress.p0(i32)
