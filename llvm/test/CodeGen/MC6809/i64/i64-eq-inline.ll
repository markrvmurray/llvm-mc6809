; RUN: llc -mtriple=mc6809 -O2 < %s | FileCheck %s
; RUN: llc -mtriple=mc6809 -mcpu=hd6309 -O2 < %s | FileCheck %s --check-prefix=HD

; A long long tested for equality is the OR of its four words' differences,
; on either processor; a word compared with zero takes no XOR. The ordered
; compares are still calls.

; CHECK-LABEL: eq_zero:
; CHECK-NOT: __ucmpdi2
; CHECK: ldd 6,s
; CHECK-NEXT: orb 9,s
; CHECK-NEXT: ora 8,s
; CHECK-NEXT: orb 5,s
; CHECK-NEXT: ora 4,s
; CHECK-NEXT: orb 3,s
; CHECK-NEXT: ora 2,s
; CHECK: rts
; HD-LABEL: eq_zero:
; HD-NOT: __ucmpdi2
; HD: ldq 6,s
; HD-NEXT: ord 8,s
; HD-NEXT: ord 4,s
; HD-NEXT: ord 2,s
; HD: rts
define i1 @eq_zero(i64 %x) {
  %c = icmp eq i64 %x, 0
  ret i1 %c
}

; CHECK-LABEL: ne_var:
; CHECK-NOT: __ucmpdi2
; CHECK: rts
; HD-LABEL: ne_var:
; HD-NOT: __ucmpdi2
; HD: rts
define i1 @ne_var(i64 %a, i64 %b) {
  %c = icmp ne i64 %a, %b
  ret i1 %c
}

; CHECK-LABEL: ult_var:
; CHECK: lbsr __ucmpdi2
; HD-LABEL: ult_var:
; HD: lbsr __ucmpdi2
define i1 @ult_var(i64 %a, i64 %b) {
  %c = icmp ult i64 %a, %b
  ret i1 %c
}
