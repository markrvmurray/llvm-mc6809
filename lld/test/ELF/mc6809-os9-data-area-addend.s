# REQUIRES: mc6809

# An OS-9 data-area relocation whose addend takes the address outside its
# object resolves to the object's data-area offset plus the addend. The
# address of a loop's base one stride before an array is such a reference.
# Mapping the sum instead would put arr-18 before every region (a link
# error), and arr-2 inside the .dp.data image just before .data's, giving the
# direct-page offset $20 for code, and for the pointer word a .dp.data offset
# the CRT then adds U to.

# RUN: llvm-mc -triple=mc6809-unknown-os9 -filetype=obj %s -o %t.o
# RUN: ld.lld -T %S/Inputs/mc6809-os9-data-area.lds --os9-name=t --os9-mem=1024 \
# RUN:   %t.o -o %t.os9
# RUN: xxd -p -c 65536 %t.os9 | FileCheck %s

# arr is at data-area offset $0100 (.data starts there).
#   ldx  off16(arr-18),u  ae c9 00ee
#   ldd  off16(arr-2),u   ec c9 00fe
#   .dp.data: 00 00
#   .data:    arr 00 00, p_back -> arr-2 00 fe (kind 2 at U-offset $0102)
#   .os9_reloc: 02 0102 00
# CHECK: aec900eeecc900fe39{{[0-9a-f]*}}0000000000fe0201020{{0}}

        .text
        .globl _start
_start:
        ldx     mc6809_os9_data(arr-18),u
        ldd     mc6809_os9_data(arr-2),u
        rts

        .section .dp.data,"aw",@progbits
dpv:    .word 0

        .data
arr:    .word 0
p_back: .word arr-2
