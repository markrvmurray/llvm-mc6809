// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
// CFLAGS: -Os -fno-builtin -fno-omit-frame-pointer
//
// A frame pointer in every function, asked for: each of them, not only the
// ones with a variable-length array, has Y for its frame and X for
// everything else.
//
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
#include "variable-length-array.c"
