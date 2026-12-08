// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
// CFLAGS: -Os -fno-builtin
//
// The same arrays with the optimiser on: the frame pointer is still Y, and
// what the functions keep in registers has one index register to share.
//
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
#include "variable-length-array.c"
