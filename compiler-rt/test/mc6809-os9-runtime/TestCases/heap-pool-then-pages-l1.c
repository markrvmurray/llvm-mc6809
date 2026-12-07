// REQUIRES: mc6809-os9-runtime, nitros9-l1
// RUN: %run_os9_case %s OS9
// LEVEL: 1
// CFLAGS: -fno-builtin
//
// The same at Level 1, where the pages are room in the one 64K space the
// whole system shares.
//
// OS9: first=pool failed=yes tail=pool+1000 pages=outside next=adjoins
#include "heap-pool-then-pages.c"
