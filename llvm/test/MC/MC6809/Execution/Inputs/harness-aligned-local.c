/* Harness for codegen-aligned-local.ll. */
#include "harness-common.h"

extern unsigned walk(unsigned n);
extern void store_through(int **pp, int *q);

int *keep;
static int v[2];
static int *slot;
static unsigned low_bits;   /* every address bit an aligned local had set */
static unsigned seen;

void sink(void *p) { (void)p; }
void sink8(void *p) { low_bits |= (unsigned)p & 7; seen++; }
void sink256(void *p) { low_bits |= (unsigned)p & 255; seen++; }

void test_main(void) {
    /* Nine levels, each moving S by an odd amount, so that S is not a
       multiple of anything on the way down. */
    h_putx(walk(8));           h_putnl();
    store_through(&slot, v);
    h_putx(slot == v);         h_putnl();
    h_putx(keep == v + 1);     h_putnl();
    h_putx(seen);              h_putnl();   /* 9 + 9 + 1 aligned locals */
    h_putx(low_bits);          h_putnl();
}
