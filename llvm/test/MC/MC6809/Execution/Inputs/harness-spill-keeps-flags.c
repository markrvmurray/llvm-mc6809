/* Harness for spill-keeps-flags.mir. */
#include "harness-common.h"

extern char pick(int x, char b);
extern char carry(unsigned x, char b);
extern char constant(int x);

/* The functions call this to have their values live across a call. */
void g(void) {}

void test_main(void) {
    /* b where x > 5, else 7: the reload of b sits between the compare and
       the branch, and each b here would send the branch the other way. */
    h_puthex((unsigned char)pick(6, (char)0x80));
    h_puthex((unsigned char)pick(5, 0x11));
    h_putnl();
    /* b + (x < 5), the carry of the compare taken across the reload of b. */
    h_puthex((unsigned char)carry(4, 0x10));
    h_puthex((unsigned char)carry(5, 0x10));
    h_putnl();
    /* 3 where x > 5, else 7: 3 is loaded again before the branch. */
    h_puthex((unsigned char)constant(-1));
    h_puthex((unsigned char)constant(6));
    h_putnl();
}
