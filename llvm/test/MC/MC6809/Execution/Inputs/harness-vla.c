/*
 * harness-vla.c — C test driver for codegen-vla.ll: functions with
 * variable-length arrays, which move the stack pointer down by an amount
 * known only at run time and must put it back where each array's scope ends.
 *
 * fill() is handed every array. It notes where each one lies, so that an
 * array made anew each time round a loop can be seen to lie in the same
 * place every time. The stack here is 16K: the loops below ask for 60,000
 * and 64,000 bytes in all, and return only if each round gives its bytes
 * back.
 */

#include "harness-common.h"

extern unsigned int whole(unsigned int n);
extern unsigned int churn(unsigned int rounds, unsigned int size);
extern unsigned int nested(unsigned int n);
extern unsigned int args(unsigned int n, unsigned int x, unsigned int y);

static unsigned char *first;
static unsigned int moved;

/* buf[i] = i + 1 */
void fill(unsigned char *buf, unsigned int n) {
    for (unsigned int i = 0; i < n; i++)
        buf[i] = (unsigned char)(i + 1);
    if (!first)
        first = buf;
    else if (buf != first)
        moved++;
}

/* Its third and fourth arguments are passed on the stack. */
unsigned int four(unsigned int a, unsigned int b, unsigned int c,
                  unsigned int d) {
    return a + b + c + d;
}

/* How far down the stack the caller is. Not inlined: two copies in one
 * function would each have a mark of their own. */
__attribute__((noinline)) static unsigned int depth(void) {
    unsigned char mark;
    unsigned char *volatile here = &mark;
    return (unsigned int)here;
}

static void fresh(void) {
    first = 0;
    moved = 0;
}

void test_main(void) {
    unsigned int before = depth();

    /* 1 + 2 + ... + 10, and 1 + 2 + ... + 200 */
    h_putx(whole(10)); h_putnl();               /* CHECK: 0037 */
    h_putx(whole(200)); h_putnl();              /* CHECK-NEXT: 4E84 */

    /* 300 arrays of 200 bytes, each ending in 200: 60,000 bytes asked for,
     * every array in the same place. */
    fresh();
    h_putx(churn(300, 200)); h_putnl();         /* CHECK-NEXT: EA60 */
    h_putx(moved); h_putnl();                   /* CHECK-NEXT: 0000 */

    /* 1,000 of 64 bytes. */
    fresh();
    h_putx(churn(1000, 64)); h_putnl();         /* CHECK-NEXT: FA00 */
    h_putx(moved); h_putnl();                   /* CHECK-NEXT: 0000 */

    /* a[5] stays whole while arrays of 6, 7 and 8 come and go below it:
     * 6 + 7 + 8 + a[0] + a[4] = 21 + 1 + 5 */
    h_putx(nested(5)); h_putnl();               /* CHECK-NEXT: 001B */

    /* Stack arguments pushed below a live array, three times:
     * 3 * (0x100 + 0x20 + 1 + 4) */
    fresh();
    h_putx(args(4, 0x100, 0x20)); h_putnl();    /* CHECK-NEXT: 036F */
    h_putx(moved); h_putnl();                   /* CHECK-NEXT: 0000 */

    /* And the stack pointer is back where it began. */
    h_putx(depth() - before); h_putnl();        /* CHECK-NEXT: 0000 */
}
