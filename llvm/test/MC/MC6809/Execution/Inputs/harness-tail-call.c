/*
 * harness-tail-call.c — C test driver for codegen-tail-call.ll: calls in
 * tail position made as jumps.
 */

#include "harness-common.h"

extern unsigned int steps;
extern unsigned int is_even(unsigned int n, unsigned int tag);
extern unsigned int is_odd(unsigned int n, unsigned int tag);
extern unsigned int framed(unsigned int x, unsigned char k);
extern unsigned int forward(unsigned long l, unsigned int w, unsigned char b);

__attribute__((noinline)) unsigned int scale(unsigned int v, unsigned char k) {
    return v * k;
}

__attribute__((noinline)) void fill(unsigned int *p, unsigned int x) {
    unsigned char i;
    for (i = 0; i < 6; i++)
        p[i] = x + i;
}

__attribute__((noinline)) unsigned int mix(unsigned long l, unsigned int w, unsigned char b) {
    return (unsigned int)(l >> 16) + (unsigned int)l + w + b;
}

extern unsigned long long_forward(unsigned long l, unsigned int w);
extern int quotient(int a, int b);

__attribute__((noinline)) unsigned long widen(unsigned long l, unsigned int w) {
    return l * 3 + w;
}

struct object {
    unsigned int base;
    unsigned int spare;
    unsigned int (*op)(struct object *, unsigned int);
};

extern unsigned int pick(unsigned int (*f)(unsigned char), unsigned char k);
extern unsigned int apply(unsigned int v, unsigned int (*f)(unsigned int));
extern unsigned int apply_framed(unsigned int v, unsigned int (*f)(unsigned int));
extern unsigned int dispatch(struct object *o, unsigned int n);
extern unsigned int (*hook)(unsigned int, unsigned char);
extern unsigned int (*hook1)(unsigned int);
extern unsigned int through_hook(unsigned int v, unsigned char k);
extern unsigned int noted(unsigned int v);
extern unsigned int by_index(unsigned int i);
extern unsigned int ping(unsigned int n, unsigned int a, unsigned int b);
extern unsigned int bytes_exchanged(unsigned char a, unsigned char b, unsigned char c);
extern unsigned int long_bumped(unsigned int x, unsigned long l);

__attribute__((noinline)) unsigned int bytes3(unsigned char a, unsigned char b, unsigned char c) {
    return ((unsigned int)a << 8) | (((unsigned int)b << 4) ^ c);
}

__attribute__((noinline)) unsigned int gli(unsigned long l, unsigned int w) {
    return (unsigned int)(l >> 16) + (unsigned int)l + w;
}
extern unsigned int if_hooked(unsigned int v);

__attribute__((noinline)) unsigned int square(unsigned char k) {
    return (unsigned int)k * k;
}

__attribute__((noinline)) unsigned int negate(unsigned int v) {
    return -v;
}

__attribute__((noinline)) unsigned int offset(struct object *o, unsigned int n) {
    return o->base + n;
}

__attribute__((noinline)) static unsigned int op0(void) { return 0x0A00; }
__attribute__((noinline)) static unsigned int op1(void) { return 0x0B11; }
__attribute__((noinline)) static unsigned int op2(void) { return 0x0C22; }

unsigned int (*ops[3])(void) = { op0, op1, op2 };

static struct object thing = { 0x4000, 0, offset };

void test_main(void) {
    h_putx(is_even(20000, 0xBEEF)); h_putnl();  /* CHECK: BEEF */
    h_putx(steps); h_putnl();                   /* CHECK-NEXT: 4E20 */
    h_putx(is_even(19999, 0xBEEF)); h_putnl();  /* CHECK-NEXT: 0000 */
    h_putx(is_odd(3, 0x1234)); h_putnl();       /* CHECK-NEXT: 1234 */

    /* buf[5] = 0x100 + 5; (0x105 + 0x100) * 3 = 0x60F */
    h_putx(framed(0x100, 3)); h_putnl();        /* CHECK-NEXT: 060F */

    /* 0x1000 + 0x0200 + 0x0030 + (4 + 1) = 0x1235 */
    h_putx(forward(0x10000200UL, 0x30, 4)); h_putnl();  /* CHECK-NEXT: 1235 */

    /* 0x00012345 * 3 + 0x11 = 0x000369E0 */
    h_putlong(long_forward(0x00012345UL, 0x11)); h_putnl();  /* CHECK-NEXT: 000369E0 */

    h_putx(quotient(-1000, 7)); h_putnl();      /* CHECK-NEXT: FF72 */

    h_putx(pick(square, 12)); h_putnl();        /* CHECK-NEXT: 0090 */
    h_putx(apply(0x1234, negate)); h_putnl();   /* CHECK-NEXT: EDCC */

    /* buf[5] = 0x100 + 5; -0x105 = 0xFEFB */
    h_putx(apply_framed(0x100, negate)); h_putnl();  /* CHECK-NEXT: FEFB */
    h_putx(dispatch(&thing, 0x0321)); h_putnl();     /* CHECK-NEXT: 4321 */

    hook = scale;
    h_putx(through_hook(0x0111, 3)); h_putnl();      /* CHECK-NEXT: 0333 */
    hook1 = negate;
    h_putx(noted(0x0FFF)); h_putnl();                /* CHECK-NEXT: F001 */
    h_putx(steps); h_putnl();                        /* CHECK-NEXT: 0FFF */

    h_putx(by_index(0)); h_putnl();                  /* CHECK-NEXT: 0A00 */
    h_putx(by_index(2)); h_putnl();                  /* CHECK-NEXT: 0C22 */
    h_putx(if_hooked(0x0100)); h_putnl();            /* CHECK-NEXT: FF00 */
    hook1 = 0;
    h_putx(if_hooked(0x0100)); h_putnl();            /* CHECK-NEXT: 0000 */

    h_putx(ping(20000, 0x1000, 0x0200)); h_putnl();  /* CHECK-NEXT: AA40 */
    h_putx(ping(19999, 0x1000, 0x0200)); h_putnl();  /* CHECK-NEXT: AE3D */
    h_putx(bytes_exchanged(0x12, 0x34, 0x56)); h_putnl();      /* CHECK-NEXT: 1754 */
    h_putx(long_bumped(0x0011, 0x00012345UL)); h_putnl();      /* CHECK-NEXT: 2359 */
}
