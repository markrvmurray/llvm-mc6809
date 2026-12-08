/*
 * harness-stack-protector.c — C test driver for codegen-stack-protector.ll:
 * functions that keep a guard word between their locals and their return
 * address, and check it before they return.
 *
 * __stack_chk_fail does not return, so each failure the test expects is a
 * stage: the handler prints the stage it was called in and starts the next.
 */

#include "harness-common.h"

extern unsigned int copy_sum(const unsigned char *src, unsigned int n);
extern unsigned long mix(unsigned long a, unsigned int w, unsigned char b);
extern unsigned int held(unsigned int x);
extern unsigned char third(unsigned int x);
extern unsigned int plain(unsigned int x);

/* Writing the halt device ends the run with that exit code. */
static void halt(void) {
    *(volatile unsigned char *)0xFFCC = 0;
    for (;;)
        ;
}

unsigned int __stack_chk_guard = 0xA55A;
void (*visit)(unsigned char *);

static unsigned char stage;
static const unsigned char ones[10] = { 1, 1, 1, 1, 1, 1, 1, 1, 1, 1 };

static void fill(unsigned char *buf) {
    buf[0] = 0x21;
    buf[1] = 0x43;
}

/* Changes the guard under a function that has already taken its copy. */
static void reseed(unsigned char *buf) {
    fill(buf);
    __stack_chk_guard = 0x5AA5;
}

static void after_overrun(void) {
    /* The guard is read again for the test, not kept from the way in: a
     * guard changed while the function runs no longer matches its copy. */
    visit = reseed;
    h_putx(held(0x1000)); h_putnl();            /* not reached */
}

static void after_reseed(void) {
    /* And the new guard is the one copied from now on. */
    visit = fill;
    h_putx(held(0x1000)); h_putnl();            /* CHECK-NEXT: 1043 */
    h_putx(__stack_chk_guard); h_putnl();       /* CHECK-NEXT: 5AA5 */
    halt();
}

void __stack_chk_fail(void) {
    h_putc('!'); h_puthex(stage); h_putnl();
    if (stage++ == 0)
        after_overrun();                        /* CHECK-NEXT: !00 */
    else
        after_reseed();                         /* CHECK-NEXT: !01 */
    halt();
}

void test_main(void) {
    visit = fill;

    /* Nothing overrun: each returns, with the right answer. */
    h_putx(copy_sum(ones, 5)); h_putnl();       /* CHECK: 0005 */
    h_putx(copy_sum(ones, 8)); h_putnl();       /* CHECK-NEXT: 0008 */
    h_putx(copy_sum(ones, 0)); h_putnl();       /* CHECK-NEXT: 0000 */

    /* 0x00012300 + 0x40 + 5 + 0x21 = 0x00012366 */
    h_putlong(mix(0x00012300UL, 0x40, 5)); h_putnl();  /* CHECK-NEXT: 00012366 */
    h_putx(held(0x1000)); h_putnl();            /* CHECK-NEXT: 1043 */
    h_puthex(third(0x12F0)); h_putnl();         /* CHECK-NEXT: D1 */
    h_putx(plain(0x0111)); h_putnl();           /* CHECK-NEXT: 0333 */

    /* Two bytes past the buffer is the guard, and nothing else. */
    h_putx(copy_sum(ones, 10)); h_putnl();      /* not reached */
    h_putc('?'); h_putnl();
}
