/* lldb-memory-registers.c — values kept in the compiler's direct-page
 * registers, for the lldb memory-register test.
 *
 * At -O1 mix has more live values than the processor has registers, so
 * some of them live in __rs0..__rs3.  outer keeps n in one of them until
 * it calls mix, which reuses that register.  The exit status the runtime
 * reports is always 0 (halt clears A); what the program computes is checked
 * through the debugger instead.
 */

volatile unsigned sink;
unsigned char buf[] = "hello, world";

__attribute__((noinline)) unsigned mix(unsigned char *p, unsigned n,
                                       unsigned k) {
  unsigned a = 1, b = 0, c = k, d = n ^ k;
  for (unsigned i = 0; i < n; i++) {
    a += p[i]; b += a; c ^= b + i; d += c >> 3;
  }
  return a ^ b ^ c ^ d;
}

__attribute__((noinline)) unsigned outer(unsigned char *p, unsigned n) {
  unsigned s = 3, t = 0;
  for (unsigned i = 0; i < n; i++) { s += p[i] * 3; t ^= s + i; }
  unsigned r = mix(p, n, s ^ t);
  return r + 1;
}

void test_main(void) { sink = outer(buf, 12); }
