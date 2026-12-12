/* lldb-hd6309-registers.c — values kept in the 6309's own registers, for
 * the lldb 6309 register test.
 *
 * At -O1 for the 6309, total keeps its long sum in Q, and wsum its loop
 * counter in W.  The exit status the runtime reports is always 0 (halt
 * clears A); what the program computes is checked through the debugger.
 */

volatile long sink;
long vals[] = { 100000, 23456, -7, 40000, 5 };
unsigned ws[] = { 1, 2, 3, 400, 5000 };

__attribute__((noinline)) long total(const long *p, unsigned n) {
  long s = 1;
  for (unsigned i = 0; i < n; i++)
    s += p[i] * 3;
  return s;
}

__attribute__((noinline)) unsigned wsum(const unsigned *p, unsigned n) {
  unsigned a = 7, b = 0;
  for (unsigned i = 0; i < n; i++) { a += p[i]; b ^= a + i; }
  return a ^ b;
}

void test_main(void) { sink = total(vals, 5); sink += wsum(ws, 5); }
