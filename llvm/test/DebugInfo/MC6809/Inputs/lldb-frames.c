/* lldb-frames.c — a three-deep call chain for the lldb gdb-remote test.
 *
 * At -O0 each function keeps a frame and its locals in memory, so the
 * debugger has something to show in every frame.  The exit status the
 * runtime reports is always 0 (halt clears A); what the program computes
 * is checked through the debugger instead.
 */

volatile int sink;

__attribute__((noinline)) int leaf(int a) {
  int tripled = a + a + a;
  sink = tripled;
  return tripled;
}

__attribute__((noinline)) int middle(int a) {
  int t = leaf(a + 1);
  return t + a;
}

void test_main(void) { sink = middle(4); }
