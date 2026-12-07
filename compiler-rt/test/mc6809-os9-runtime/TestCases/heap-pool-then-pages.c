// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
// CFLAGS: -fno-builtin
//
// The heap is the static pool and then the pages the kernel grants past the
// data area, and neither is given up.  A request goes to the region in use
// when it fits, to the other when it fits there, and asks the kernel only
// when it fits in neither -- so a request that cannot be met, or one too
// big for what is left of the pool, strands nothing: what is left of the
// pool still serves later requests that fit it.
//
// OS9: first=pool failed=yes tail=pool+1000 pages=outside next=adjoins
#include <os9.h>

extern char *__os9_data_base;
extern unsigned __os9_pool_off;
extern unsigned __os9_pool_len;
extern void *__os9_sbrk(unsigned);

static void put(const char *s) {
  int n = 0;
  while (s[n] != 0)
    n++;
  _os_write(1, s, &n);
}

int main(void) {
  char *pool = __os9_data_base + __os9_pool_off;
  char *pool_end = pool + __os9_pool_len;
  pool += (unsigned)pool & 1;

  // Most of the 1 KB pool.
  char *a = __os9_sbrk(1000);
  put("first=");
  put(a >= pool && a + 1000 <= pool_end ? "pool" : "ELSEWHERE");

  // More than the 64K space holds: refused, and nothing moves.
  put(" failed=");
  put(__os9_sbrk(0xF000) == (void *)-1 ? "yes" : "NO");

  // Fits what is left of the pool, and gets it.
  char *t = __os9_sbrk(8);
  put(" tail=");
  put(t == a + 1000 ? "pool+1000" : "LOST");

  // Fits no longer: the pages, outside the pool.
  char *b = __os9_sbrk(100);
  put(" pages=");
  put(b != (char *)-1 && (b + 100 <= pool || b >= pool_end) ? "outside" : "NO");

  // And the pages are the region in use: the next request adjoins.
  char *c = __os9_sbrk(16);
  put(" next=");
  put(c == b + 100 ? "adjoins" : "APART");
  put("\r");
  return 0;
}
