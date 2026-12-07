// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
// CFLAGS: -fno-builtin
//
// The heap grows.  Once it has moved from the static pool to the pages past
// the data area, F$Mem extends the far end, which is where the pages are,
// so every later request adjoins the one before -- nothing moves, and
// malloc() can keep growing its last block in place.  Twenty-four 1 KB
// requests are more than the 16 KB the start-up code asks for, so the area
// has to grow at least once on the way.
//
// OS9: moved=pages adjoin=yes grew=yes
#include <os9.h>

extern char *__os9_top;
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
  // Bigger than the 1 KB pool: the pages.
  char *prev = __os9_sbrk(2048);
  put("moved=");
  char *pool = __os9_data_base + __os9_pool_off;
  put(prev != (char *)-1 &&
              (prev + 2048 <= pool || prev >= pool + __os9_pool_len)
          ? "pages"
          : "NO");

  char *top0 = __os9_top;
  int adjoin = 1;
  for (int i = 0; i < 24; i++) {
    char *p = __os9_sbrk(1024);
    if (p != prev + (i ? 1024 : 2048))
      adjoin = 0;
    prev = p;
  }
  put(" adjoin=");
  put(adjoin ? "yes" : "NO");
  put(" grew=");
  put(__os9_top > top0 ? "yes" : "NO");
  put("\n");
  return 0;
}
