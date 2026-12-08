// REQUIRES: mc6809-os9-runtime
// RUN: %run_os9_case %s OS9
//
// Variable-length arrays and alloca.  Both need a frame pointer, and under
// OS-9 that is Y, because U is the base of the process's data: a function
// with one has X as its only index register.  So each function here does
// with one index register something that reads better with two -- copies
// between two arrays, stores a pointer through a pointer, calls through a
// table with a pointer argument -- and the last field says that the stack
// pointer came back to where it started.
//
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
// OS9: 10FC 0300 9E12 13A1 0156 0038 F005 0145 30DF 0012ADCB same
#ifdef HOST
#include <stdio.h>
typedef unsigned short u16;
typedef unsigned int u32;
static void put(const char *s) { fputs(s, stdout); }
#else
#include <os9.h>
typedef unsigned u16;
typedef unsigned long u32;
static void put(const char *s) {
  int n = 0;
  while (s[n] != 0)
    n++;
  _os_write(1, s, &n);
}
#endif

#define NOINLINE __attribute__((noinline))

static void hex(u16 v) {
  char b[5];
  for (int i = 3; i >= 0; i--) {
    b[i] = "0123456789ABCDEF"[v & 15];
    v = (u16)(v >> 4);
  }
  b[4] = 0;
  put(b);
}

// One array, its length the argument.
NOINLINE static u16 whole(u16 n) {
  u16 a[n];
  for (u16 i = 0; i < n; i++)
    a[i] = (u16)(i * i + 1);
  u16 s = 0;
  for (u16 i = 0; i < n; i++)
    s = (u16)(s + a[i]);
  return s;
}

// An array for each turn of a loop: the stack comes back every time round.
NOINLINE static u16 churn(u16 n) {
  u16 s = 0;
  for (u16 i = 1; i <= n; i++) {
    unsigned char b[i * 8];
    for (u16 j = 0; j < i * 8; j++)
      b[j] = (unsigned char)(i + j);
    s = (u16)(s + b[i * 8 - 1] + b[0]);
  }
  return s;
}

// Two arrays and two moving pointers, one of them stepped through a pointer
// to it.
NOINLINE static u16 copy(u16 n) {
  u16 a[n], b[n];
  u16 *p = a, *q = b;
  u16 **pp = &p;
  for (u16 i = 0; i < n; i++)
    a[i] = (u16)(0x100 + i);
  while (p != a + n)
    *q++ = (u16)(*(*pp)++ ^ 0x5555);
  u16 s = 0;
  for (u16 i = 0; i < n; i++)
    s = (u16)(s * 3 + b[i]);
  return s;
}

// Arguments on the stack, from a function whose frame has no fixed size.
NOINLINE static u16 five(u16 a, u16 b, u16 c, u16 d, u16 e) { return (u16)(a + 2 * b + 3 * c + 4 * d + 5 * e); }

NOINLINE static u16 args(u16 n) {
  u16 v[n];
  for (u16 i = 0; i < n; i++)
    v[i] = (u16)(i * 7 + 3);
  return (u16)(five(v[0], v[1], v[2], v[3], v[n - 1]) + five(n, v[4], v[5], v[n - 2], v[0]) * 9);
}

// A call through a table, its first argument a pointer: the pointer goes
// in X, which leaves no register for the address called.
static u16 sum(u16 *p, u16 n) {
  u16 s = 0;
  while (n--)
    s = (u16)(s + *p++);
  return s;
}
static u16 last(u16 *p, u16 n) { return p[n - 1]; }
u16 (*table[2])(u16 *, u16) = {sum, last};

NOINLINE static u16 through(u16 n, u16 which) {
  u16 v[n];
  for (u16 i = 0; i < n; i++)
    v[i] = (u16)(i * 5 + 1);
  return table[which](v, n);
}

// alloca in a loop: nothing is given back until the function returns.
struct node {
  struct node *next;
  u16 value;
};

NOINLINE static u16 chain(u16 n) {
  struct node *head = 0;
  for (u16 i = 0; i < n; i++) {
    struct node *x = __builtin_alloca(sizeof *x);
    x->next = head;
    x->value = (u16)(i * 3 + 1);
    head = x;
  }
  u16 s = 0;
  for (struct node *x = head; x; x = x->next)
    s = (u16)(s * 2 + x->value);
  return s;
}

// A different length at every level of a recursion.
NOINLINE static u16 deep(u16 n) {
  unsigned char a[n + 1];
  a[n] = (unsigned char)n;
  if (n == 0)
    return 1;
  u16 r = deep((u16)(n - 1));
  return (u16)(r * 3 + a[n]);
}

// 32-bit elements.
NOINLINE static u32 wide(u16 n) {
  u32 v[n];
  v[0] = 1;
  for (u16 i = 1; i < n; i++)
    v[i] = v[i - 1] * 33 + i;
  return v[n - 1];
}

NOINLINE static char *depth(void) {
  char c;
  char *volatile p = &c;
  return p;
}

u16 count = 12;

int main(void) {
  char *before = depth();
  u16 n = count;
  hex(whole((u16)(n * 2))); put(" ");
  hex(churn(n)); put(" ");
  hex(copy(n)); put(" ");
  hex(args(n)); put(" ");
  hex(through(n, 0)); put(" ");
  hex(through(n, 1)); put(" ");
  hex(chain(n)); put(" ");
  hex(chain(5)); put(" ");
  hex(deep(n)); put(" ");
  u32 w = wide(5);
  hex((u16)(w >> 16)); hex((u16)w); put(" ");
  put(depth() == before ? "same" : "MOVED");
#ifdef HOST
  put("\n");
#else
  put("\r");
#endif
  return 0;
}
