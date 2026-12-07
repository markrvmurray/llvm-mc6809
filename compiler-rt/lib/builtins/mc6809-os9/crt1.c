//===-- crt1.c - OS-9 / NitrOS-9 program start-up, the C half ------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// crt0.S has copied the initialised data, rebased its pointers and zeroed
// the bss; it stores what the kernel handed it (the data-area base, the
// parameter string and its length, the top of the area, the module base)
// and the linker script's numbers in the variables below, then calls
// __os9_crt1(), which:
//
//   1. links the floating-point module when the program has any floating
//      point in it: the MC6839 is not part of an OS-9 program the way it
//      is part of a bare-metal one, it is the FPO9 module, shared by
//      everything using it.  _exit gives it back (F$UnLink);
//
//   2. claims the heap: the static pool first, then the pages it asks the
//      kernel (F$Mem) for -- __os9_mem_request bytes of data area in total,
//      or as much of that as it will grant -- past the stack and the
//      parameter area, where the heap grows later with nothing to move
//      (__os9_sbrk).  The stack is whatever the module header reserved
//      (__stack_size), which the kernel must satisfy at fork;
//
//   3. builds argc/argv: argv[0] is the module's own name (the shell strips
//      the command name from the parameter string); argv[1..] are the words
//      of the parameter string, which ends in a carriage return and is
//      split on blanks in place (it lives in the writable data area);
//
//   4. runs the constructors, calls main(argc, argv), runs the destructors
//      (which is where a C library flushes its streams and runs atexit()
//      handlers) and exits with main's return value (F$Exit).
//
// Compiled C reaches a linker symbol's address U-relatively (the data
// model), so the script's plain numbers (offsets, sizes) come in through
// crt0.S, which can load them as immediates.
//
//===----------------------------------------------------------------------===//

#include <os9.h>

// From crt0.S: the kernel's entry registers and the linker script's numbers.
char *__os9_data_base;          // U
char *__os9_param;              // X: the parameter string
unsigned __os9_param_len;       // D: its length, including the trailing CR
char *__os9_top;                // Y: one past the data area (the stack lives
                                //    just below the parameter string)
const unsigned char *__os9_module; // the module body (its header at 0)
unsigned __os9_mem_want;        // __os9_mem_request: total size to ask for
unsigned __os9_pool_off;        // __heap_start: U-relative static pool
unsigned __os9_pool_len;        // __heap_size
unsigned __os9_stack_size;      // __stack_size: kept clear of the heap

// The floating-point module, while this program holds it: _exit unlinks it.
void *__os9_fp_module;

// The heap sbrk() hands out.
char *__os9_heap_cur;
char *__os9_heap_end;
char __os9_progname[30];        // a module name is at most 29 characters

#define OS9_MAX_ARGS 32

extern int main(int, char **);

// The constructor and destructor tables, in the data area (the linker script
// gathers them into .data, whose pointers the CRT has already rebased).  The
// start-up code walks them itself rather than calling a C library's
// __libc_init_array: a weak reference to that would not pull it out of the
// library's archive, and a program built without a C library has none at all.
// A destructor here is also how the library flushes its streams and how
// atexit() handlers run (its .fini_array_onexit entry), so a main() that
// returns gets the same treatment as one that calls exit().
extern void (*__preinit_array_start[])(void);
extern void (*__preinit_array_end[])(void);
extern void (*__init_array_start[])(void);
extern void (*__init_array_end[])(void);
extern void (*__fini_array_start[])(void);
extern void (*__fini_array_end[])(void);

static void run_constructors(void) {
  for (void (**fn)(void) = __preinit_array_start; fn != __preinit_array_end;
       fn++)
    (*fn)();
  for (void (**fn)(void) = __init_array_start; fn != __init_array_end; fn++)
    (*fn)();
}

// Destructors run in reverse, as the C standard wants for atexit().
static void run_destructors(void) {
  for (void (**fn)(void) = __fini_array_end; fn != __fini_array_start;)
    (*--fn)();
}

// The heap is two regions: the static pool the linker script puts in the
// data area (__heap_size), and the pages F$Mem adds past the far end of the
// data area -- past the stack and the parameter area.  Each is handed out
// from its start, and neither is ever given up: a request goes to the
// region in use when it fits there, to the other when it fits there, and
// only when it fits in neither is the kernel asked for more pages.  The
// pages are the region that grows, and they grow in place (F$Mem only ever
// extends the far end), so there are never more than the two.
//
// What sbrk() returns adjoins what it returned before except when it moves
// from one region to the other.  malloc() takes memory that does not
// adjoin the last as a block of its own, so the move costs nothing of the
// heap and leaves nothing behind; and the gap between the regions is no
// worse for fragmentation than an allocation that is never freed, since
// the blocks on either side were never neighbours to merge.  Every region
// starts on an even address and malloc() asks only for even sizes, so the
// alignment it wants never needs a second, adjoining sbrk().
//
// __os9_heap_cur and __os9_heap_end describe the region in use.
static char *pool_cur, *pool_end;
static char *arena_cur;         // the pages run from here to __os9_top
static char in_arena;           // the pages are the region in use

static void claim_heap(void) {
  // malloc() wants even addresses; the pool follows .bss and may not start
  // on one, and a --defsym'd size may be odd.
  pool_cur = __os9_data_base + __os9_pool_off;
  pool_end = pool_cur + __os9_pool_len;
  pool_cur += (unsigned)pool_cur & 1;
  pool_end -= (unsigned)pool_end & 1;
  if (pool_end < pool_cur)
    pool_end = pool_cur;
  arena_cur = __os9_top;
  __os9_heap_cur = pool_cur;
  __os9_heap_end = pool_end;

  // Ask for the whole request, and for less rather than nothing: a system
  // without a DAT has one 64K space for everything, so a large program
  // often cannot have it all, and how much there is depends on where the
  // program landed.  Any page granted is heap the program would otherwise
  // go without.  If none is, they are asked for again when the heap needs
  // them.
  unsigned have = (unsigned)(__os9_top - __os9_data_base);
  unsigned want = __os9_mem_want;
  void *top;
  while (want > have && want - have >= 256) {
    if (_os_mem(want, 0, &top) == 0 && (char *)top > __os9_top) {
      __os9_top = (char *)top;
      return;
    }
    want = have + (want - have) / 2;
  }
}

// Extend the data area, and so the pages, by at least `bytes`; 0 when it
// grew at all.  F$Mem is told the size the area should be, not the
// increment, and gives back whole 256-byte pages -- so an ask for less
// than a page still moves the far end by one.  The size is 16 bits like
// every address here, so an ask that wraps is an ask that cannot be met.
static int grow(unsigned bytes) {
  unsigned want = (unsigned)(__os9_top - __os9_data_base) + bytes;
  void *top;
  if (want < bytes || _os_mem(want, 0, &top) != 0 || (char *)top <= __os9_top)
    return -1;
  __os9_top = (char *)top;
  return 0;
}

// sbrk() for the C library: `incr` more bytes of heap, or (void *)-1.
void *__os9_sbrk(unsigned incr) {
  unsigned in_pool = (unsigned)(pool_end - pool_cur);
  char *p;

  if (!in_arena && in_pool >= incr) {
    p = pool_cur;
  } else if ((unsigned)(__os9_top - arena_cur) >= incr ||
             (in_pool < incr &&
              grow(incr - (unsigned)(__os9_top - arena_cur)) == 0 &&
              (unsigned)(__os9_top - arena_cur) >= incr)) {
    in_arena = 1;
    p = arena_cur;
    arena_cur += incr;
    __os9_heap_cur = arena_cur;
    __os9_heap_end = __os9_top;
    return p;
  } else if (in_pool >= incr) {
    p = pool_cur;
  } else {
    return (void *)-1;
  }
  in_arena = 0;
  pool_cur += incr;
  __os9_heap_cur = pool_cur;
  __os9_heap_end = pool_end;
  return p;
}

// Set by the MC6839 layer of the compiler's runtime, which is in the
// program only if it does floating point at all; a weak reference keeps a
// program that does none from carrying any of this.
extern void __mc6839_set_rom_base(void *__base) __attribute__((weak));

// The ROM is the FPO9 module: already in memory if something else got
// there first, otherwise loaded from the execution directory, which is
// where the program itself came from.  A program that needs floating
// point and cannot find it cannot run, so say so and stop with the
// kernel's own reason -- which is as often "no room for it" (the module,
// the program and its data area share one 64K address space) as it is
// "no such module" -- rather than call through an empty pointer.
static void claim_fp(void) {
  struct __os9_module m;
  int err;

  if (!__mc6839_set_rom_base)
    return;
  m.name = "FPO9";
  m.type = 0; // any type: the ROM is a user-defined type ($B1)
  err = __os9_link(&m);
  if (err != 0) {
    m.name = "fpo9";
    err = __os9_load(&m);
  }
  if (err != 0) {
    static const char missing[] = "fpo9: no floating point module\r";
    int n = sizeof missing - 1;
    _os_write(2, missing, &n);
    _exit(err);
  }
  __os9_fp_module = m.header;
  __mc6839_set_rom_base(m.header);
}

static void module_name(void) {
  // Universal header: name offset at 4 (big-endian); the name is fcs-style,
  // last character with its high bit set.
  const unsigned char *m = __os9_module;
  unsigned off = ((unsigned)m[4] << 8) | m[5];
  const unsigned char *p = m + off;
  unsigned i = 0;
  while (i < sizeof __os9_progname - 1) {
    unsigned char c = *p++;
    __os9_progname[i++] = (char)(c & 0x7F);
    if (c & 0x80)
      break;
  }
  __os9_progname[i] = 0;
}

static int is_blank(char c) { return c == ' ' || c == '\t'; }

void __os9_crt1(void) {
  // The floating-point module first: it has to fit in the address space
  // this process shares between its program, its data area and anything
  // it links, and the heap is the elastic one of the three.
  claim_fp();
  claim_heap();
  module_name();

  // Tokenise the parameter string in place: words separated by blanks,
  // terminated by the shell's CR (or the length).
  char *argv[OS9_MAX_ARGS + 1];
  char *q = __os9_param;
  char *end = q + __os9_param_len;
  int argc = 0;
  argv[argc++] = __os9_progname;
  while (q < end && *q != '\r' && argc < OS9_MAX_ARGS) {
    while (q < end && is_blank(*q))
      q++;
    if (q >= end || *q == '\r')
      break;
    argv[argc++] = q;
    while (q < end && *q != '\r' && !is_blank(*q))
      q++;
    if (q < end)
      *q++ = 0; // the blank or the CR becomes the word's terminator
  }
  argv[argc] = 0;

  run_constructors();
  int status = main(argc, argv);
  run_destructors();
  _exit(status);
}
