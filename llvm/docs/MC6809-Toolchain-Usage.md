# Using the MC6809 toolchain

A short guide to the compiler once it is installed.  For building one, see
[MC6809-Toolchain-Build.md](MC6809-Toolchain-Build.md).

Unpack it anywhere and put its `bin` on your PATH:

```sh
tar -xf mc6809-toolchain-<version>-<host>.tar.xz
export PATH=$PWD/mc6809-toolchain-<version>-<host>/bin:$PATH
```

On Windows the bundle is a `.tar.gz`; see [Windows](#windows).

## Hello, world, three ways

```sh
mc6809-clang -mcrt0=semihost hello.c -o hello.elf  # bare metal, on a simulator
mc6809-os9-clang   hello.c -o hello       # an OS-9 / NitrOS-9 program module
mc6809-decb-clang  hello.c -o hello.bin   # a CoCo DECB binary (LOADM/EXEC)
```

`-mcrt0=semihost` on the first one is not optional if you mean to run it: the
default start-up is the one for hardware, where a program does not return
from `main`, so under a simulator it prints its output and then runs for
ever.  See [Choosing the start-up](#choosing-the-start-up).  OS-9 and DECB
need nothing said: one exits through the kernel, the other returns to BASIC.

Nothing else is needed: no `-L`, no `-l`, no linker script, no include path.
The compiler finds its own library beside itself.

`clang --target=mc6809-unknown-os9` and the like work just as well; the short
names are the same binary reading its own name.

To run one:

```sh
mc6809-run hello.elf          # picks a simulator by what the file is
```

It looks at the file — an ELF, an OS-9 module, a DECB binary — and hands it
to something that can run it, or says plainly that nothing here can.  The
simulator is a separate program, [USim](https://github.com/markrvmurray/usim)
(`usim09batch` for bare metal, `usim09pt` for NitrOS-9), which `mc6809-run`
expects on the PATH; the toolchain does not carry it.

An OS-9 module needs two more things, because it is run by booting NitrOS-9
and handing it the module:

* `run-mc6809-os9`, from the `scripts/` directory of
  [picolibc](https://github.com/markrvmurray/picolibc), on the PATH;
* a bootable NitrOS-9 disk image for the Pico-Thing machine USim simulates,
  and its boot firmware.  Name them with `NITROS9_BOOT_DSK` and
  `NITROS9_FIRMWARE`, or point `NITROS9_RECIPES` at a NitrOS-9 build tree
  and let `NITROS9_LEVEL` (1 or 2) and `NITROS9_CPU` (6809 or 6309) pick
  them.  The script's own header lists the rest.

A DECB binary needs a CoCo; see [Running one under MAME](#running-one-under-mame).

## The tools

`mc6809-clang`, `mc6809-os9-clang`, `mc6809-decb-clang`, and `mc6809-ar`,
`-ld`, `-nm`, `-objcopy`, `-objdump`, `-ranlib`, `-readelf`, `-size`,
`-strip`, `-run`.  They are the LLVM tools under names that say what they are
for.

## Choosing the machine

```sh
mc6809-clang -mcpu=hd6309 -mcrt0=semihost hello.c -o hello.elf
```

That selects the HD6309 instruction set **and** a C library built for it;
without it you get plain 6809 throughout.  `-mcpu=6309` means the same.  It
works for OS-9 as well as for bare metal:

```sh
mc6809-os9-clang -mcpu=hd6309 hello.c -o hello
```

**An OS-9 program built for the 6309 needs a NitrOS-9 built for the 6309** —
the `l<level>_6309` recipe, not the ordinary one.  Nothing marks the program
as needing it: a module's language byte says `6809 Obj` whatever the `-mcpu`
was, exactly as NitrOS-9's own 6309 build marks its own modules, because the
kernel matches a module by type *and* language and only ever asks for that
one.  Put a 6309 program on a 6809 system and you get an illegal instruction
when it reaches one, not a polite refusal.

## C++

`mc6809-clang++` and its `-os9-` and `-decb-` siblings compile C++, and an
ordinary hello world works:

```cpp
#include <cstdio>
int main() { std::printf("hello, world\n"); return 0; }
```

**There is no C++ standard library**, and there is not going to be one —
libc++ is far larger than a 64 KB address space.  What there is, is the
language over the C library:

* `<cstdio>`, `<cstdlib>`, `<cstring>`, `<cmath>`, `<cctype>`, `<ctime>`,
  `<cstdint>`, `<cstddef>`, `<cerrno>`, `<cassert>`, `<climits>`, `<cfloat>`,
  `<cstdarg>`, `<cinttypes>` and `<new>`.  Each is a thin cover: it includes
  the C header and brings its names into `namespace std`.  There is no
  `<vector>`, no `<string>`, no `<iostream>`.
* classes, templates, virtual functions, objects with constructors —
  including globals and function-local statics — `new` and `delete`.

**Exceptions and RTTI are off**, and asking for a `try` or a `dynamic_cast`
is an error where you write it rather than a mangled name at link time.
Unwinding wants tables and an unwinder, RTTI wants a type_info hierarchy, and
neither earns its space here.  `-fexceptions` or `-frtti` turn them back on
if you have brought your own runtime; this toolchain has none.

`new` returns null when it cannot allocate — there is nothing to throw — so
check the pointer, as you would in C.

## Floating point

The default libraries are integer-only — small, which is the right default on
a machine with 64 KB.  `-mlibc=float` asks for the ones that can format a
double and do maths:

```c
#include <math.h>
#include <stdio.h>
int main(void) {
  double x = 2.0;
  printf("product %f\n", x * 4.0);
  printf("sqrt %f\n", sqrt(16.0));
  return 0;
}
```

```sh
mc6809-clang -mlibc=float -mcrt0=semihost hello.c -o hello.elf
mc6809-run hello.elf
```

```
product 8.000000
sqrt 4.000000
```

Without it, `printf("%f", x)` prints the literal `*float*` — picolibc saying
the format was left out — and `sqrt` does not link.  No `-lm` is needed
either way: picolibc's maths lives in `libc.a`.  The flag selects headers as
well as libraries, because whether plain `printf` can format a double is
decided in `picolibc.h` at the time the library is built.

It combines with `-mcpu=hd6309`, so bare metal and OS-9 each have four
libraries: plain, 6309, floating point, and both.  DECB has only the first
two, and `-mlibc=float` there is an error.

## A small library or a fast one

Each of those libraries is there twice.  One is built for the smallest code
(`-Oz`).  The other is built with `-Os`: over the C library's own tests on
the 6809 it takes about 5% fewer cycles, and it is about a tenth larger.
The `-O` option on the link chooses between them, and the small one is what
you get when you do not say:

| The link's `-O` | Library |
|---|---|
| none, `-O0`, `-Oz` | small |
| `-O1`, `-O2`, `-O3`, `-Os`, `-Og`, `-Ofast` | fast |

As always with `-O`, the last one on the command line counts.  It is the
option given to the link that matters, not the ones the objects were
compiled with, so a program compiled at `-O2` can still take the small
library:

```sh
mc6809-clang -O2 -c big.c
mc6809-clang -Oz big.o -o big.elf
```

The headers are the same for both, and a library not found among the fast
ones is taken from the small ones.

A bare-metal program records in its ELF header which processor it needs, so
`mc6809-run` starts the right simulator without being told.  An OS-9 module
has nowhere to record that — its language byte says "6809 object" whatever
the code is, because that is the only language NitrOS-9 asks for — so a 6309
module is named as one: `mc6809-run --hd6309 program`, which boots the 6309
NitrOS-9 rather than the ordinary one.

The arithmetic itself is Motorola's MC6839 floating-point ROM — the one piece
of this toolchain not written for it, described in
[MC6809-Third-Party.md](MC6809-Third-Party.md) — and where it comes from
depends on the target:

* **Bare metal and DECB**: the 8 KB ROM is part of the compiler's runtime and
  is linked into your program — only if you use floating point, so a program
  that does none carries none.  Nothing to install.  On DECB that gives you
  the arithmetic, but not `printf("%f")` or the maths functions: there is no
  floating-point C library for it.
* **OS-9**: the ROM is the `FPO9` module, and the start-up code links it at
  run time.  **It must be on the machine**: already in memory, or loadable
  from the execution directory the program was run from.  A program that
  cannot find it prints `fpo9: no floating point module` and stops with the
  kernel's own error — which is as often "no room" as "no such module", since
  the module, your program and its data share one 64 KB space.  The file
  ships in the bundle at `lib/clang/<ver>/lib/mc6809-unknown-os9/FPO9`; copy
  it to the target like any other module.  `mc6809-run` does that part for
  you — it asks the compiler where its runtime is and puts the module on the
  disk beside your program.

  In practice OS-9 floating point wants Level 2: at Level 1 the `FPO9`
  module and a program that uses it seldom fit beside the system.

Expect it to be expensive: a hello-world printing two doubles came to 59,964
bytes of the 64 KB address space.

## Choosing the start-up

A program on real hardware does not return from `main`, so the default
start-up does not call `exit()` — which under a simulator means the program
prints its output and then runs for ever.

```sh
mc6809-clang -mcrt0=semihost hello.c -o hello.elf   # exits when main returns
```

| `-mcrt0=` | what it is for |
|---|---|
| *(default)* | hardware: `main` is not expected to return |
| `semihost` | a simulator: `exit()` stops the machine |
| `hosted` | as semihost, with the full hosted start-up |
| `minimal` | no constructors |
| `none` | no start-up at all — the link warns that there is no `_start`, which is the point of it |

This applies to bare metal only.  OS-9 exits through the kernel and DECB
returns to BASIC; both do the right thing without being asked.

## Interrupt handlers

On bare metal a function can be an interrupt handler, and the start-up code
points the processor's vector at it when it has the right name:

```c
volatile unsigned char ticks;

__attribute__((interrupt)) void __irq_handler(void) {
  ticks++;
}

__attribute__((interrupt("firq"))) void __firq_handler(void) {
  /* ... */
}
```

A handler takes no arguments and returns nothing.  It returns with `RTI`, and
it preserves everything the interrupted code may be using: what the processor
did not stack for it, and the compiler's direct-page registers.  So it can
interrupt any compiled code and call any compiled function.

The attribute's argument names the interrupt: `"irq"`, `"nmi"`, `"swi"`,
`"swi2"`, `"swi3"` or `"firq"`.  Only `"firq"` changes the code.  A FIRQ entry
stacks just the program counter and the flags, so a FIRQ handler saves the
registers it uses itself; the others arrive with the whole register set
stacked, and the bare attribute means the same as naming any of them.

The start-up code holds the vector table, `$FFF0`-`$FFFF`.  Each vector goes
to a function of a fixed name, and a program installs a handler by defining
it:

| Vector  | Interrupt                         | Function          |
|---------|-----------------------------------|-------------------|
| `$FFF0` | 6309 illegal instruction, divide by zero | `__trap_handler` |
| `$FFF2` | SWI3                              | `__swi3_handler`  |
| `$FFF4` | SWI2                              | `__swi2_handler`  |
| `$FFF6` | FIRQ                              | `__firq_handler`  |
| `$FFF8` | IRQ                               | `__irq_handler`   |
| `$FFFA` | SWI                               | `__swi_handler`   |
| `$FFFC` | NMI                               | `__nmi_handler`   |
| `$FFFE` | Reset                             | `_start`          |

A vector with no handler goes to `__unhandled_interrupt`, which stops the
program: under a simulator it exits with status 99, and on hardware it loops.
The compiler uses SWI3 for `__builtin_trap`, and its default handler does the
same.  A machine that keeps its vectors somewhere else can move the table
with `-Wl,--defsym=__vectors=ADDRESS`.

What this covers, and what it does not:

* **Bare metal only.**  Under OS-9 the kernel fields the interrupt and calls a
  service routine as an ordinary subroutine, and Color BASIC keeps the vectors
  for itself; the attribute is an error for both.
* **6309: native mode, except for FIRQ.**  In emulation mode the processor
  does not stack W, and an IRQ, NMI or software-interrupt handler does not
  save it.  A FIRQ handler saves W itself and works in either mode.  The
  default start-up enters native mode.
* **No floating point in a handler.**  The floating-point routines keep their
  working state in fixed memory, so a handler that used them would corrupt a
  calculation it interrupted.
* **A handler that calls a function pays for it.**  It cannot know which
  direct-page registers the callee uses, so it saves all 24 bytes of them:
  about 130 bytes of code and 340 cycles (6809 timings) on top of a handler
  that calls nothing.  Keep a handler that must be fast free of calls, which includes
  multiplication, division and 32-bit arithmetic on the 6809.
* **`m6809_interrupt_norecurse` and `m6809_no_isr`** are not implemented and
  are errors.

A function that a handler calls may be running already when the interrupt
arrives.  The compiler allows for that: it keeps a function's locals in static
memory only when it can see every caller and none is a handler, which in an
ordinary compile means a `static` function reached from `main` alone.  With
`-flto` it sees the whole program and can do it more often.

## The direct page

An access in direct mode is two bytes and four cycles; the same access
extended is three and five, and more than that when it is PC-relative or, on
OS-9, goes through the data pointer.  The page has 256 bytes, and the
compiler's own registers take the first of them, so what is left is worth
spending on the variables a program touches most.

You can choose them yourself.  A `static` variable declared `__directpage`
(or `__attribute__((directpage))`) lives there:

```c
static unsigned char  ticks  __directpage;
static unsigned int   total  __directpage = 1000;
```

Or the compiler can choose.  Tell it how many bytes the program has to
spare, at link-time optimisation, and it gives them to the global variables
that a static estimate says are reached most often per byte:

```sh
clang --target=mc6809-unknown-unknown -Os -flto -mlto-dp=32 main.c other.c -o prog.elf
```

`-mlto-dp=N` is a promise that N bytes are free.  The compiler counts the
`__directpage` variables it can see against it; `-mreserve-dp=M` keeps M
more back, for direct-page variables in code the link does not see, such as
an assembly module.  It needs `-flto`, because only then does the compiler
see every use of a variable; without it the flag does nothing.

What it takes is limited to what direct mode serves well:

* a variable only this program uses, which under `-flto` is most of them;
* that is an integer or a pointer;
* and is only ever read or written whole.  An array, a structure, a variable
  whose address is taken or passed on, and constant data are left where they
  are.

A chosen variable behaves exactly like one you declared yourself: it starts
as zero or as its initial value, and nothing else about it changes.

How much room there is:

| Target | Free for variables |
|---|---|
| bare metal | `$21`-`$FF`, 223 bytes |
| OS-9 | `$18`-`$FF` of the data area's first page, 232 bytes |

Those bytes are shared with your own `__directpage` variables and, in code
that is not position-independent, with up to 64 bytes the compiler uses for
the locals of functions that cannot be re-entered.  If the page overflows,
the link stops and says so; give `-mlto-dp` a smaller number.

## What you get on each target

**Bare metal** is picolibc over a semihosting layer: stdio goes to the
simulator's console.  On real hardware you would replace that layer.  The
machine the libraries are built for, which is the one USim simulates, is laid
out like this, from the top of memory down:

| Address | What is there |
|---|---|
| `$0000`-`$00FF` | the direct page: the compiler's registers at `$00`-`$1F`, `__directpage` variables after them |
| `$0100`-`$FFC3` | RAM: code, data, heap and stack |
| `$FFC4`-`$FFC5` | the console, an MC6850 ACIA |
| `$FFCB` | trace control (simulator only) |
| `$FFCC` | the halt port: a write stops the simulator, with that exit status |
| `$FFCD`-`$FFEF` | the reset entry |
| `$FFF0`-`$FFFF` | the vectors |

A program for other hardware replaces the console routines and links to its
own memory map.

**OS-9** is a real program module.  It is given `argc`/`argv` from the shell's
parameter string, a heap that grows through `F$Mem`, and files:
`open`/`read`/`write`/`lseek`/`stat`/`opendir`/`rename`/`mkdir`/`rmdir`/
`getcwd`/`statvfs` all go to the operating system.  Floating point comes from
the MC6839 ROM, linked at run time as the `FPO9` module.  The module is named
after your output file, so `-o hello` produces a module called `hello`.
Characters that some NitrOS-9 versions do not accept in a name are left out, so
`-o my-prog` produces `myprog`; `-Wl,--os9-name=NAME` sets the name outright.

Four things will surprise you if they are not expected:

* **`'\n'` is a carriage return** ($0D), as in OS-9's own C compilers,
  because OS-9 ends a line with one; `'\r'` is one too, and `'\l'` is a line
  feed.  Text files therefore hold CR, and a `switch` cannot have both
  `'\n'` and `'\r'` as cases.  `-fno-os9-newline` keeps `'\n'` a line feed;
  [MC6809-OS9.md](MC6809-OS9.md) has the details.
* **Room.** A Level 2 task gets seven 8 KB blocks; a module over **57344
  bytes** does not fail to load, it wedges the system as it loads.  Level 1
  shares one 64 KB space with the system and says `E$MemFul` politely
  instead.
* **Two paths on one file may not see each other** on NitrOS-9 up to v3.3.0.
  At Level 1 a reader opened while a writer holds the file sees only what has
  reached the disk, and the size the file had when it opened; at Level 2 the
  same happens after a write of a whole sector.  Write, close, then open
  behaves the same everywhere.  This is a fault in NitrOS-9's file manager,
  fixed on its `main` branch after v3.3.0 but not yet in a release.
* **A file name is cut short** at the first character NitrOS-9 up to v3.3.0
  does not accept, without an error, so a program can open or delete the
  wrong file.  Names of letters, digits, `_` and `.` are safe; this too is
  fixed on NitrOS-9's `main` branch.

**DECB** is a `LOADM`/`EXEC` binary: the direct page and the program at
`$3F00`, and the console through the BASIC ROM.  It runs — on a CoCo 3 under
MAME, `printf` and formatted output work — with two conditions:

```basic
CLEAR 200,&H3EFF        ' move BASIC below the program, before loading
LOADM"HELLO"
EXEC
```

**The `CLEAR` is not optional.**  Without it BASIC's variables, strings and
stack occupy the memory the program's heap grows into; the library refuses to
allocate rather than corrupt them, so anything needing `malloc` — including
`printf`'s buffer — fails.

`-mcpu=hd6309` works here too, and gets its own library; MAME's `coco3h` is
the machine to run it on.

### Running one under MAME

`mc6809-run` cannot: a CoCo is a different machine from the simulators it
knows.  What works, and the sharp edges found getting it to:

With `decb` from [ToolShed](https://github.com/n6il/toolshed):

```sh
decb dskini hello.dsk                            # a Disk BASIC disk
decb copy -2 -b hello.bin hello.dsk,HELLO.BIN    # -2 machine code, -b binary
mame coco3 -flop1 hello.dsk -autoboot_script drive.lua   # coco3h for a 6309
```

* **`coco3h` needs its own ROM name.**  MAME looks for `coco3h.zip` (or
  `coco.zip`) and will not fall back to `coco3.zip`, though the ROM is the
  same: link one to the other in `roms/`.
* **Do not type a long command with `-autoboot_command`.**  MAME's keyboard
  queue is fixed-size and a CoCo types a few characters a second, so
  everything after the first Enter is silently dropped — which looks exactly
  like a program that never ran.  Post one short line at a time from a Lua
  script (`-autoboot_script`) with `emu.wait` between them:

  ```lua
  local nat = manager.machine.natkeyboard
  emu.wait(6);  nat:post('CLEAR 200,&H3EFF\n')
  emu.wait(30); nat:post('LOADM"HELLO"\n')
  emu.wait(25); nat:post('EXEC\n')
  emu.wait(20)
  ```

* **Read the screen, not a screenshot.**  The text screen is at `$0400`,
  32×16, so a few lines of Lua turn it into text a script can check.  The
  VDG has no lowercase — BASIC stores it as inverse-video uppercase -- so
  case does not survive the trip.
* **BASIC does not echo the newline before running `EXEC`**, so a screen
  showing `EXEC` with no blank line beneath it may well be a program that has
  already run.
* **Rebuild the program after rebuilding the library.**  A stale binary on
  the floppy looks precisely like a fix that did not work.

There is no floating-point DECB library: the MC6839 ROM would be linked into
the program, and 8 KB is a lot to spend under BASIC without deciding to.

A program returns to BASIC by returning from `main`, and its output stays on
screen:

```
EXEC
BACK TO BASIC
OK
```

The start-up saves the stack and the direct page BASIC handed over and puts
both back, so the interpreter resumes with its own machine — which matters
more than it sounds: a program runs with `DP` pointing at its own page, and
Color BASIC reaches its working storage through `DP`.

## Debugging

`-g` gives the usual DWARF debug information, including the call-frame
information (`.debug_frame`) a debugger unwinds the stack by;
`-funwind-tables` gives it as `.eh_frame` instead.  The C library and
start-up code carry it too, checked for every routine when the bundle is
made.

From `-O1` up, and at `-Og`, a call that is the last thing a function does
is made as a jump (`return g(x);` ends in `lbra g`).  The function that
jumped has left the stack, so a backtrace taken inside `g` goes straight from
`g` to that function's caller.  `-fno-optimize-sibling-calls` keeps every
call a call.  `[[clang::musttail]]` on a `return` asks for the jump at any
level, and is an error if the call cannot be made as one: an argument on the
stack has to be the function's own, passed on unchanged.

### Debugging with lldb

The Linux and macOS bundles carry lldb, as `lldb` and `mc6809-lldb` (the
system lldb on a Mac does not accept an MC6809 file).  It debugs a program
running elsewhere over gdb-remote: on USim, whose `usim09batch --gdb` waits
for a debugger before it runs anything, or on any other gdb server for the
6809.  Build with `-g`, then start the program under the server and attach:

```sh
mc6809-clang -mcrt0=semihost -O0 -g prog.c -o prog.elf
usim09batch --gdb=2159 prog.elf &        # waits for the debugger
mc6809-lldb prog.elf
(lldb) gdb-remote localhost:2159
(lldb) breakpoint set --name leaf
(lldb) continue
(lldb) bt
```

Breakpoints, stepping, backtraces, registers and variables in any frame
work; the backtrace follows the call-frame information described above.
lldb reads the 6809's registers from the server's description of them, which
is why it needs libxml2 (part of macOS and of nearly every Linux system).
It has no Python or Lua scripting.  USim is not in the bundle: build it from
its repository, `make usim09batch`.

The libraries name their sources by where those sit in their own trees,
`picolibc/libc/stdlib/atoi.c` or `compiler-rt/lib/builtins/udivsi3.c`, and
not by where the bundle was built.  So lldb shows the file and line when it
stops in a library function, but can list the source only once it is told
where those trees are: a picolibc checkout at the revision on the
`picolibc=` line of the bundle's `VERSION` file, and this repository at the
revision clang's banner names.  `settings set` replaces the whole list, so
give both pairs in one command:

```sh
(lldb) settings set target.source-map picolibc /path/to/picolibc compiler-rt /path/to/llvm-mc6809/compiler-rt
```

The Windows bundle has no lldb yet.  There, and for a quick look anywhere,
`mc6809-objdump -d -S` and `mc6809-readelf` are the tools to look with.

### Debugging with gdb

gdb is not in the bundle, but someone else's project makes it read this
compiler's output: [m6809-gdb-llvm](https://github.com/shiranui-deco/m6809-gdb-llvm),
a fork of Ciaran Anscomb's m6809-gdb by shiranui-deco (GPL v3; questions
about it go to that project).  It is built as its README says, as
`m6809-gdb`.  Two things to know when using it with this toolchain:

* **Build with `-gdwarf-4`.** With the default, DWARF 5, that gdb reads
  every function's address from the wrong entry of `.debug_addr` and finds
  no line numbers.  DWARF 4 writes the addresses where it can read them.
* **It expects XRoar's register layout.**  USim and MAME describe theirs
  another way (a, b, d, x, y, u, pc, s, cc, dp, as the feature
  `mame.m6809`), and the fork refuses it with "Architecture rejected
  target-supplied description".  Give gdb a description in that order
  under the name the fork looks for, before connecting:

  ```xml
  <?xml version="1.0"?>
  <!DOCTYPE target SYSTEM "gdb-target.dtd">
  <target version="1.0">
    <architecture>m6809</architecture>
    <feature name="org.gnu.gdb.m6809.core">
      <reg name="a" bitsize="8" type="uint8"/>
      <reg name="b" bitsize="8" type="uint8"/>
      <reg name="usim_d" bitsize="16" type="uint16"/>
      <reg name="x" bitsize="16" type="uint16"/>
      <reg name="y" bitsize="16" type="uint16"/>
      <reg name="u" bitsize="16" type="uint16"/>
      <reg name="pc" bitsize="16" type="code_ptr"/>
      <reg name="s" bitsize="16" type="uint16"/>
      <reg name="cc" bitsize="8" type="uint8"/>
      <reg name="dp" bitsize="8" type="uint8"/>
    </feature>
  </target>
  ```

  ```sh
  mc6809-clang -mcrt0=semihost -O0 -gdwarf-4 prog.c -o prog.elf
  usim09batch --gdb=2159 prog.elf &
  m6809-gdb prog.elf
  (gdb) set tdesc filename usim-m6809.xml
  (gdb) target remote localhost:2159
  ```

  For a 6309 (`usim09batch --hd6309`, or MAME's 6309), the emulator sends
  the 6309's own registers too, as a second feature after the 6809's, and
  gdb stops with "Remote 'g' packet reply is too long" unless the
  description has them.  Add this after the first feature:

  ```xml
    <feature name="mame.hd6309">
      <reg name="e" bitsize="8" type="uint8"/>
      <reg name="f" bitsize="8" type="uint8"/>
      <reg name="w" bitsize="16" type="uint16"/>
      <reg name="q" bitsize="32" type="uint32"/>
      <reg name="v" bitsize="16" type="uint16"/>
      <reg name="md" bitsize="8" type="uint8"/>
    </feature>
  ```

  gdb then shows these registers, but not yet a variable kept in one:
  the fork does not know their DWARF numbers.

Tried that way on USim (fork revision 03460bc3), not on MAME: at `-O0`,
breakpoints by function and line, `next`, `step`, `finish` with the value
returned, the backtrace with arguments, locals in the current frame and the
caller's, and the registers.  At `-O1` a `char` argument in B is read correctly.

At `-O1` and above the compiler keeps many values in its direct-page
registers (`__rs0`, `__rc0`, ...).  These are memory, so the debug
information gives such a value by its address: the symbol's low byte plus
DP times 256, which holds wherever the direct page is, and under OS-9.  A
call reuses these registers, and nothing can tell a debugger looking at the
caller's frame that the memory has changed, so a value held in one is shown
as not available in the caller once the call is made, as one in X or D is.
lldb shows these values with the default, DWARF 5.  With `-gdwarf-4`, which
gdb needs, a variable whose location changes as the function runs cannot
name the symbol (a DWARF 4 location list holds no relocations), so gdb
shows it as not available while it is in one of these registers.

On the 6309 the compiler also keeps values in W, E, F and Q.  USim (with
`--hd6309`) and MAME's 6309 send those registers after the 6809's, as the
feature `mame.hd6309` (e, f, w, q, v, md), and lldb shows a variable kept
in any of them.

### DWARF register numbers

What `-g` output means by each register number, for anyone writing or
adapting a debugger.  These numbers will not change.

| DWARF number | Register |
|---|---|
| 0 | D |
| 1 | X |
| 2 | Y |
| 3 | U |
| 4 | S |
| 5 | PC |
| 6 | W (6309) |
| 7 | V (6309) |
| 8 | A |
| 9 | B |
| 10 | CC |
| 11 | DP |
| 12 | 0, the 6309's zero register |
| 14 | E (6309) |
| 15 | F (6309) |
| 16 | Q (6309) |
| 17 | MD (6309) |

A byte variable in A or B is described as 8 or 9, not as part of D.  The
call-frame information gives the return address as PC (5), saved at the
canonical frame address minus 2; the CFA is S (4) plus 2 at a function's
entry.

## Windows

The Windows bundle has had much less testing than the others; treat it as
experimental.  It is a `.tar.gz`; unpack it with the `tar` that comes with
Windows 10 and later:

```bat
tar -xf mc6809-toolchain-<version>-windows-x86_64.tar.gz
```

or `windows-aarch64` on an arm64 machine, which has a bundle of its own
built natively for it.

Its tools' other names are hard links, which that `tar` keeps.  It compiles
and links for every target, but **it cannot run what it builds**: there is no
Windows simulator, and `mc6809-run` is a shell script.  Run programs on
another host or on the machine itself.

## The stack protector

`-fstack-protector-strong` (or `-fstack-protector`, or `-fstack-protector-all`
for every function) makes a function with an array among its locals keep a
copy of a guard word between those locals and what was pushed on the way in:
saved registers and the return address.  The function compares the copy with
the guard before it returns, and calls `__stack_chk_fail` if they differ.
It is off unless asked for.

```
    pshs  u
    leas  -10,s
    ldx   __stack_chk_guard,pc      ; the guard, copied in at 8,s:
    stx   8,s                       ; an 8-byte buffer lies at 0,s to 7,s
    ...
    ldd   8,s                       ; still what it was?
    cmpd  __stack_chk_guard,pc
    bne   fail
    leas  10,s
    puls  u,pc
fail:
    lbsr  __stack_chk_fail
```

That is 18 bytes of code and 2 of stack in each protected function, 20 where
the guard is more than 15 bytes into the frame.

* **picolibc supplies the two symbols.** Its `__stack_chk_fail` prints
  `*** stack smashing detected ***: terminated` and calls `abort`; define
  your own to do something else.  It must not return.
* **The guard is zero** unless the program has a `getentropy`, which
  picolibc then asks for two bytes before `main`.  Zero is not as weak as it
  sounds: a string copy cannot write it and carry on.
* **An overrun is caught when the function returns, not when it happens.**
  All but the first argument of each kind are passed on the stack, beyond
  the return address, where an overrun long enough reaches them; the function
  may use a rewritten argument before it gets to the test.  Under NitrOS-9
  Level 1, which has no memory protection, a store through such a pointer
  can take the system down first.
* **The library itself is built without it**, which is picolibc's own
  choice.  Built with it, the code that fills the guard in before `main`
  trips the test: it changes the guard under a protected function.
* A call in tail position is still made as a jump, after the test.  A
  protected function does not get a static frame.

## Limits worth knowing

* **64 KB, all in.** Code, data and stack share one address space.  Programs
  that do not fit fail at link time, or on OS-9 when the kernel is asked for
  the memory.
* **`int` is 16 bits**, pointers are 16 bits, and `long` is 32.
* **No fork, exec, or signals** on any target, and none planned.
* **No C++ standard library** — see [C++](#c) above for what there is.
* **No wide characters or multibyte**, as a matter of policy — those tests are
  out of scope rather than pending.
* **The default libraries are integer-only**, and `%lld`, `regcomp` and the
  other POSIX extensions are absent as well — the shipped libraries are built
  small.  Floating point has a variant of its own: see
  [Floating point](#floating-point) above.  The others do not; if you need
  one, build picolibc with the option that provides it and link against that
  sysroot.
* **A frame pointer costs an index register on OS-9.** A variable-length
  array or `alloca` moves the stack pointer by an amount known only when the
  program runs, so the function needs a second register to find its frame
  with.  On bare metal that is U.  On OS-9 U holds the base of the process's
  data, so it is Y, and the function is left with X as its one index
  register: its pointers live in D or the direct page and take turns in X.
  It works, and it is larger and slower than the same function without.
  `-fno-omit-frame-pointer` does this to every function (the C library grows
  by about a twentieth), so on OS-9 keep it for the files you are debugging.
  Inline assembly that uses Y is refused in such a function.
* **A function knows its own return address and frame, and no other.**
  `__builtin_return_address(0)` reads the return address from the stack; in
  an interrupt handler it is the address the handler will return to.
  `__builtin_frame_address(0)` is the frame pointer, and taking it gives the
  function one (U, or Y on OS-9, at the cost described above): it points at
  the registers the function saved on entry, the caller's frame pointer
  among them, with the return address after them and the function's own
  variables at negative offsets from it.  Any other level is refused when
  the file is compiled, because a
  function keeps no link to its caller's frame.
* **Position-independent by default.** Code is PC-relative, which is what OS-9
  modules need; `-fno-pie` gives absolute addressing for a ROM at a fixed
  address.
* **Optimisation levels:** `-O0`, `-O1`, `-O2`, `-Os` and `-Oz` are the ones
  supported.  The others are accepted and tested, but are not what this
  toolchain is tuned for.

## When something will not fit

`-Os` is the default in the shipped libraries and usually the right flag for
your own code too.  `-flto` often wins several per cent more.  Beyond that,
the honest answer is often that the program is too big for the machine:
some programs do not fit at any setting.
