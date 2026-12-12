# Rolling and installing an MC6809 toolchain

How to turn this source tree into something a person can unpack and use, and
how to know whether what came out works.  For using the result, see
[MC6809-Toolchain-Usage.md](MC6809-Toolchain-Usage.md).

## What a bundle is

```
<prefix>/bin/                                 clang, lld, the llvm tools, and
                                              mc6809-* names for all of them
<prefix>/lib/clang/<ver>/                     compiler-rt, the OS-9 and DECB
                                              start-up code, their linker
                                              scripts, the MC6839 FP module
<prefix>/lib/clang-runtimes/<triple>/include  picolibc headers
<prefix>/lib/clang-runtimes/<triple>/lib      libc.a and its system layer
<prefix>/lib/clang-runtimes/<triple>/multilib.yaml   which library a link gets
<prefix>/lib/clang/<ver>/include/c++/          <cstdio> and friends: the C
                                              library under its C++ names
<prefix>/share/doc/mc6809/                    the guides, including the note
                                              on the MC6839 ROM
<prefix>/share/doc/mc6809/licenses/           the licences of LLVM, clang,
                                              lld, compiler-rt and picolibc, plus
                                              the scoped nitros9-c-libs notice
<prefix>/README.md                            what it is, in one page
<prefix>/VERSION                              the compiler version, requested native-call
                                              revision and source-manifest SHA-256
```

Three triples are built:

| triple | what it is | library |
|---|---|---|
| `mc6809-unknown-unknown` | bare metal, on a simulator or hardware | picolibc + `libsemihost` |
| `mc6809-unknown-os9` | an OS-9 / NitrOS-9 program module | picolibc `libos/os9` + `libclang_rt.os9.a` |
| `mc6809-unknown-decb` | a CoCo Disk Extended Color BASIC binary | picolibc + `libdecb` |

**Nothing is baked in.** The driver works out where its sysroot, resource
directory and linker scripts are from the path of the binary that was
invoked, so a bundle can be moved, renamed or unpacked anywhere.  That is
also why the tools are copied and symlinked rather than wrapped: a shell
script that execs a clang from somewhere else sends the driver looking for a
sysroot beside *that* clang.

## Prerequisites

Building the OS-9 runtime requires **Python 3, CMake, Ninja and lwasm** in
addition to the host C/C++ compiler. CI and every release host install the
same LWTOOLS 4.24 source archive, verified against SHA-256
`b38a2baad15c017bb7cd8144218e7af61abccf21fd25f7b1a35e6529acd7b3dd`:

```sh
python3 scripts/setup-lwasm.py --prefix "$HOME/.local/mc6809-lwtools"
export PATH="$HOME/.local/mc6809-lwtools/bin:$PATH"
```

On Windows, run `python scripts/setup-lwasm.py --prefix C:/mc6809-lwtools`
from an MSVC developer PowerShell with Ninja available, then add
`C:/mc6809-lwtools/bin` to PATH. The installer builds native lwasm with MSVC;
it needs no MinGW, MSYS compiler or separately downloaded Windows executable.
`--archive /path/to/lwtools-4.24.tar.gz` permits an offline install and still
checks the hash. `NITROS9_LWASM` selects an existing assembler for CMake.

**Network access is needed at configure time** for CMake FetchContent to
clone the commit in
`compiler-rt/lib/builtins/mc6809-os9/nitros9-c-libs.revision`. To configure
offline, prepare a checkout of that revision and pass it through the runtime
cache, for example alongside the release cache options below:

```sh
cmake -C clang/cmake/caches/MC6809-Release.cmake \
  -DBUILTINS_mc6809-unknown-os9_NITROS9_C_LIBS_SOURCE_DIR=/path/to/nitros9-c-libs \
  -G Ninja -S llvm -B build-release
```

When configuring the runtime subdirectory directly, use
`-DNITROS9_C_LIBS_SOURCE_DIR=/path/to/nitros9-c-libs` instead. The outer
`BUILTINS_mc6809-unknown-os9_` prefix forwards the setting to LLVM's nested
runtime build. Use that prefix for `NITROS9_LWASM` overrides too.
`nitros9-os-calls.json` records the requested revision and actual source
hashes, including a development override. The bundle's VERSION records the
requested revision and the manifest hash. The inherited assembly's licensing
status is described in [Third-party code](MC6809-Third-Party.md).

`roll-toolchain.sh` stages a completed LLVM build; it does not compile the
runtime or require lwasm merely to package it. It rejects a runtime missing
the archive, provenance manifest or scoped notices and asks for a rebuild.


* An LLVM build of this tree.  **Use a Release build for anything anyone else
  will run**: the development Debug tree produces a bundle several times the
  size and a slow compiler, and is the default only because it is the one
  that is always there.  Configure a release build from its own cache file,
  which sets what differs from a working tree — Release, no assertions, no
  `git` on the version, and the release number.  **From the repository
  root**, since the paths are relative to it:

  ```sh
  cmake -C clang/cmake/caches/MC6809-Release.cmake -G Ninja -S llvm -B build-release
  cmake --build build-release --target all -j $(sysctl -n hw.ncpu)   # or -j N
  ```

  `build-release` at the root is git-ignored (`/build*`), as is
  `llvm/cmake-build-*`; `llvm/build-release` is **not**, and will litter
  `git status`.

  Measured on an eighteen-core Apple Silicon Mac, from nothing: **14 minutes
  at `-j 8`, 9 minutes at `-j 18`**, and a 2.6 GB build tree.  What comes out
  of it is a **234 MB** bundle, **45 MB** packed.

* A picolibc checkout beside this one (`../picolibc` by default), with meson
  and ninja available.
* For checking the result: `usim09batch` and `usim09pt` on the PATH (or named
  by `USIM09BATCH` and `NITROS9_USIM09PT`), and a NitrOS-9 image tree (`NITROS9_RECIPES`, default
  `~/Documents/NitrOS-9/nitros9/recipes/picothing`).
* Optionally, for the DECB cases: a CoCo-capable MAME
  (`MC6809_MAMECOCO3=/path/to/mamecoco3-headless`) with Tandy's ROMs —
  including `coco3h.zip`, which MAME will not take from `coco3.zip` though
  the ROM is the same — and ToolShed's `decb` to write a Disk BASIC floppy.
  Without them those two cases say so rather than passing.


## Which version this is

Every tool answers `--version`, and the answer should say which llvm-mc6809
it is — LLVM's own version says which LLVM we forked and nothing about the
6809 work.  A release build reports:

```
clang --version     llvm-mc6809 clang version 24.0.0 (llvm-mc6809 1.1.0 <rev>)
ld.lld --version    llvm-mc6809 LLD 24.0.0 (<repository> <rev>)
llc --version       llvm-mc6809 LLVM version 24.0.0
```

The vendor — `llvm-mc6809` — comes from `PACKAGE_VENDOR`, which reaches all
three: clang and lld copy it into their own `CLANG_VENDOR` and `LLD_VENDOR`
the first time a tree is configured, and LLVM's tool printer uses it in place
of the `LLVM (http://llvm.org/):` line.

**The vendor is a name and must never contain a version number.**  Build
systems take the first dotted number in `clang --version` to be the
compiler's version — meson's `search_version` does exactly that — so
`llvm-mc6809 1.0 clang version 24.0.0` makes every meson project believe it
is looking at clang 1.0 and refuse to build (`ERROR: None of values ['c18']
are supported by the C compiler`).  That is why `Ubuntu clang version 18.1.3`
and `Apple clang version ...` are names.  The release number therefore goes
*after* the version, in the parentheses, through
`CLANG_REPOSITORY_STRING`.

Only clang carries the number.  `LLVM_FORCE_VC_REPOSITORY` would give it to
lld and the llvm tools as well, but forcing the repository without also
forcing the revision leaves the revision undefined and both tools then print
no revision at all — a bad trade, since the number is also in
`<prefix>/VERSION` and the bundle README while the revision is the only thing
that says which source built it.

**Editing it for a candidate**: one line in `MC6809-Release.cmake`,
`MC6809_RELEASE` — `1.1.0-rc1`, then `1.1.0-rc2`, then `1.1.0`.  A
candidate is built exactly like the release it is a candidate for, so it is
the only thing that changes between them.

**Then build it in a fresh directory.**  `MC6809_RELEASE` is a plain cache
entry, so re-running cmake over an existing `build-release` keeps whatever
it was first configured with, and `CLANG_REPOSITORY_STRING` — which *is*
forced — is derived from that stale value.  The compiler goes on reporting
the old number, and since the roll script names the bundle from the
compiler's own banner, the tarball is named for the wrong candidate.  `-D`
does not rescue it either: the derived string is computed while the `-C`
file is read, before any `-D` is applied, so `-DMC6809_RELEASE=` updates the
number nothing reads any more.  `rm -rf build-release` and configure again.

**A one-off build with a different label** cannot use `-DMC6809_RELEASE=`:
cmake reads the `-C` file before it applies any `-D`, so the string derived
from that line is already fixed.  Set the derived string directly:

```sh
cmake -C clang/cmake/caches/MC6809-Release.cmake \
    -DCLANG_REPOSITORY_STRING="llvm-mc6809 1.0-smoke" \
    -G Ninja -S llvm -B build-release
```

`-DPACKAGE_VENDOR=` does **not** do this job, and fails in the worst way: the
cache forces `CLANG_VENDOR`, so clang goes on reporting whatever
`MC6809_RELEASE` said while `llc` reports the `-D` value — a split identity,
with the meson-breaking shape on one side, and a bundle named after the wrong
release, since the roll script takes the version from clang.

A release build also drops LLVM's `git` suffix, so it reports `24.0.0` rather
than `24.0.0git`.  The suffix says "this is not a release of LLVM", which is
true of a working tree and noise on a release of this.  It returns by itself
in any development build, which uses `MC6809.cmake` and never reads the
release cache.

## Rolling one

```sh
scripts/roll-toolchain.sh --prefix ~/mc6809 \
    --llvm-build build-release \
    [--picolibc /path/to/picolibc] \
    [--tarball DIR]
```

The prefix is any directory you can write to; it is created.  **Pass
`--llvm-build` for anything you intend to ship**: without it the script uses
the development Debug tree, which is exactly what the prerequisites tell you
not to hand to anybody.  `--picolibc` defaults to `../picolibc`.

It stages the tools and the compiler's runtime directory, generates cross
files pointing at the staged compiler, builds picolibc for each triple **with
that compiler**, installs it with picolibc's own rules, writes the
`multilib.yaml` that chooses between library variants, checks the call-frame
information of every library and start-up object (`scripts/mc6809-cfi check
--require`, before the short directory names are made, so each object is
read once), and then checks the result by compiling and running programs
against it.  It exits non-zero if the CFI is wrong anywhere or the programs
do not run.

From a release tree the roll takes about fifty seconds, nearly all of it the
ten picolibc builds — four each for bare metal and OS-9, two for DECB — and the check that follows it another twenty; from the
development tree, several times that, because a Debug clang compiles slowly.

### Packaging

Every roll, packed or not, also makes the prefix explain itself away from
this source tree.  It:

* stages the guides into `<prefix>/share/doc/mc6809/`;
* copies the licences of LLVM, clang, lld, compiler-rt and picolibc, plus
  the scoped nitros9-c-libs notice into
  `<prefix>/share/doc/mc6809/licenses/`, and stops if one is missing;
* writes `<prefix>/README.md` and `<prefix>/VERSION`, taking the version from
  the compiler's own banner rather than from a number kept in the script;
* after the check, stops if the prefix holds a hidden file: every one the
  roll has ever left there was a build leftover, which nobody would notice
  in the archive but everybody would unpack.

`--tarball DIR` then turns the rolled prefix into something you can hand
over, and runs **only after the check has passed** — an archive of a bundle
nobody has run is not a release, it is a large file.  It:

* packs `DIR/mc6809-toolchain-<version>-<host>.tar.xz`, which unpacks into a
  directory named for what it is whatever the prefix was called, with `xz`
  using every core — or, on Windows, a `.tar.gz`, which the `tar` that comes
  with Windows unpacks;
* writes the archive's `.sha256` beside it.

`xz` must be on the `PATH`; macOS `tar` will not make an `.xz` by itself.

**Then check the archive, not the prefix it came from.**  The roll checks the
directory it built; what you hand over is the tarball, and the two are only
the same if nothing went wrong in between.  Unpack it somewhere it was never
built and run the check there, which tests the archive's completeness and the
bundle's relocatability at once:

```sh
shasum -a 256 -c mc6809-toolchain-1.1.0-darwin-arm64.tar.xz.sha256
tar -xf mc6809-toolchain-1.1.0-darwin-arm64.tar.xz -C /tmp/unpacked
picolibc/scripts/check-mc6809-toolchain --corpus \
    /tmp/unpacked/mc6809-toolchain-1.1.0-darwin-arm64
```

### Library variants

The two targets with a machine to run on get four libraries each — the
processor and the floating-point question are independent, so the matrix is
2×2 — and each of the four twice, built for the smallest code (`-Oz`) and
built with `-Os`:

```
lib/clang-runtimes/<triple>/lib/           plain 6809, integer-only
lib/clang-runtimes/<triple>/hd6309/        HD6309, integer-only
lib/clang-runtimes/<triple>/fp/            plain 6809, floating point
lib/clang-runtimes/<triple>/hd6309-fp/     HD6309, floating point
lib/clang-runtimes/<triple>/Os/            the same four, built with -Os
lib/clang-runtimes/<triple>/hd6309-Os/
lib/clang-runtimes/<triple>/fp-Os/
lib/clang-runtimes/<triple>/hd6309-fp-Os/
```

DECB has the processor variant but not the floating-point one: there the
MC6839 ROM is linked into the program, and 8 KB of it in something that must
fit under BASIC is a decision to take deliberately rather than to ship four
ways.  A 6309 DECB program runs on MAME's `coco3h`, the CoCo 3 with the chip
swapped.

`-mcpu=hd6309` and `-mlibc=float` choose between them.  A variant directory
holds its libraries directly, with its headers in `include/` beside them —
the shape clang looks for when `multilib.yaml` names that directory.  Only a
variant whose headers really differ keeps a copy of them: the 6309 library is
the same C library built for another processor, so a second set would be a
megabyte saying so, while a floating-point one differs in the line of
`picolibc.h` that decides what `printf` can format.  DECB's `multilib.yaml`
has an `Error` rule in place of the floating-point ones, so `-mlibc=float`
there stops with a message rather than quietly linking the integer library.

The `-Os` libraries are chosen by the link's `-O`, and are laid over the
others rather than set beside them.  clang names the build a link wants:
`-Os` for any `-O` but `-Oz` and `-O0`, and `-Oz` otherwise, which is also
what it names when no `-O` is given.  The rules for the first four
directories name neither, so one of them always matches; a rule for an `-Os`
directory matches as well when `-Os` is wanted.  clang uses every directory
whose rule matches, the last rule in the file first, so the link searches
`fp-Os/`, then `fp/`, then `lib/`.  That is why an `-Os` directory has no
headers of its own — the compile sees those of the library behind it, which
are the same — and why the small library is the default without a rule
saying so.  meson has no name for `-Os` with clang (its `optimization=s` is
`-Oz`), so these are configured with `-Doptimization=plain` and the flag in
`c_args`.

`multilib.yaml` names the directories and the flags that choose them.  **Each
sysroot with a variant needs its own copy**: clang reads the file from the
sysroot it picked for the triple, and the file says nothing about which
triple that was.  Its
rules deliberately do **not** name the triple: the file already lives inside
a sysroot for one, and the short tool names compute different spellings of it
(`mc6809-clang` computes `mc6809`, not `mc6809-unknown-unknown`), so a rule
naming the triple would match none of them.

Adding a variant is a build and two lines of YAML — but each one is another
full picolibc build in the roll and another thing to be sure of, so they
should earn their place.  The flags a rule can match on are the target, the
relocation model, `-mcpu=`, `-mlibc=`, whether the link is doing LTO, and
`-Os` or `-Oz` for the library build its `-O` asks for.

### Adding a variant

A variant is a picolibc build plus a rule.  The floating-point ones are three
meson options — `-Dstdio-float=true`, `-Dwant-libm=true` and, easy to miss,
`-Dformat-default=double`, without which the float-capable code is built but
plain `printf` still resolves to the integer one — and a `multilib.yaml`
entry naming the flags that select them.

What made this one more than a build is worth knowing before adding the next:

* **A rule can only match on flags clang produces.** `getMultilibFlags` gives
  the target and the relocation model; `getMC6809MultilibFlags` adds `-mcpu`,
  `-flto`/`-fno-lto`, `-mlibc` and `-Os`/`-Oz`.  Nothing clang works out for
  itself says whether a library can format a double, so the flag has to be
  asked for outright — hence `-mlibc=`, beside the `-mcrt0=` that picks a
  start-up.
* **Headers can differ, and here they do.** clang's multilib mechanism
  switches the library directory; the include path comes from the sysroot.
  `MC6809ToolChain::AddClangSystemIncludeArgs` now puts a selected variant's
  own `include/` ahead of the default, which is what makes `picolibc.h` —
  and so plain `printf` — come from the right build.

Two things that surprise people:

* **No `-lm`.**  picolibc's `libm.a` is an empty archive; the maths lives in
  `libc.a`, and the link works without it.
* **Size.**  A hello-world that prints two doubles came to 59,964 bytes of
  the 64 KB address space.  Floating point is affordable on this machine only
  in small doses.

### C++

There is no C++ standard library and no plan for one.  What the bundle
carries is `libclang_rt.cxx.a` per triple — the operator new and delete
family over malloc, `__cxa_pure_virtual`, and the guard functions for
function-local statics — and a directory of headers that give the C library
its C++ spelling.  Both are built by
`compiler-rt/lib/builtins/mc6809-cxx/`; the runtime is compiled freestanding,
since compiler-rt is built before a C library exists to include from.

Exceptions and RTTI are off by default, in `addExceptionArgs` and
`CalculateRTTIMode` where clang keeps such decisions, so that what is missing
is refused where it is written instead of at link time.

### The MC6839 ROM

Floating-point *arithmetic* does not come from picolibc at all: it comes from
Motorola's MC6839 floating-point ROM, and the bundle already carries it in
both of the forms it is needed in.

* **Bare metal and DECB**: the 8 KB ROM is assembled into the compiler's
  runtime (`compiler-rt/lib/builtins/mc6809/mc6839_rom.S`) and linked into
  the program, but only if the program does floating point at all — it is
  reached through a weak reference.  Nothing extra to install.
* **OS-9**: the same ROM as a loadable module, `FPO9`, staged in the
  compiler's resource directory (`lib/clang/<ver>/lib/mc6809-unknown-os9/`).
  A program links it at start-up, so **it has to be on the target machine**
  as well as in the bundle.

The ROM is Motorola's, written by Joel Boney in 1980 and documented as
released into the public domain by Motorola in 1988.  The provenance, the
chain of custody and the exact bytes are in
[MC6809-Third-Party.md](MC6809-Third-Party.md), which every bundle carries.

## Checking one

```sh
picolibc/scripts/check-mc6809-toolchain ~/mc6809
```

Every case runs with a CoCo to hand and a NitrOS-9 image; without them the
OS-9 and DECB cases are counted as not run.  Every run prints `pass=`, `fail=` and `not-run=`.  The
last of those is the one to read: a case that could not be attempted is
counted and named, never silently dropped, and a run with any of them exits
2 unless `MC6809_CHECK_ALLOW_UNRUNNABLE` says in advance that a smaller
check was wanted.  It compiles ordinary
programs — stdio, malloc, string, 32-bit arithmetic — with nothing but
`--target`, and runs each: bare metal on USim, OS-9 on a real NitrOS-9 boot.
Then each library variant twice over, that the link uses the variant's own
directory *and* that the program runs, since a default library would often
link and run anyway.  Then C++: one program per target using a global with a
constructor, `new`, virtual dispatch, a virtual destructor, a local static, a
template and the C++ headers all at once — each of those is easy to leave out
of a runtime and hard to notice missing — and that a `try` is refused at
compile time, since the alternative is a link failing on
`__cxa_allocate_exception`.  Then that DECB comes out in a LOADM envelope,
that a build system reading `clang --version` gets the compiler's version
rather than the release number, and that all six `mc6809-*-clang` and
`-clang++` names work.

Nothing in it names a library, a linker script or an include path: if the
driver cannot find its own sysroot, it fails.  The short names are a test in
their own right, which is why all six are built through — each computes its
own spelling of the triple, and both the sysroot and the resource directory
are named after that spelling.

This is **not** the picolibc test suite as that suite is normally run: a
normal run links the `libc.a` it has just built, so it exercises the compiler
and never the installed library.  `--corpus` closes the gap from the other
side — it takes the suite's programs as *source* and compiles each against
the bundle with one plain clang command:

```sh
picolibc/scripts/check-mc6809-toolchain --corpus ~/mc6809
```

Seventeen of them run and pass, four report picolibc's own "skip", and four
cannot link — the same on a Debug-rolled bundle and a release one:

```
not in this libc: test-regex(regcomp) test-time(__d_vfprintf)
                  test-time2(__d_vfprintf) test-wcsftime(wcsncmp)
```

That line is the point of the mode.  A link that fails **only** for a missing
symbol is a statement about what the bundle was built with — the four above
are the POSIX extensions, floating-point `printf` and wide characters, all
three switched off deliberately.  Any other build failure — a header not
found, no `libc` at all — is reported as a failure, because that is what a
broken bundle looks like.  The corpus runs bare metal only; the OS-9 half of
the library is covered by the bench's `os9` levels and the runtime suite.

If the simulators are not on the `PATH` the check stops and says which one is
missing.  It does not report the cases it could not run as failures, and does
not report them as passes either.

DECB is built and its LOADM envelope inspected, but not run — nothing here
can run a CoCo program, and the check says `not run` rather than implying
otherwise.

## What GitHub builds

`.github/workflows/mc6809-ci.yml` answers one question on every push to
`MC6809`: does this tree build, and pass its own tests, on a machine that is
not the one it was written on?  A fork of LLVM has no other way to find that
out, and it is the failure that costs most when it surfaces during a release
rather than before one.

It configures from the development cache with three things changed —
Release so it finishes inside an hour, assertions kept **on** because
catching a bad assumption is most of the value, and no lldb, which is a
fifth of the build and none of the bundle.  `-D` beats `-C`: none of the
entries CI overrides is forced in the cache file, so the flags on the
command line win.

First run, 2026-08-22: **green, and 2h09** — 2h07 of it the build, about
three times what an eighteen-core Mac takes, with a cold compiler cache.
The cache saved cleanly, so later runs should be a fraction of that, and
the job's cap allows for a cold one plus the bundle roll.

Then it runs every MC6809 lit test that needs no simulator, through
`scripts/check-mc6809-lit.sh BUILD_DIR`, which holds the one list of the
fork's own tests wherever they live in llvm, clang and lld.  Each release
host and the Windows build run the same script on their own build, so the
same set is checked on every platform a bundle comes from.  At 1.1.0
that is **332 passed, 72 unsupported, 0 failed** in a tree without lldb.

The tests that run programs — `llvm/test/MC/MC6809/Execution`, and the lldb
test that debugs one under usim — run **only when asked for**:
`USIM09BATCH=/path/to/usim09batch` in the environment.  The 6309 tests run on
usim too (`usim09batch --hd6309`); to run them on MAME instead, set both
`MC6809_HD6309_SIM=mame` and `MAMELLVM6309`.  A simulator that merely happens to be on the `PATH`
is not used, so a plain `check-all`, or anybody else's CI, never depends on
what simulator a machine has lying about or which version of it.  The bench
sets `USIM09BATCH` itself.

**A suite that stops running reports success**: `lit` exits 0 when every
test is UNSUPPORTED, which is what a `lit.local.cfg` that no longer
recognises the target, or a clang that no longer knows the triple, would
produce.  So the script also requires a minimum number of passes — 313 by
default, to be raised as the suite grows — and says how many tests were skipped rather
than burying it.

It then builds a bundle and checks it.  picolibc and usim are checked out
**at pinned commits** — `PICOLIBC_SHA` and `USIM_SHA` in the workflow, bumped
by a commit when either moves — because a branch would quietly change what
an old tag rebuilds to.  usim is built there, which is what lets the
bare-metal cases really run rather than merely link, and the bundle is
checked *unpacked from its own tarball*, so completeness and relocatability
are tested together.  The tarball is uploaded as an artifact.

**What CI still cannot do** is the part that needs machines: the OS-9 cases
and the C++ OS-9 case want a NitrOS-9 image, and the two DECB cases want
MAME with Tandy's ROMs, which cannot go in a public repository.  So the run
sets `MC6809_CHECK_ALLOW_UNRUNNABLE`, and on 12 December 2026 gave 61
passed, 13 not run.  Two things are enforced: fewer passes than
`CHECK_MIN_PASS` means cases are disappearing rather than failing, and
every case not run must be one the runner cannot run, an OS-9 case or a
DECB run, matched by `CHECK_NOTRUN_ALLOWED` (`scripts/check-notrun.sh`).
A case skipped for any other reason means something stopped being
attempted.  The skips are held by what they are rather than counted: each
library variant brings an OS-9 case of its own, and a count went stale
when the `-Os` libraries arrived.
A green tick means "it builds elsewhere, and a bundle rolled there works as
far as a machineless runner can tell" — not "releasable".  The full check
stays a local gate.

The repository carries no other workflows: upstream LLVM's own are gone, and
the four here are all `mc6809-*`.

## Releasing

`.github/workflows/mc6809-release.yml` builds a bundle for every host we can
build one on, checks each, and attaches them to a GitHub release.  1.0-rc1
existed because a person ran three commands on one laptop and read the
output; that is fine for a candidate and wrong for a release, which nobody
else can reproduce and which exists for exactly one host.

Three hosts always: **ubuntu-22.04** (not latest — built against the oldest
glibc we support, so the binaries do not exclude older distributions),
**ubuntu-22.04-arm** for a Linux bundle that runs on a Pi or an arm server,
and **macos-15** for arm64, each with lldb.  **Windows**, x86_64 on
windows-2022 and aarch64 on windows-11-arm, is built too, without lldb, by
the reusable `mc6809-windows-bundle.yml`, but a release does not wait on it.
x86_64 is compiled with MSVC; aarch64 with clang-cl from a pinned LLVM
release (MSVC's arm64 compiler stops with internal errors on LLVM), still
against MSVC's headers, libraries and linker.  Either way, publishing goes
ahead with whichever bundles passed, and the notes list only those.  It is checked to build and link every case, not to run them — there
is no simulator for Windows.  To try it outside a release, run
`mc6809-windows.yml` on demand from `MC6809` (Actions, or
`gh workflow run mc6809-windows.yml --ref MC6809`).

**There is no Intel Mac bundle**, and that is not an oversight.  `macos-13`
was in this matrix until a release run sat queued on it for hours: the
label has been *withdrawn*, not deprecated — it is absent from
`actions/runner-images` — so the job waits for a runner that will never
come, rather than failing.  Intel macOS survives only as `macos-15-intel`
and the `-large` labels, which are larger runners and are billed even on a
public repository.  Adding one back is a spending decision.

**Check the labels before trusting a matrix.**  There is no API for the
hosted images; the live list is the `actions/runner-images` README:

```sh
gh api repos/actions/runner-images/contents/README.md --jq .content | base64 -d
```

and what a run actually used is in its job records:

```sh
gh api repos/OWNER/REPO/actions/runs/RUNID/jobs --jq '.jobs[] | "\(.name) \(.labels)"'
```

A release pins picolibc **by tag**, not by commit as CI does.  The two
repositories are released together, and the job stops with a plain message
if picolibc has no tag of the same name rather than building against
whatever happens to be on the branch.

Each host holds the same numbers CI does — no failures, at least
`CHECK_MIN_PASS` passes, no skip but those `CHECK_NOTRUN_ALLOWED` names
(on Windows, every case that runs a program) — and
records its tally.  The release notes are then written **from the tallies
that actually arrived**, so a host whose job failed is absent from the table
rather than silently implied.

For that to mean anything the publish job runs on `always()`.  `needs:` on a
matrix means *every* leg succeeded, so without it one failing host would
skip publication altogether — and the careful accounting of what arrived
would never run.  If no host produced a bundle, the publish
step fails instead of creating an empty release.

### Cutting one

1. Write the version's section of `MC6809-ReleaseNotes.md`, headed
   `## <version>` exactly: the workflow takes the notes from that heading,
   and refuses to start without it.
2. Set `MC6809_RELEASE` in `MC6809-Release.cmake` to the version, in a
   commit of its own ("Call it 1.1.0").
3. Tag both repositories with the same name, `RELEASE_<version>` with each
   `-` made `_` — `RELEASE_1.1.0_rc2` for 1.1.0-rc2 — llvm-mc6809 on that
   commit and picolibc on the commit to ship with it.
4. Push the picolibc tag first, then the llvm-mc6809 one.  The second push
   starts the release.

A host that cannot get a runner (macOS, more than once), or whose job
failed, can be re-run once the whole run has finished
(`gh run rerun RUNID --failed`).  The publish job then runs again: it
attaches the new bundle and rewrites the release's notes, results table
included, from every tally that has arrived, so nothing is added by hand.

### A snapshot

A snapshot is the development branch as it stood on a day, built, checked
and published by the same workflow, for whoever needs a fix before the
release that will carry it.  picolibc's CI is one such: it tests against a
published toolchain, and a test written for a bug the last release has
cannot pass until a toolchain without the bug is published.

It is cut like a release, with three differences:

1. No section of the notes is written for it.  Its page shows the
   `## Next release` section as it stands at the tag.
2. `MC6809_RELEASE` is the tag's own name, `SNAPSHOT-<yyyymmdd>`, again in a
   commit of its own ("Call it SNAPSHOT-20261203").  Bundles are then named
   `mc6809-toolchain-SNAPSHOT-20261203-<host>`.
3. The tag is `SNAPSHOT-<yyyymmdd>`, the same in both repositories, pushed
   in the same order.

It is always published as a prerelease, so "the latest release" stays the
last real one.  The tree goes on calling itself that snapshot until the next
"Call it" commit.

### Two things about triggering, one of them a trap

**A tag runs the workflow as it existed *at that tag*.**  `RELEASE_1.0_rc1`
was created before this workflow existed, so re-pushing it will run nothing
at all.  Only a tag created on a commit that already contains the workflow
can trigger it.

**Cut a release by pushing its tag, never by starting the workflow by
hand.**  The workflow has a manual trigger with a `tag` input, but a run
started that way takes its *steps* from the branch and its *source* from the
tag, so the release is built by a workflow its own tag never contained.  The
trigger is there to rebuild a tag that cannot be pushed again, knowing that.

## Hosts, and how the target names are made

The `mc6809-*` names must be **real directory entries pointing at the real
binary** — never a shell wrapper.  clang resolves the path it was invoked by
before working out where its sysroot is, so a script that execs a clang
somewhere else sends the driver looking beside *that* one.  Three things
satisfy that, and the roll script picks by host:

| host | names | directories | archive |
|---|---|---|---|
| macOS, Linux | symlink | symlink | `.tar.xz` |
| Windows | **hardlink** | a directory of hardlinks | `.tar.gz` |

Windows is the awkward one.  Git-bash quietly turns `ln -s` into a copy
unless MSYS is configured otherwise, and a copy per name means a fresh
100 MB `clang-24` each time; an NTFS hardlink is a real directory entry to
the same file and needs no special rights.  Directories cannot be
hardlinked, so each sysroot alias is a fresh directory tree whose files are
hardlinks to the real ones.  The `.exe` suffix is no obstacle to the naming trick:
`parseDriverSuffix` strips it before matching, so `mc6809-os9-clang.exe`
still derives its triple from its own name.

`MC6809_LINK_MODE=symlink|hardlink|copy` overrides the choice, which is how
the Windows shape gets exercised without Windows:

```sh
MC6809_LINK_MODE=hardlink scripts/roll-toolchain.sh --prefix ~/mc6809-hl ...
```

Measured that way on macOS: no symlinks anywhere in `bin/`, every
target-named tool sharing an inode with the binary it names, and the
bundle passing every case and all eight sabotages.

**On Windows itself** the bundle is built by `mc6809-windows-bundle.yml` on a
`windows-2022` runner, in every release and on demand: picolibc builds
under meson there, and `check-mc6809-toolchain` runs under git-bash.  It
builds and links every case and runs none — there is no Windows simulator —
so a release holds it to 33 passed and 41 not run.  That is much less than
the other hosts are checked to, and the bundle is described as experimental.

## Checking the check

```sh
picolibc/scripts/sabotage-mc6809-check ~/mc6809
```

The check above decides whether a bundle is packaged, so it is worth
knowing that it can fail.  For a long time it could not: twelve of its
cases ran in a subshell and lost every count they made, and five dress
rehearsals in a row read as passes over it.

This breaks a *copy* of a bundle, one way at a time — a variant
directory, a sysroot header, the compiler builtins, `libc.a`, a start-up
object, start-up code made absolute, one of the target-named tools, the
multilib rules — and requires
the check to notice each one.  A non-zero exit does not count as noticing:
the check also exits 2 when cases could not be run, which has nothing to do
with the sabotage.  Each case names the `FAIL` line it expects and requires
`fail>=1` with it.  A control run comes first, because sabotages mean
nothing against a bundle that was already broken.

It found one gap on its first run, and it was the interesting one: **an
entire library variant could be deleted and the check still passed**.  The
link line still named the directory, since multilib rules match on flags
and not on what is on disk, and the program still printed the right answer,
since a 6809 libc runs on a 6309.  A bundle rolled with one of its
picolibc builds silently missing would have shipped.  The variant case now
requires the directory to hold a `libc.a` as well.

Eight of eight, and about two and a half minutes.

## Testing the wider suites against a bundle

`MC6809_TOOLCHAIN` points the picolibc harness and the bench at an installed
prefix instead of a build tree:

```sh
MC6809_TOOLCHAIN=~/mc6809 picolibc/scripts/gen-mc6809-cross.sh
MC6809_TOOLCHAIN=~/mc6809 picolibc/scripts/bench-parallel.sh --levels Os
```

Everything else follows from that: the harness takes its compiler from
meson's own record of the build, and the OS-9 runner finds the FP module by
asking the compiler where its resource directory is.

## What is deliberately outside the bundle

**The simulators.**  `mc6809-run` dispatches on a program's magic bytes and
runs it, but it runs it on `usim09batch` or `usim09pt` found on the `PATH`,
and neither is shipped here.  They are somebody else's programs with their own
build and their own release; copying binaries of them into our tarball would
make us the people who ship a stale USim.  The check says which one is missing
when it cannot find them, and the usage guide names where they come from.

## What is not done

* **DECB needs a CoCo you supply.**  The check runs it on both processors
  when one is available — set `MC6809_MAMECOCO3` to a `mamecoco3-headless`
  — and reports "not checked" when it is not, since a CoCo needs Tandy's
  ROMs and a separate MAME build, neither of which can ship here.  Without
  them the envelope is still verified.
* **No Homebrew formula, no installer, no signing or notarisation.**  There
  is a tarball and a checksum (see [Packaging](#packaging)); everything
  beyond that is unbuilt, and on macOS an unsigned binary downloaded from
  elsewhere will need Gatekeeper talked round.
* **Two optimisation levels, both for size.** Every library is built with
  `-Oz` and again with `-Os`; none is built with `-O2`, so a link at `-O2`
  gets the `-Os` one.  An LTO variant would be two lines of YAML and another
  build — `-flto` is already among the flags a rule can match on — but nobody
  has measured whether it is worth it.
* **The default libraries are integer-only**, and the POSIX extensions, wide
  characters and `%lld` are absent from every variant: `-Dposix-extensions=
  false -Dmb-capable=false -Dio-long-long=false`.  Floating point is the one
  that has a variant and a flag; the rest would each want the same treatment,
  and none has been asked for.
