# OS-9 Runtime Porting Notes

Compiler-rt owns startup and POSIX support. The pinned
[nitros9-c-libs](https://github.com/nitros9project/nitros9-c-libs) checkout
owns OS calls: its `lib/*.as`, `os9/include/os9.h` and `include/os9raw.h`
are built/installed by this directory's CMake rules. Do not add local
syscall implementations or copies of those headers.

## Native calls

The shared selector places LLVM's first word/pointer and integer result
in X, uses U for the data base, and preserves registers used by each kernel
service. Calling-convention selection occurs inside the assembly body at
build time; there is no runtime ABI bridge. X:U seek/status and module calls
preserve the original assembly in the shared library.

Ordinary `_os_*` and `n9_*` calls return zero or an OS-9 error code and
leave errno unchanged on both success and failure. Read/write calls update the actual transfer count. Read EOF is a
successful zero-byte read. Raw create reports an existing file; Unix
replacement/truncation belongs in creat/create above this layer.

Picolibc's `libos/os9` supplies POSIX policies and maps OS-9 errors to its
POSIX errno values. The standalone `_read`/`_write` functions here retain
their byte-count/-1 API but store the **raw OS-9 code** in errno (for
example, 201 for a bad path). Standalone callers must not compare that
storage with POSIX constants such as `ENOENT`. With picolibc, use its
`read`/`write` interfaces for POSIX errno mapping; linking picolibc does not
change the raw contract of compiler-rt's `_read`/`_write`.
`_exit` performs runtime cleanup before calling the shared native exit entry.

## Build and provenance

Python 3 and lwasm are build dependencies. `scripts/setup-lwasm.py` installs
the same checksum-verified LWTOOLS release used on all release hosts.
CMake needs network access to fetch `nitros9-c-libs.revision`;
`NITROS9_C_LIBS_SOURCE_DIR` overrides the checkout for development and
`NITROS9_LWASM` selects the assembler. Installed `nitros9-os-calls.json`
records the requested revision and actual source hashes.

Validate a new shared call with the library's three-compiler kernel probe,
then rebuild this runtime and picolibc. Keep writable state in the process
area addressed from U/DP, never in the reentrant module body. Keep
compiler-specific startup and arithmetic primitives in compiler-rt.

Native OS-call ABI 2 leaves errno unchanged. `_read` and `_write` translate
returned errors into their standalone -1/errno interface; they must not
assume the native entry wrote errno. The pinned library revision records
this contract. Argument widths remain those of the 6809 target.

A host check compiles the real adapters against native stubs that leave a
stale errno value untouched, testing success and failure and single calls:

```sh
bash compiler-rt/lib/builtins/mc6809-os9/tests/run-errno-bindings.sh /path/to/nitros9-c-libs
```

The test-only `tests/host-syscalls.c` includes the real adapters, renames
error storage, and removes attributes so the OS-9 ELF aliases become unused
declarations on any host, including non-ELF hosts. Production source has no
test switches. CI runs this check against the checkout fetched by CMake.
This host check does not establish target execution;
`compiler-rt/test/mc6809-os9-runtime/TestCases/native-archive.c`
is a linked-program probe for a real NitrOS-9 kernel.

`OS9_SYSCALL` and `OS9_SYSCALL_BERR` remain public inline-assembly escape
hatches for services without native declarations. Do not name overlapping B
and D operands. A D result cannot also allocate A/B to read carry; use the
BERR form. U is the process data base: calls passing or returning U need an
out-of-line assembly entry that saves and restores it.
