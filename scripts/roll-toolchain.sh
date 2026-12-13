#!/bin/sh
# roll-toolchain.sh — build an MC6809 toolchain someone can unpack and use.
#
#   scripts/roll-toolchain.sh --prefix DIR [--llvm-build DIR] [--picolibc DIR]
#                             [--tarball [DIR]]
#
# Produces:
#
#   <prefix>/bin/                                  clang, lld, the llvm tools,
#                                                  lldb where the build has it
#   <prefix>/lib/liblldb.*                         the library lldb runs on
#   <prefix>/lib/clang/<ver>/                      compiler-rt + the OS-9 CRT,
#                                                  linker script and FP module
#   <prefix>/lib/clang-runtimes/<triple>/include   picolibc headers
#   <prefix>/lib/clang-runtimes/<triple>/lib       libc.a and its system layer
#
# The driver finds all of that relative to the binary that was invoked, so the
# result can be moved, renamed or unpacked anywhere; nothing is baked in.
#
# Stage from a **Release** LLVM build for anything anyone else will use: the
# development Debug tree makes a bundle of about a gigabyte and a slow
# compiler.  It is the default only because it is the one that is always
# there.
set -eu

# ------------------------------------------------------------------- host
# Windows is the one host where the aliasing below cannot be a symlink.  A
# hardlink is a real directory entry to the same file, which is what matters:
# clang resolves the path it was invoked by to find its sysroot, so a name
# that is a copy or a link both work, and a shell wrapper does not.
case $(uname -s) in
  MINGW*|MSYS*|CYGWIN*) HOST_WINDOWS=1; EXE=.exe ;;
  *)                    HOST_WINDOWS=;  EXE= ;;
esac
# auto | symlink | hardlink | copy.  The override exists so the Windows path
# can be exercised on a machine that has symlinks -- see the guide.
: "${MC6809_LINK_MODE:=auto}"
[ "$MC6809_LINK_MODE" = auto ] && \
  { [ -n "$HOST_WINDOWS" ] && MC6809_LINK_MODE=hardlink || MC6809_LINK_MODE=symlink; }

# alias_file TARGET NAME -- both relative, both in the current directory.
# A hardlink that cannot be made is an error, not a copy: a silent copy is
# how every clang name came to be its own 87 MB file.  `copy` says it on
# purpose.
alias_file() {
  rm -f "$2"
  case $MC6809_LINK_MODE in
    symlink)  ln -s "$1" "$2" ;;
    hardlink) ln "$1" "$2" ;;
    copy)     cp -p "$1" "$2" ;;
  esac
}

# alias_dir TARGET NAME -- a directory, which is the harder case: a
# directory symlink on Windows wants administrator rights or developer mode,
# git-bash's `ln -s` quietly makes a copy instead, and a junction is
# followed by every archiver, which stores the copy anyway.  So the
# directory is made afresh, and each file in it is a hardlink to its
# original -- which an archive does keep.
alias_dir() {
  [ -e "$2" ] && return 0
  case $MC6809_LINK_MODE in
    symlink)  ln -s "$1" "$2" ;;
    hardlink) ( cd "$1" && find . -type d ) | while read -r d; do
                mkdir -p "$2/$d"
              done
              ( cd "$1" && find . ! -type d ) | while read -r f; do
                ln "$1/$f" "$2/$f"
              done ;;
    copy)     cp -R "$1" "$2" ;;
  esac
}

# One of these exists on every host worth shipping from.
sha256_of() {
  if command -v shasum >/dev/null 2>&1;      then shasum -a 256 "$1"
  elif command -v sha256sum >/dev/null 2>&1; then sha256sum "$1"
  else echo "$0: no shasum or sha256sum" >&2; return 1
  fi
}

REPO=$(cd "$(dirname "$0")/.." && pwd)
PREFIX=
LLVM_BUILD=$REPO/llvm/cmake-build-debug-system
PICOLIBC=$(cd "$REPO/.." && pwd)/picolibc
TARBALL=
TARDIR=

while [ $# -gt 0 ]; do
  case "$1" in
    --prefix)      PREFIX=$2; shift 2 ;;
    --llvm-build)  LLVM_BUILD=$2; shift 2 ;;
    --picolibc)    PICOLIBC=$2; shift 2 ;;
    # Where the archive goes; bare --tarball puts it beside the prefix.
    --tarball)     TARBALL=1
                   case "${2:-}" in ""|-*) shift ;; *) TARDIR=$2; shift 2 ;; esac ;;
    -h|--help)     sed -n '2,24p' "$0"; exit 0 ;;
    *) echo "$0: unknown option $1" >&2; exit 2 ;;
  esac
done
[ -n "$PREFIX" ] || { echo "$0: --prefix is required" >&2; exit 2; }
# One spelling for a Windows path.  The same directory arrives as
# D:\a\_temp, /d/a/_temp or D:/a/_temp depending on who names it -- the
# runner's environment, git-bash, or a native program such as clang -- and
# the checks below compare paths as strings.  The forward-slash Windows form
# is the one every party accepts, meson's cross files included.
winpath() { if [ -n "$HOST_WINDOWS" ]; then cygpath -m "$1"; else printf '%s\n' "$1"; fi; }
PREFIX=$(winpath "$PREFIX")
[ -x "$LLVM_BUILD/bin/clang" ] || { echo "$0: no clang in $LLVM_BUILD/bin" >&2; exit 2; }
[ -f "$PICOLIBC/meson.build" ] || { echo "$0: no picolibc at $PICOLIBC" >&2; exit 2; }
# The -Os libraries are configured with -Doptimization=plain, so that meson
# adds no -O of its own after theirs, and meson has that level only from
# 0.64.  picolibc itself accepts 0.61, the meson of Ubuntu 22.04, so without
# this the roll gets most of the way and then stops at the first -Os library.
meson_version=$(meson --version 2>/dev/null) ||
  { echo "$0: meson is not on the PATH" >&2; exit 2; }
case "$meson_version" in
  0.[0-9].*|0.[0-5][0-9].*|0.6[0-3].*)
    echo "$0: meson $meson_version is too old: the -Os libraries need 0.64 or later" >&2
    exit 2 ;;
esac

say() { echo "==[ $(date '+%H:%M:%S') $* ]=="; }

# ---------------------------------------------------------------- the tools
# What a person invokes, plus what clang invokes for them.  These are copies:
# clang resolves its own path to the real binary, so a symlink into a build
# tree would send the driver looking for its sysroot there instead of here.
say "staging tools from $LLVM_BUILD"
deferred=$(mktemp "${TMPDIR:-/tmp}/mc6809-roll.XXXXXX")
mkdir -p "$PREFIX/bin" "$PREFIX/lib"
staged_bins=
# Named, not globbed.  `bin/clang-*` sweeps up clang-repl, clang-check,
# clang-import-test, clang-installapi, clang-refactor, the offload wrappers
# and clang-tblgen -- three quarters of a gigabyte of programs nobody
# cross-compiling for a 6809 will run, and one of them is a build tool.
# clang-24 is the real binary that `clang` is a link to, so both are here.
for f in "$LLVM_BUILD"/bin/clang$EXE "$LLVM_BUILD"/bin/clang-[0-9]* \
         "$LLVM_BUILD"/bin/clang++$EXE "$LLVM_BUILD"/bin/clang-cpp$EXE \
         "$LLVM_BUILD"/bin/ld.lld$EXE "$LLVM_BUILD"/bin/lld$EXE \
         "$LLVM_BUILD"/bin/llvm-ar$EXE "$LLVM_BUILD"/bin/llvm-nm$EXE \
         "$LLVM_BUILD"/bin/llvm-objcopy$EXE "$LLVM_BUILD"/bin/llvm-objdump$EXE \
         "$LLVM_BUILD"/bin/llvm-ranlib$EXE "$LLVM_BUILD"/bin/llvm-readelf$EXE \
         "$LLVM_BUILD"/bin/llvm-readobj$EXE "$LLVM_BUILD"/bin/llvm-size$EXE \
         "$LLVM_BUILD"/bin/llvm-strip$EXE "$LLVM_BUILD"/bin/lldb$EXE; do
  [ -e "$f" ] || continue
  base=$(basename "$f")
  # Where the build has no symlinks -- Windows -- those links arrive as
  # copies, identical byte for byte to a binary already staged.  Treat them
  # as the links they stand for.
  same=
  if [ ! -L "$f" ]; then
    for r in $staged_bins; do
      cmp -s "$f" "$PREFIX/bin/$r" && { same=$r; break; }
    done
  fi
  if [ -n "$same" ]; then
    echo "$base $same" >> "$deferred"
  elif [ -L "$f" ]; then
    # Upstream ships several of these as links to one binary -- ranlib is
    # llvm-ar, strip is llvm-objcopy, readelf is llvm-readobj -- and they
    # behave differently depending on the name they were called by.  Keep
    # the link, rather than a second copy of the binary.
    #
    # Deferred to a second pass, and resolved here rather than after the cd
    # below because $f can be relative: a symlink may be made before the
    # thing it points at exists, but a hardlink or a copy may not, and
    # `clang` is staged before `clang-24`.
    echo "$base $(basename "$(readlink "$f")")" >> "$deferred"
  else
    cp -p "$f" "$PREFIX/bin/"
    staged_bins="$staged_bins $base"
  fi
done
# lldb is a small program around a large library, found beside the bundle's
# bin/ through the run path the build gave it (@loader_path/../lib,
# $ORIGIN/../lib).  The library comes with the names the build gave it: the
# real file and the links the loader looks for.  Only where the build made
# lldb at all -- the Windows build does not, yet.
if [ -e "$PREFIX/bin/lldb$EXE" ]; then
  found=
  for f in "$LLVM_BUILD"/lib/liblldb.dylib "$LLVM_BUILD"/lib/liblldb.*.dylib \
           "$LLVM_BUILD"/lib/liblldb.so "$LLVM_BUILD"/lib/liblldb.so.*; do
    [ -e "$f" ] || [ -L "$f" ] || continue
    cp -P "$f" "$PREFIX/lib/"
    found=1
  done
  [ -n "$found" ] || { echo "$0: lldb without liblldb in $LLVM_BUILD/lib" >&2; exit 1; }
fi
# Second pass, now that every real binary is in place.
while read -r base linked; do
  [ -n "${base:-}" ] || continue
  ( cd "$PREFIX/bin" && alias_file "$linked" "$base" )
done < "$deferred"
rm -f "$deferred"
( cd "$PREFIX/bin"
  clangbin=$(ls clang-[0-9]* 2>/dev/null | head -1)
  [ -n "$clangbin" ] && alias_file "$clangbin" "clang$EXE"
  [ -f "lld$EXE" ] && alias_file "lld$EXE" "ld.lld$EXE"
  true )

# Names for the target, so nobody has to spell a triple to compile a program.
# Symlinks, not wrapper scripts: clang resolves its own path to the real
# binary before working out where its sysroot is, so a script that execs a
# clang from elsewhere would send it looking beside *that* one.
say "naming the tools for the target"
( cd "$PREFIX/bin"
  for t in clang clang++ ld.lld llvm-ar llvm-nm llvm-objcopy llvm-objdump \
           llvm-ranlib llvm-readelf llvm-size llvm-strip lldb; do
    [ -e "$t$EXE" ] || continue
    short=${t#llvm-}
    short=${short%.lld}
    alias_file "$t$EXE" "mc6809-$short$EXE"
  done
  # And one per target, which the driver reads off its own name.  The .exe
  # is no obstacle to that: parseDriverSuffix strips it before matching, so
  # mc6809-os9-clang.exe still derives its triple from its own name.
  for target in os9 decb; do
    alias_file "clang$EXE" "mc6809-$target-clang$EXE"
    alias_file "clang++$EXE" "mc6809-$target-clang++$EXE"
  done )

# Running one.  The simulators are not part of this bundle -- they are other
# people's programs -- so this finds one and says plainly when it cannot.
cat > "$PREFIX/bin/mc6809-run" <<'RUNNER'
#!/bin/sh
# mc6809-run — run a program built by this toolchain, on whatever simulator
# is to hand.  Which one depends on what the file is, and the file says:
#
#   7f 45 4c 46   an ELF: bare metal, on usim09batch
#   87 cd         an OS-9 program module: NitrOS-9, on usim09pt
#   00            a DECB binary: a CoCo, which nothing here can be
#
# Which processor it needs is read from the ELF header.  An OS-9 module has
# nowhere to record that, so --hd6309 says it.
set -eu
cpu=
case "${1:-}" in
  --hd6309) cpu=6309; shift ;;
  --6809)   cpu=6809; shift ;;
esac
[ $# -ge 1 ] || { echo "usage: mc6809-run [--hd6309] PROGRAM [args...]" >&2; exit 2; }
prog=$1; shift
magic=$(od -An -N2 -tx1 "$prog" | tr -d ' \n')
case "$magic" in
  7f45)
    command -v usim09batch >/dev/null 2>&1 || {
      echo "mc6809-run: usim09batch is not on the PATH; it is part of USim," >&2
      echo "            not of this toolchain." >&2
      exit 127; }
    # An ELF says which processor it needs: e_flags, at offset 36 of a 32-bit
    # big-endian header, has bit 1 for the 6809 and bit 2 for the 6309.  A
    # 6309 program started on a 6809 dies on its first 6309 opcode, with an
    # illegal-instruction message that says nothing about why.
    if [ -z "$cpu" ]; then
      flags=$(od -An -j36 -N4 -tx1 "$prog" | tr -d ' \n')
      # Any low nibble with bit 1 set: a link that mixed 6809 and 6309 objects
      # gives 3, and it still needs a 6309.
      case "$flags" in *[2367abefABEF]) cpu=6309 ;; esac
    fi
    [ "$cpu" = 6309 ] && set -- --hd6309 "$prog" "$@" || set -- "$prog" "$@"
    exec usim09batch "$@" ;;
  87cd)
    # An OS-9 module cannot say which processor it needs: the language byte
    # in its header stays "6809 object" whatever the code is, because that is
    # the only language NitrOS-9 asks for -- its own 6309 build marks its own
    # modules the same way.  So a 6309 module has to be named as one:
    #
    #     mc6809-run --hd6309 program
    #
    # which boots the 6309 NitrOS-9 rather than the ordinary one.
    [ "$cpu" = 6309 ] && { NITROS9_CPU=6309; export NITROS9_CPU; }
    command -v run-mc6809-os9 >/dev/null 2>&1 || {
      echo "mc6809-run: an OS-9 module needs run-mc6809-os9 and a NitrOS-9" >&2
      echo "            image; both live with picolibc and USim, not here." >&2
      exit 127; }
    # Floating point on OS-9 is the FPO9 module, loaded at start-up from the
    # disk the program is on.  This bundle has one, so put it within reach
    # rather than leave a program printing "no floating point module" beside
    # a toolchain that shipped the module.  A program that does no floating
    # point neither looks for it nor minds that it is there.
    if [ -z "${MC6809_FP_MODULE:-}" ]; then
      res=$("$(dirname "$0")/clang" -print-resource-dir 2>/dev/null || true)
      [ -f "$res/lib/mc6809-unknown-os9/FPO9" ] &&
        MC6809_FP_MODULE=$res/lib/mc6809-unknown-os9/FPO9 &&
        export MC6809_FP_MODULE
    fi
    exec run-mc6809-os9 "$prog" "$@" ;;
  00*)
    echo "mc6809-run: this is a DECB binary, for a CoCo.  Nothing here can" >&2
    echo "            run one: LOADM it on a machine or in an emulator." >&2
    exit 127 ;;
  *)
    echo "mc6809-run: $prog is not a program this toolchain builds" >&2
    exit 2 ;;
esac
RUNNER
chmod +x "$PREFIX/bin/mc6809-run"

# This script consumes a completed LLVM build; it does not compile the OS-9
# runtime or need lwasm itself. Reject an old/incomplete runtime up front.
say "staging the compiler's own runtime directory"
resdir=$("$LLVM_BUILD/bin/clang" -print-resource-dir)
os9_runtime=$resdir/lib/mc6809-unknown-os9
for required in libclang_rt.os9.a nitros9-os-calls.json nitros9-os-calls.NOTICE; do
  [ -f "$os9_runtime/$required" ] || {
    echo "$0: missing $os9_runtime/$required; install lwasm with scripts/setup-lwasm.py and rebuild LLVM's OS-9 runtime" >&2
    exit 1
  }
done
mkdir -p "$PREFIX/lib/clang"
cp -R "$resdir" "$PREFIX/lib/clang/"
# Copied from the build tree rather than installed, so the build's own
# marker for the C++ headers comes too; CMake's install leaves it out.
rm -f "$PREFIX"/lib/clang/*/include/c++/.stamp

# The staged compiler has to be the one that finds it, or the bundle is not
# self-contained and every later step would be testing the build tree.
staged_res=$(winpath "$("$PREFIX/bin/clang" -print-resource-dir)")
case "$staged_res" in
  "$PREFIX"/*|/private"$PREFIX"/*) : ;;
  *) echo "$0: the staged clang looks outside the prefix ($staged_res)" >&2
     exit 1 ;;
esac

# ------------------------------------------------------------- the library
# Built by the staged compiler and installed by picolibc's own rules, which
# already put headers in include/ and libraries in lib/.  Tests are off: a
# bundle does not need them, and some of them deliberately do not link.
# What this bundle is, taken from the compiler rather than from a number kept
# here: two records of a version disagree eventually, and the one the user
# gets is the one the compiler prints.
"$PREFIX/bin/clang" --version | head -1 > "$PREFIX/VERSION"
metadata_python=$(command -v python3 || command -v python) || {
  echo "$0: Python 3 is required to record OS-call provenance" >&2; exit 1; }
"$metadata_python" - "$os9_runtime/nitros9-os-calls.json" >> "$PREFIX/VERSION" <<'PYMETA'
import hashlib, json, pathlib, sys
sys.stdout.reconfigure(newline='\n')  # LF on Windows too: the shell keeps a CR
path = pathlib.Path(sys.argv[1])
print('nitros9-c-libs-requested=' + json.loads(path.read_bytes())['revision'])
print('nitros9-os-calls-manifest-sha256=' + hashlib.sha256(path.read_bytes()).hexdigest())
PYMETA
# And which picolibc: the libraries name their sources only by where they
# sit in picolibc's tree, so this says which tree.  `+modified` when the
# checkout had changes to tracked files -- that tree exists nowhere else.
picolibc_rev=$(git -C "$PICOLIBC" rev-parse HEAD 2>/dev/null || echo unknown)
[ -n "$(git -C "$PICOLIBC" status --porcelain --untracked-files=no 2>/dev/null)" ] &&
  picolibc_rev=$picolibc_rev+modified
echo "picolibc=$picolibc_rev" >> "$PREFIX/VERSION"
say "this is $(cat "$PREFIX/VERSION")"

say "generating cross files against $PREFIX"
# Traced into a log: the generator runs under `set -eu`, so a command that
# fails in it ends it at once and says nothing, and its own output says only
# what it wrote.  The trace names the line that stopped it.
gen_log=$PREFIX/.gen-cross.log
MC6809_TOOLCHAIN=$PREFIX sh -x "$PICOLIBC/scripts/gen-mc6809-cross.sh" >"$gen_log" 2>&1 \
  || { echo "$0: generating the cross files failed; the end of $gen_log:" >&2
       tail -20 "$gen_log" >&2; exit 1; }
# Kept only for a failure: it is inside the prefix, so it would ship.
rm -f "$gen_log"
trap '"$PICOLIBC/scripts/gen-mc6809-cross.sh" >/dev/null 2>&1 || true' EXIT

COMMON="-Dformat-default=integer -Dprintf-aliases=false -Dstdio-float=false
        -Dposix-extensions=false -Dsearch-extensions=true -Dwant-libm=false
        -Dmb-capable=false -Dio-long-long=false -Dio-percent-b=true -Dtests=false
        -Dmalloc-clear-allocated=false -Doptimization=s"

# path_maps BUILD -- the -ffile-prefix-map flags for a picolibc build in
# BUILD, one per line.  Without them every library names this machine's
# directories: the picolibc checkout in each __FILE__ and debug line, the
# build directory as each unit's compilation directory, and the prefix, where
# clang's own headers are.  clang matches a map against a path as written,
# and meson writes a source path relative to the build directory, so the
# checkout needs that spelling too, and each path both as given and as the
# file system resolves it (/tmp is /private/tmp on a Mac).  Most specific
# last: the last map wins for debug info, the longest for __FILE__, and in
# this order the two agree.
path_maps() {
  "$metadata_python" - "$PREFIX" "$PICOLIBC" "$1" <<'PYMAPS'
import os, sys
sys.stdout.reconfigure(newline='\n')  # LF on Windows too: the shell keeps a CR
prefix, picolibc, build = sys.argv[1:4]
def relative(path, start):
    try:
        return [os.path.relpath(path, start)]
    except ValueError:  # another drive, on Windows: meson keeps it absolute
        return []
def spellings(path):
    out = [path, os.path.realpath(path)]
    return out + [r for p in out for b in (build, os.path.realpath(build))
                  for r in relative(p, b)]
seen = []
for paths, to in ((spellings(prefix)[:2], 'mc6809-toolchain'),
                  (spellings(picolibc), 'picolibc'),
                  ([build, os.path.realpath(build)], '.')):
    for p in paths:
        p = p.replace(os.sep, '/')
        if p not in seen:
            seen.append(p)
            print('-ffile-prefix-map=%s=%s' % (p, to))
PYMAPS
}

# meson_array FLAG... -- the flags as a meson array, for -Dc_args.
meson_array() {
  "$metadata_python" -c 'import sys; sys.stdout.reconfigure(newline="\n"); print("[" + ",".join(repr(a) for a in sys.argv[1:]) + "]")' "$@"
}

# build_variant TRIPLE SUBDIR CROSS CFLAGS [meson options...]
#   SUBDIR is "" for a triple's default library, or the multilib directory
#   under it -- `hd6309`, say -- for one a rule in multilib.yaml selects.
#   CFLAGS are the variant's own compiler flags, space-separated; the path
#   maps are added to them, so nothing else may pass -Dc_args.
build_variant() {
  triple=$1; subdir=$2; cross=$3; cflags=$4; shift 4
  sysroot=$PREFIX/lib/clang-runtimes/$triple${subdir:+/$subdir}
  # A variant lives in its own directory under the sysroot, holding the
  # libraries directly and its headers in include/ beside them -- the shape
  # clang looks for when multilib.yaml names that directory.
  build=$PREFIX/.build-$triple${subdir:+-$subdir}
  say "building picolibc for $triple"
  rm -rf "$build" "$sysroot"
  # shellcheck disable=SC2086
  libdir=lib; [ -n "$subdir" ] && libdir=.
  # meson judges the prefix by the host machine's rules, and the host is a
  # bare 6809, so on Windows `D:/...` is not an absolute path to it.  There
  # the library is configured for prefix / and installed into the sysroot
  # through DESTDIR, which comes to the same files.  Elsewhere the prefix is
  # the sysroot itself, as picolibc's installed files expect.
  #
  # Git-for-Windows' shell rewrites an argument that looks like a POSIX path
  # into a Windows one before a native program sees it, and `-Dprefix=/`
  # arrived at meson as `-Dprefix=C:/Program Files/Git/`.  MSYS2_ARG_CONV_EXCL
  # exempts that one argument; the cross file's path still needs converting.
  prefix=$sysroot destdir=
  [ -n "$HOST_WINDOWS" ] && { prefix=/; destdir=$sysroot; }
  mkdir -p "$build"
  # shellcheck disable=SC2046 # the maps and flags hold no spaces
  cargs=$(meson_array $cflags $(path_maps "$build"))
  MSYS2_ARG_CONV_EXCL=-Dprefix= \
  meson setup "$build" "$PICOLIBC" --cross-file "$PICOLIBC/scripts/$cross" \
      -Dprefix="$prefix" --libdir="$libdir" --includedir=include \
      -Dc_args="$cargs" -Dcpp_args="$cargs" \
      $COMMON "$@" >"$build.log" 2>&1 \
    || { echo "$0: meson setup failed for $triple; the end of $build.log:" >&2
         tail -20 "$build.log" >&2; exit 1; }
  meson install -C "$build" --quiet ${destdir:+--destdir "$destdir"} >>"$build.log" 2>&1 \
    || { echo "$0: install failed for $triple; see $build.log" >&2; exit 1; }
  # meson writes the header it generates, picolibc.h, in the host's text
  # mode, which on Windows ends every line with CR LF; the headers copied
  # from the checkout end them with LF.  Ending them all with LF makes a
  # library's headers the same bytes whichever host built it.  Not found
  # with grep: Git for Windows' grep drops each CR before it matches, so it
  # finds none.  Each header is stripped, and the copy kept if it differs.
  find "$sysroot/include" -type f | while IFS= read -r header; do
    tr -d '\r' < "$header" > "$header.lf"
    if cmp -s "$header" "$header.lf"; then rm -f "$header.lf"
    else mv "$header.lf" "$header"; fi
  done
  # A variant keeps its headers only when they differ.  The 6309 library is
  # the same C library built for another processor, so its headers are
  # identical to the default's and a second copy would be a megabyte saying
  # so; a floating-point library's picolibc.h differs in one line -- the one
  # that decides whether plain printf can format a double -- so it keeps
  # them, and clang puts that directory ahead of the default.
  #
  # An -Os library keeps none either.  It is found ahead of the -Oz library
  # it was built beside, never in place of it, so the headers a compile
  # sees are that one's.
  case "$subdir" in
    *Os)     rm -rf "$sysroot/include" ;;
    ""|*fp*) : ;;
    *)       rm -rf "$sysroot/include" ;;
  esac
  rm -rf "$build" "$build.log"
}

# The default library for each triple, and a 6309 variant for the two targets
# that have a machine to run on.  multilib.yaml below picks a variant when
# -mcpu says so.  Every further variant is another full picolibc build here
# and another cell to be sure of, so they earn their place one at a time.
OS9_OPTS="-Dpicocrt=false -Dsemihost=false -Dos-os9=true -Dposix-console=true"
HD6309_LINK_OPTS="-Dc_link_args=-mcpu=hd6309 -Dcpp_link_args=-mcpu=hd6309"

# shellcheck disable=SC2086
build_variant mc6809-unknown-unknown "" cross-clang-mc6809-unknown-elf.txt ""
# shellcheck disable=SC2086
build_variant mc6809-unknown-os9 "" cross-clang-mc6809-unknown-os9.txt "" $OS9_OPTS

# DECB: a program EXECed from Disk Extended Color BASIC.  Its console is the
# ROM's, so the check below builds these and looks at the envelope; running
# one needs a CoCo, which is a separate MAME build with Tandy's ROMs.
DECB_OPTS="-Dpicocrt=false -Dsemihost=false -Dos-decb=true -Dposix-console=true"
# shellcheck disable=SC2086
build_variant mc6809-unknown-decb "" cross-clang-mc6809-unknown-decb.txt "" \
    $DECB_OPTS

# NitrOS-9 runs on a 6309 as readily as bare metal does -- a CoCo 3 with the
# chip swapped is the usual way people meet one -- so the OS-9 sysroot gets
# the same variants as bare metal.  So does DECB: the same swapped-chip CoCo
# runs Disk BASIC, and MAME calls that machine `coco3h`.
#
# Floating point is the other axis.  The default libraries are integer-only,
# which keeps a program small and is the right default on a machine with 64K;
# `-mlibc=float` asks for the ones that can format a double and do maths.
# That is a build, not a flag, because picolibc decides it at compile time --
# and it changes a header as well as the code, which is why an fp variant
# keeps its own include directory.
FP_OPTS="-Dformat-default=double -Dstdio-float=true -Dwant-libm=true"

# The third axis is which way the library leans.  COMMON builds for the
# smallest code: meson's optimization=s, which for clang is -Oz.  Each
# library is built again with -Os, which on the 6809 takes about 5% fewer
# cycles and is about 10% larger, into a directory of its own beside the
# first: `Os`, `hd6309-Os`, `fp-Os`, `hd6309-fp-Os`.  The link's -O chooses
# (see write_multilib).  meson has no name for -Os with clang, so such a
# build is given no optimisation level of meson's and the flag itself, in
# the same c_args as the processor where there is one.
for _cpu in "" hd6309; do
  for _fp in "" fp; do
    for _lean in "" Os; do
      [ -z "$_cpu$_fp$_lean" ] && continue  # the defaults are built above
      _dir=
      for _part in $_cpu $_fp $_lean; do _dir=$_dir${_dir:+-}$_part; done
      _opts=""
      [ -n "$_cpu" ] && _opts="$_opts $HD6309_LINK_OPTS"
      [ -n "$_fp" ] && _opts="$_opts $FP_OPTS"
      [ -n "$_lean" ] && _opts="$_opts -Doptimization=plain"
      case "$_lean:$_cpu" in
        :hd6309)   _cargs="-mcpu=hd6309" ;;
        Os:)       _cargs="-Os" ;;
        Os:hd6309) _cargs="-Os -mcpu=hd6309" ;;
        *)         _cargs= ;;
      esac
      # shellcheck disable=SC2086
      build_variant mc6809-unknown-unknown "$_dir" \
          cross-clang-mc6809-unknown-elf.txt "$_cargs" $_opts
      # shellcheck disable=SC2086
      build_variant mc6809-unknown-os9 "$_dir" \
          cross-clang-mc6809-unknown-os9.txt "$_cargs" $OS9_OPTS $_opts
      # DECB gets the processor variant but not the floating-point one: the
      # MC6839 ROM is linked into the program there, and 8K of ROM in a
      # program that has to fit under BASIC is a decision to take
      # deliberately rather than to ship four ways.
      if [ -z "$_fp" ]; then
        # shellcheck disable=SC2086
        build_variant mc6809-unknown-decb "$_dir" \
            cross-clang-mc6809-unknown-decb.txt "$_cargs" $DECB_OPTS $_opts
      fi
    done
  done
done

# What chooses between them.  clang puts <sysroot>/<Dir> on the library path
# ahead of the default, so Dir names the directory holding the libraries and
# the default stays behind it as the fallback.  Each sysroot that has a
# variant needs its own copy: the file is read from the sysroot clang picked
# for the triple, and says nothing about which triple that was.
#
# DECB has no floating-point library, so its file says so instead: a
# `-mlibc=float` there is an error, rather than a program that quietly gets
# the integer printf and prints `%f` as nothing.
write_multilib() {
{
cat <<'YAML'
# Which library a link gets.  A rule matches when its flags are among the ones
# clang worked out for the link.
#
# The triple is deliberately not one of them: this file already lives inside
# the sysroot for a triple, and naming it here would only mean spelling every
# way of writing that triple -- `mc6809-clang` computes `mc6809`, the long
# name computes `mc6809-unknown-unknown`, and a rule naming one would not
# match the other.
MultilibVersion: 1.0

Variants:
# The default needs a rule of its own, or a plain build matches nothing and
# clang says so on every compile.
- Dir: lib
  Flags: [-mcpu=mc6809, -mlibc=integer]
- Dir: hd6309
  Flags: [-mcpu=hd6309, -mlibc=integer]
YAML
if [ "${2:-}" = fp ]; then
cat <<'YAML'
- Dir: fp
  Flags: [-mcpu=mc6809, -mlibc=float]
- Dir: hd6309-fp
  Flags: [-mcpu=hd6309, -mlibc=float]
YAML
fi
cat <<'YAML'
# The same libraries built with -Os: faster, and about a tenth larger.  clang
# names the build a link wants from its -O option: -Os for any optimisation
# but -Oz, and -Oz for -Oz, for -O0 and when nothing is said.  The rules
# above name neither, so they always match; one of these matches as well
# when -Os is wanted, and the later a rule is here the sooner its directory
# is searched.  So an -Os library is found first, with the small one, and
# its headers, behind it.
- Dir: Os
  Flags: [-mcpu=mc6809, -mlibc=integer, -Os]
- Dir: hd6309-Os
  Flags: [-mcpu=hd6309, -mlibc=integer, -Os]
YAML
if [ "${2:-}" = fp ]; then
cat <<'YAML'
- Dir: fp-Os
  Flags: [-mcpu=mc6809, -mlibc=float, -Os]
- Dir: hd6309-fp-Os
  Flags: [-mcpu=hd6309, -mlibc=float, -Os]
YAML
else
cat <<'YAML'
- Error: there is no floating-point C library for this target; leave out -mlibc=float
  Flags: [-mlibc=float]
YAML
fi
cat <<'YAML'

Mappings: []
YAML
} > "$PREFIX/lib/clang-runtimes/$1/multilib.yaml"
}

say "writing multilib.yaml"
write_multilib mc6809-unknown-unknown fp
write_multilib mc6809-unknown-os9 fp
write_multilib mc6809-unknown-decb

# The CFI a debugger unwinds by, in every library and start-up object here:
# each routine's CFI must say where its frame is at every instruction, and
# every hand-written routine must have some.  Wrong CFI shows somebody else's
# frame to whoever stops in the wrong place, and nothing else would notice.
# The build's own tools read it: the bundle ships no llvm-dwarfdump.  It runs
# before the short names below exist: they are the same libraries again, and
# where they are hard links (Windows) they would be checked once per name.
say "checking the CFI"
cfi_python=$(command -v python3 || command -v python) || {
  echo "$0: no python to check the CFI with" >&2; exit 1; }
find "$PREFIX/lib" -type f \( -name '*.a' -o -name 'crt*.o' \) | sort > "$PREFIX/.cfi-objects"
# shellcheck disable=SC2046 # the list is paths this script made, without spaces
if ! "$cfi_python" "$REPO/scripts/mc6809-cfi" check --bindir "$LLVM_BUILD/bin" --require \
       $(cat "$PREFIX/.cfi-objects") > "$PREFIX/.cfi-check.log" 2>&1; then
  grep -v '^mc6809-cfi:' "$PREFIX/.cfi-check.log" | head -20 >&2
  tail -1 "$PREFIX/.cfi-check.log" >&2
  echo "$0: the bundle's CFI is wrong -- see $PREFIX/.cfi-check.log" >&2
  exit 1
fi
tail -1 "$PREFIX/.cfi-check.log"
rm -f "$PREFIX/.cfi-objects" "$PREFIX/.cfi-check.log"

# No library may name the directories it was built in: the checkouts, the
# build trees, this prefix.  Those are this machine's business, they make two
# hosts' libraries differ for no reason, and a debugger shown them looks for
# sources that are not there.  picolibc is mapped above; compiler-rt maps
# itself when the LLVM build has LLVM_USE_RELATIVE_PATHS_IN_FILES on, as a
# release build does.  A development build usually has it off, so there only
# picolibc's libraries are held to it, and the roll says so.  liblldb is a
# program's library, not one a 6809 program links.  On Windows a path may be
# written with either slash.
say "checking for this machine's paths"
paths_scope=$PREFIX/lib
grep -q '^LLVM_USE_RELATIVE_PATHS_IN_FILES:BOOL=ON$' "$LLVM_BUILD/CMakeCache.txt" ||
  { paths_scope=$PREFIX/lib/clang-runtimes
    echo "  $LLVM_BUILD has LLVM_USE_RELATIVE_PATHS_IN_FILES off:" \
         "only picolibc's libraries are checked"; }
"$metadata_python" - "$REPO" "$PICOLIBC" "$LLVM_BUILD" "$PREFIX" \
    > "$PREFIX/.machine-paths" <<'PYPATHS'
import os, sys
sys.stdout.reconfigure(newline='\n')  # LF on Windows too: the shell keeps a CR
seen = set()
for p in sys.argv[1:]:
    for q in (p, os.path.realpath(p)):
        q = q.replace('\\', '/')
        for r in (q, q.replace('/', '\\')):
            if r not in seen:
                seen.add(r)
                print(r)
PYPATHS
leaky=$(find "$paths_scope" -type f ! -name 'liblldb*' -exec \
          grep -l -a -F -f "$PREFIX/.machine-paths" {} + | sort || true)
if [ -n "$leaky" ]; then
  echo "$0: these name the directories they were built in:" >&2
  echo "$leaky" | sed "s|^$PREFIX/|  |" >&2
  echo "  first: $(grep -a -o -F -f "$PREFIX/.machine-paths" \
                   "$(echo "$leaky" | head -1)" | head -1)" >&2
  exit 1
fi
rm -f "$PREFIX/.machine-paths"

# Every header ends its lines with LF, as the checkout's do, whichever host
# built it (see build_variant).  Read as bytes by Python, not by the tools
# that stripped them: Git for Windows' grep cannot see a CR.
say "checking the headers end their lines with LF"
crlf=$("$metadata_python" - "$PREFIX/lib/clang-runtimes" <<'PYCRLF'
import os, sys
sys.stdout.reconfigure(newline='\n')  # LF on Windows too: the shell keeps a CR
root = sys.argv[1]
for d, _, files in os.walk(root):
    for f in files:
        p = os.path.join(d, f)
        rel = os.path.relpath(p, root).replace(os.sep, '/')
        if '/include/' in '/' + rel and b'\r' in open(p, 'rb').read():
            print(rel)
PYCRLF
)
if [ -n "$crlf" ]; then
  echo "$0: these headers end their lines with CR LF:" >&2
  echo "$crlf" | sed 's|^|  |' >&2
  exit 1
fi

# `mc6809-clang` computes the triple `mc6809`, not `mc6809-unknown-unknown`,
# and the sysroot is named after the triple -- so without these the friendly
# name would find no library and say nothing about it.  `mc6809-elf` is the
# other spelling people reach for.
say "linking the bare-metal directories under the names the short forms compute"
( cd "$PREFIX/lib/clang-runtimes"
  for alias in mc6809 mc6809-unknown-unknown-elf mc6809-elf; do
    alias_dir mc6809-unknown-unknown "$alias"
  done )
# The compiler's own runtime directory is named after the triple as well, so
# the short name has to find the builtins there too.
( cd "$PREFIX"/lib/clang/*/lib 2>/dev/null || exit 0
  for alias in mc6809 mc6809-unknown-unknown-elf mc6809-elf; do
    alias_dir mc6809-unknown-unknown "$alias"
  done )

# ----------------------------------------------------------------- the docs
# A bundle should be able to explain itself without the source tree it came
# from, so the guides and the release notes travel with it.
say "staging the documents"
mkdir -p "$PREFIX/share/doc/mc6809"
for doc in MC6809-ReleaseNotes.md MC6809-Toolchain-Build.md \
           MC6809-Toolchain-Usage.md MC6809-OS9.md MC6809-OS9-syscalls.md \
           MC6809-Third-Party.md; do
  [ -f "$REPO/llvm/docs/$doc" ] && cp "$REPO/llvm/docs/$doc" \
      "$PREFIX/share/doc/mc6809/$doc"
done

# The licences travel with the binaries they cover, which their terms ask
# of anyone handing the binaries on: each LLVM project's own (they differ in
# their copyright lines, and compiler-rt adds its own terms), and
# picolibc's, which covers every C library here.  A bundle missing one is
# not shipped.  Each source is given whole and used as given: on Windows
# --picolibc is a drive path such as D:\a\..., which no test for a leading
# '/' recognises; and only the last ':' separates source from name.
mkdir -p "$PREFIX/share/doc/mc6809/licenses"
# This records the exact scope of known notices and the unresolved inherited
# units. It is not represented as a license grant for those units.
cp "$os9_runtime/nitros9-os-calls.NOTICE" \
    "$PREFIX/share/doc/mc6809/licenses/NOTICE-nitros9-c-libs.txt"
for lic in "$REPO/llvm/LICENSE.TXT:LICENSE-llvm.TXT" \
           "$REPO/clang/LICENSE.TXT:LICENSE-clang.TXT" \
           "$REPO/lld/LICENSE.TXT:LICENSE-lld.TXT" \
           "$REPO/compiler-rt/LICENSE.TXT:LICENSE-compiler-rt.TXT" \
           "$REPO/lldb/LICENSE.TXT:LICENSE-lldb.TXT" \
           "$PICOLIBC/COPYING.picolibc:COPYING.picolibc"; do
  from=${lic%:*}; to=${lic##*:}
  cp "$from" "$PREFIX/share/doc/mc6809/licenses/$to" ||
    { echo "$0: no licence at $from" >&2; exit 1; }
done

# The version, as the compiler gives it.  A release build prints its number
# in the parentheses, after the LLVM version and never before it:
#
#   llvm-mc6809 clang version 24.0.0 (llvm-mc6809 1.0-rc1 <rev>)  -> 1.0-rc1
#   llvm-mc6809 clang version 24.0.0git (git@github...git <rev>)  -> 24.0.0git
#
# A working tree has no release number, so its LLVM version stands in.
banner=$(head -1 "$PREFIX/VERSION")
version=$(echo "$banner" | sed -n 's/.*(llvm-mc6809 \([^ )]*\).*/\1/p')
[ -n "$version" ] ||
  version=$(echo "$banner" | sed -n 's/.*clang version \([^ ]*\).*/\1/p')
[ -n "$version" ] || version=unknown

# A paragraph on the debugger, where the build made one.
lldb_note=
if [ -e "$PREFIX/bin/lldb$EXE" ]; then
  lldb_note="
\`bin/mc6809-lldb\` debugs a running program over gdb-remote: start it
under \`usim09batch --gdb=2159 PROGRAM\`, then \`mc6809-lldb PROGRAM\` and
\`gdb-remote localhost:2159\`.  Build with \`-g\`.  See
\`MC6809-Toolchain-Usage.md\`.
"
fi
cat > "$PREFIX/README.md" <<README
# MC6809 toolchain $version

A C compiler, linker, assembler and C library for the Motorola 6809 and the
Hitachi 6309.  Nothing else needs installing, and nothing is baked in: every
path is worked out from the binary that was invoked, so this directory can be
moved or renamed.

    bin/mc6809-clang -mcrt0=semihost hello.c -o hello.elf  # bare metal, on a simulator
    bin/mc6809-os9-clang  hello.c -o hello                 # an OS-9 program module
    bin/mc6809-decb-clang hello.c -o hello.bin             # a CoCo LOADM binary

\`-mcrt0=semihost\` is the start-up for a simulator: it ends the run when
\`main\` returns.  Leave it out for real hardware.  Add \`-mcpu=hd6309\` for
the Hitachi part, and \`-mlibc=float\` for a C library that can format a
double (bare metal and OS-9 only: DECB has no such library, and says so);
both pick libraries as well as code.

\`bin/mc6809-run PROGRAM\` runs one, on whichever simulator suits the file --
USim for bare metal, NitrOS-9 under usim09pt for an OS-9 module.  **The
simulators are not part of this bundle**; they come from USim, which is a
separate program.  An OS-9 module also needs \`run-mc6809-os9\`, from
picolibc's \`scripts/\`, and a NitrOS-9 disk image to boot.  On Windows
nothing here runs a program: \`mc6809-run\` is a shell script and there is
no Windows simulator, so run what you build on another host or on the
machine itself.
$lldb_note
Full documentation is in \`share/doc/mc6809/\`:

  * \`MC6809-ReleaseNotes.md\` -- what changed in each release, and the
    known issues.
  * \`MC6809-Toolchain-Usage.md\` -- what to type, what each target gives you,
    and the limits worth knowing on a 64 KB machine.
  * \`MC6809-Toolchain-Build.md\` -- how this bundle was made and how to check
    one.
  * \`MC6809-OS9.md\` and \`MC6809-OS9-syscalls.md\` -- the OS-9 target in
    detail.
  * \`MC6809-Third-Party.md\` -- the one piece of this toolchain that was not
    written for it: Motorola's MC6839 floating-point ROM, which does all the
    floating-point arithmetic, where it came from and on what footing.
  * \`licenses/\` -- the licences of LLVM, clang, lld, lldb and compiler-rt
    (Apache 2.0 with LLVM exceptions), picolibc, and the scoped nitros9-c-libs
    notice (including unresolved inherited units). These describe what is
    here.

This is \`$banner\`, built from
$(cd "$REPO" && git rev-parse HEAD 2>/dev/null || echo "an unknown revision").
README

# ------------------------------------------------------------------- check
# A bundle that has not compiled and run a program is not known to work.
say "checking the result"
"$PICOLIBC/scripts/check-mc6809-toolchain" "$PREFIX"
case $? in
  0) say "rolled: $PREFIX ($(du -sh "$PREFIX" | cut -f1))" ;;
  # The check says 2 when it could not run -- no simulator, no NitrOS-9 image.
  # That is not a bundle that failed; it is a bundle nobody has tried yet, and
  # calling it either would be wrong.  Still not a success: a release that has
  # never run a program is not one.
  2) echo "$0: rolled, but nothing here could run it -- see above." >&2
     echo "  The bundle is at $PREFIX; it is untested, not broken." >&2
     exit 2 ;;
  *) echo "$0: rolled, but it does not pass its own check" >&2
     exit 1 ;;
esac

# Nothing hidden ships: every dot-file the roll ever left behind was a
# build leftover (a log, a marker) that named where it was built, and a
# user cannot see one to ask what it is.  Name them and stop, rather than
# deleting what nobody has looked at.
hidden=$(cd "$PREFIX" && find . -name '.*' ! -name . | sort)
if [ -n "$hidden" ]; then
  echo "$0: hidden files left in $PREFIX, which would ship:" >&2
  echo "$hidden" >&2
  exit 1
fi

# ------------------------------------------------------------- the tarball
# Only after the check: an archive of a bundle nobody has run is not a
# release, it is a large file.
if [ -n "$TARBALL" ]; then
  parent=$(cd "$(dirname "$PREFIX")" && pwd)
  base=$(basename "$PREFIX")
  # MC6809_BUNDLE_HOST names the host outright.  The Windows builds set it:
  # git-bash's `uname -m` describes the shell, and an x86_64 git-bash runs
  # on an arm64 Windows as readily as on its own.
  if [ -n "${MC6809_BUNDLE_HOST:-}" ]; then
    host=$MC6809_BUNDLE_HOST
  else
    case $(uname -s) in
      MINGW*|MSYS*|CYGWIN*) host=windows-$(uname -m) ;;
      *) host=$(uname -s | tr '[:upper:]' '[:lower:]')-$(uname -m) ;;
    esac
  fi
  name=mc6809-toolchain-$version-$host
  : "${TARDIR:=$parent}"
  mkdir -p "$TARDIR"
  TARDIR=$(cd "$TARDIR" && pwd)

  # The archive unpacks into a directory named for what it is, whatever the
  # prefix happened to be called while it was built.
  # A tar everywhere, because a tar records a hardlink and a .zip cannot:
  # every name for clang, and every alias directory, would be its own copy,
  # and the Windows bundle unpacked to 1.1 GB of which 0.9 GB was repeats.
  # Windows gets gzip, the one compression the tar.exe that comes with
  # Windows 10 can unpack; xz everywhere else.
  if [ -n "$HOST_WINDOWS" ]; then archive=$name.tar.gz; else archive=$name.tar.xz; fi
  say "packing $archive"
  # The prefix is packed where it is and its top directory renamed inside
  # the archive. Renaming the directory itself fails on Windows while
  # anything still has a file in it open, and a copy would turn every
  # hardlink back into a file of its own. The rename leaves symlink
  # targets alone (S) and follows hardlink targets, so hardlinks survive.
  # GNU tar (Linux, Git for Windows) spells it --transform, bsdtar (macOS) -s.
  tar_as() {  # tar_as DIR NAME: tar DIR to stdout, as NAME
    if [ "$1" = "$2" ]; then tar -cf - "$1"; return; fi
    re=$(printf '%s' "$1" | sed 's/[][\.*^$]/\\&/g')
    if tar --version 2>/dev/null | grep -q 'GNU tar'; then
      tar --transform "s|^$re/|$2/|S" --transform "s|^$re\$|$2|S" -cf - "$1"
    else
      tar -s "|^$re/|$2/|S" -s "|^$re\$|$2|S" -cf - "$1"
    fi
  }
  packed=0
  if [ -n "$HOST_WINDOWS" ]; then
    ( cd "$parent" && tar_as "$base" "$name" | gzip -9 > "$TARDIR/$archive" ) || packed=$?
  else
    # xz -T0 uses every core; the single-threaded default takes many minutes
    # over a toolchain.
    ( cd "$parent" && tar_as "$base" "$name" | xz -T0 -6 > "$TARDIR/$archive" ) || packed=$?
  fi
  [ "$packed" -eq 0 ] || { echo "$0: packing $archive failed" >&2; exit 1; }

  ( cd "$TARDIR" && sha256_of "$archive" > "$archive.sha256" )
  say "packed: $TARDIR/$archive ($(du -h "$TARDIR/$archive" | cut -f1))"
  say "        $(cat "$TARDIR/$archive.sha256")"
fi
