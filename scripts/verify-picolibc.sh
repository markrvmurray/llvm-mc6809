#!/bin/bash
# verify-picolibc.sh — compile picolibc's libc with the machine verifier on.
#
#   scripts/verify-picolibc.sh [PICOLIBC_DIR [LEVEL...]]
#
# Recompiles every object of libc.a in each configured picolibc build
# directory PICOLIBC_DIR/builddir-mc6809-LEVEL, with the build's own command
# plus `-mllvm -verify-machineinstrs`, output discarded: the build directory
# and its objects are not touched. The compiler is whichever the build
# directory was configured with (the meson cross file names it).
#
# PICOLIBC_DIR defaults to ~/GitHub/picolibc; LEVELs default to
# O0 O2 Os-hd6309 os9-Os Os-hd6309-fp -- no optimisation, both CPUs, the
# OS-9 target, and the 6309 with floating point (the math library, and the
# long and long long work that goes through Q) -- about 3,400 compiles.
# JOBS sets the parallelism (default 16).
#
# The verifier checks after every pass what the backend's lit tests check
# only where someone wrote a test: operands an instruction's description
# declares, registers read where nothing defined them, and so on. A
# failure is often not wrong code yet, but it is a liveness or operand
# record a later pass may trust.
#
# For each compile that fails, prints the level, the object, the pass the
# verifier ran after, the complaint, and the function and instruction.
# Exit status 0 means every compile passed.
set -u

pico=${1:-$HOME/GitHub/picolibc}
[ $# -ge 1 ] && shift
levels=${*:-O0 O2 Os-hd6309 os9-Os Os-hd6309-fp}
jobs=${JOBS:-16}

# One compile: "BUILD_DIR OBJECT" on stdin's line.
one() {
  bd=$1 o=$2
  cd "$bd" || exit 0
  cmd=$(ninja -t commands "$o" | tail -1)
  out=$(printf '%s\n' "$cmd" | sed -e "s| -o $o | -o /dev/null |" -e "s| -c | -c -mllvm -verify-machineinstrs |" -e "s| -MD -MQ [^ ]* -MF [^ ]*||" | bash 2>&1)
  rc=$?
  [ $rc -eq 0 ] && exit 0
  printf '%s\n' "$out" | awk -v lvl="${bd##*/builddir-mc6809-}" -v obj="$o" -v rc=$rc '
    /^# After /{pass=$0; sub(/^# After /,"",pass)}
    /^\*\*\* Bad machine code:/ && !what {what=$0; sub(/^\*\*\* Bad machine code: */,"",what); sub(/ *\*\*\*$/,"",what); p=pass}
    what && /^- function:/ && !fn {fn=$0; sub(/^- function: */,"",fn)}
    what && /^- instruction:/ && !mi {mi=$0; sub(/^- instruction: */,"",mi); sub(/, debug-location.*/,"",mi)}
    END {
      if (what) printf "FAIL\t%s\t%s\n\tafter: %s\n\t%s\n\tin %s: %s\n", lvl, obj, p, what, fn, mi
      else printf "FAIL\t%s\t%s\n\tcompile failed (rc %s), not a verifier report\n", lvl, obj, rc
    }'
}
export -f one

list=$(mktemp)
trap 'rm -f "$list"' EXIT
for l in $levels; do
  bd=$pico/builddir-mc6809-$l
  if [ ! -f "$bd/build.ninja" ]; then
    echo "verify-picolibc: $bd is not a configured build directory" >&2
    exit 2
  fi
  ninja -C "$bd" -t targets all | grep -oE '^libc\.a\.p/[^:]*\.o' | sort -u | sed "s|^|$bd |" >> "$list"
done

total=$(wc -l < "$list" | tr -d ' ')
report=$(xargs -P "$jobs" -L 1 bash -c 'one "$0" "$1"' < "$list")
fails=$(printf '%s' "$report" | grep -c '^FAIL' || true)
[ -n "$report" ] && printf '%s\n' "$report"
echo "verify-picolibc: $total compiles at $levels; $fails failed"
[ "$fails" -eq 0 ]
