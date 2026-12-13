#!/bin/sh
# compare-bundle-runtimes.sh BUNDLE.tar.xz BUNDLE.tar.gz...
#
# The target's files in a bundle -- the C libraries, the start-up objects,
# the compiler's runtime, their headers -- come from the same sources and the
# same compiler revision on every host, so they must be the same bytes on
# every host.  If the code differs, the compiler decides differently
# depending on the machine it runs on, and a program built on one host is not
# the program built on another; if only the debug information or a header
# differs, the host has leaked into them -- its path separator, its line
# endings.  This compares the whole files across bundles and names every one
# that differs, or that some bundle lacks.
#
# Only the target's files are compared: the tools in bin/ are host programs
# and differ by nature.  Exit status 0 when all agree, 1 when not, 2 on
# misuse.
set -eu

[ $# -ge 2 ] || { echo "usage: $0 BUNDLE.tar.xz BUNDLE.tar.gz..." >&2; exit 2; }

work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT

sha() { if command -v sha256sum >/dev/null; then sha256sum "$@"; else shasum -a 256 "$@"; fi; }

n=0
for archive; do
  n=$((n + 1))
  name=$(basename "$archive"); name=${name%.tar.*}
  mkdir "$work/$n"
  # Every bundle has one top directory.  tar finds the compression itself:
  # the Windows bundles are .tar.gz.
  tar -xf "$archive" -C "$work/$n"
  top=$(find "$work/$n" -mindepth 1 -maxdepth 1 -type d)
  # -L: the directories named for the short triples are symlinks on Unix
  # and real directories on Windows, so follow them and both list the same.
  ( cd "$top" &&
    find -L lib/clang-runtimes lib/clang -type f 2>/dev/null | LC_ALL=C sort |
      while IFS= read -r f; do printf '%s %s\n' "$(sha "$f" | cut -c1-64)" "$f"; done
  ) > "$work/$n.sums"
  printf '%s\n' "$name" > "$work/$n.name"
  [ -s "$work/$n.sums" ] || { echo "$0: $name holds no target files" >&2; exit 2; }
done

# Every path any bundle has; for each, every bundle's hash (`-` if absent).
i=1; files=; names=
while [ $i -le $n ]; do
  files="$files $work/$i.sums"; names="$names|$(cat "$work/$i.name")"; i=$((i + 1))
done
# shellcheck disable=SC2086 # the scratch paths hold no spaces
awk -v n="$n" -v names="${names#|}" '
  FNR == 1 { k++ }
  { h[$2, k] = $1; if (!($2 in seen)) { seen[$2] = 1; order[++total] = $2 } }
  END {
    split(names, name, "|")
    for (t = 1; t <= total; t++) {
      p = order[t]; same = 1
      for (b = 1; b <= n; b++) {
        v[b] = ((p, b) in h) ? h[p, b] : "-"
        if (v[b] != v[1]) same = 0
      }
      if (same) continue
      if (!bad++) print "files that are not the same in every bundle:"
      print "  " p
      for (b = 1; b <= n; b++) printf "    %-12s %s\n", substr(v[b], 1, 12), name[b]
    }
    if (bad) { printf "%d of %d target files differ between the %d bundles\n", bad, total, n; exit 1 }
    printf "all %d target files are identical in the %d bundles\n", total, n
  }' $files
