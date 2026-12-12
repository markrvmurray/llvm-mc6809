#!/bin/sh
# check-notrun.sh LOG ALLOWED
#
# Holds a reduced bundle check to the cases its host cannot run.  LOG is the
# output of picolibc's check-mc6809-toolchain; ALLOWED is an extended regular
# expression.  Every case the check did not run says so on a line of its
# own, `---- LABEL: not checked -- REASON` (or, for the corpus, `---- corpus:
# N program(s) ... not run -- REASON`), and each of those, without the
# dashes, must match ALLOWED: a CI runner has no NitrOS-9 image and no
# CoCo ROMs, and a Windows host no simulator at all, but a case skipped for
# any other reason is one that stopped being attempted.
#
# This replaces a count of the cases not run, which went stale each time the
# bundle gained a library variant -- each brings an OS-9 case of its own --
# and said nothing about which case had gone.  The pass floor stays with the
# caller: it is what notices cases disappearing altogether.
set -eu
[ $# -eq 2 ] || { echo "usage: $0 LOG ALLOWED" >&2; exit 2; }
log=$1; allowed=$2
[ -f "$log" ] || { echo "$0: no check log at $log" >&2; exit 1; }
skipped=$(sed -n 's/^---- *//p' "$log")
[ -n "$skipped" ] || exit 0
unexpected=$(printf '%s\n' "$skipped" | grep -Ev -- "$allowed" || true)
if [ -n "$unexpected" ]; then
  echo "$0: not run, and not for a reason this host is known to have:" >&2
  printf '%s\n' "$unexpected" | sed 's/^/  /' >&2
  exit 1
fi
printf '%s\n' "$skipped" | wc -l | awk '{print $1 " case line(s) not run, each for a reason this host is known to have"}'
