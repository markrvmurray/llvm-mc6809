#!/bin/sh
# lldb-usim.sh LLDB USIM ELF COMMANDS [USIM OPTIONS...]
#
# Run ELF under usim09batch's gdb-remote server and drive it with lldb.
# Any further arguments go to usim09batch (--hd6309, say).
# usim picks a free port and writes it to a file before it waits for the
# debugger; once that file appears, lldb connects, sources COMMANDS, and
# exits when they run out (stdin is /dev/null).  lldb's own output goes to
# stdout for FileCheck; usim's exit status is printed last.
#
# lldb is run with -s rather than -b: batch mode treats a stop on a signal
# as a crash and drops the commands after it, and a program stops with
# SIGTRAP in _exit before its exit is reported.
set -u
lldb=$1 usim=$2 elf=$3 cmds=$4
shift 4
dir=$(mktemp -d "${TMPDIR:-/tmp}/lldb-usim.XXXXXX") || exit 1
trap 'kill "$usim_pid" 2>/dev/null; rm -rf "$dir"' EXIT

"$usim" --timeout=10000000 "$@" --gdb-port-file="$dir/port" "$elf" \
  > "$dir/usim.out" 2>&1 &
usim_pid=$!

i=0
while [ ! -s "$dir/port" ]; do
  i=$((i + 1))
  if [ "$i" -gt 100 ] || ! kill -0 "$usim_pid" 2>/dev/null; then
    echo "lldb-usim: usim09batch never offered a port" >&2
    cat "$dir/usim.out" >&2
    exit 1
  fi
  sleep 0.1
done

{
  printf 'target create "%s"\n' "$elf"
  printf 'gdb-remote localhost:%s\n' "$(cat "$dir/port")"
  cat "$cmds"
} > "$dir/cmds"

"$lldb" --no-lldbinit -s "$dir/cmds" < /dev/null
echo "lldb-usim: lldb exit $?"
wait "$usim_pid"
echo "lldb-usim: usim exit $?"
