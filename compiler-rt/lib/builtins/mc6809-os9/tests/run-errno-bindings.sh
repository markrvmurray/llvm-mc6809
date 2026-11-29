#!/usr/bin/env bash
set -eu
os_calls=${1:?usage: run-errno-bindings.sh /path/to/nitros9-c-libs}
here=$(cd "$(dirname "$0")/.." && pwd)
work=$(mktemp -d)
trap 'rm -rf "$work"' EXIT
mkdir -p "$work/include"
cp "$os_calls/include/os9raw.h" "$work/include/"
"${HOST_CC:-cc}" -std=c99 -Wall -Wextra -Werror -fdollars-in-identifiers -DOS9_HOST_ADAPTER_TEST \
    -I"$os_calls/os9/include" -I"$work/include" \
    "$here/syscalls.c" "$here/tests/errno-bindings.c" -o "$work/test"
"$work/test"
echo 'OS-9 runtime errno conversion: PASS (four success/failure cases)'
