// Debug paths for the 6809 are written with '/' on every host.  A Windows
// host spells a -I directory, and the paths it joins to find a header, with
// '\'; there %S and %{fs-sep} are '\', so this test checks the conversion
// there and checks the paths are left alone elsewhere.  The header found
// beside its includer is joined twice: its includer's directory with
// "Inputs/debug-paths/beside.h", then that with "../debug-paths/joined.h".

// RUN: %clang_cc1 -triple mc6809-unknown-unknown -debug-info-kind=limited \
// RUN:   -dwarf-version=5 -fdebug-compilation-dir=. -fdebug-prefix-map=%S=src \
// RUN:   -I %S%{fs-sep}Inputs%{fs-sep}debug-paths -emit-llvm -o - %s \
// RUN:   | FileCheck %s

#include <searched.h>
#include "Inputs/debug-paths/beside.h"

searched_t s;
beside_t b;
joined_t j;

// CHECK-DAG: !DIFile(filename: "src/debug-paths-slash.c", directory: ""
// CHECK-DAG: !DIFile(filename: "src/Inputs/debug-paths/searched.h", directory: ""
// CHECK-DAG: !DIFile(filename: "src/Inputs/debug-paths/beside.h", directory: ""
// CHECK-DAG: !DIFile(filename: "src/Inputs/debug-paths/../debug-paths/joined.h", directory: ""
