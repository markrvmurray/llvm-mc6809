// -mlto-dp=N tells the compiler the program has N bytes of direct page to
// spare.  At link-time optimisation the driver hands them to the code
// generator (-dp-avail), which puts global variables in them; -mreserve-dp=M
// keeps M back.
//
// RUN: %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=16 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=LTODP
// RUN: %clang -### --target=mc6809-unknown-os9 -flto -mlto-dp=16 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=LTODP
// RUN: %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=16 -mreserve-dp=4 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=RESERVE
// RUN: %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=16 -mreserve-dp=16 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=NONE
// RUN: %clang -### --target=mc6809-unknown-unknown -flto %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=NONE
// RUN: not %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=lots %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=BAD
// RUN: not %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=4 -mreserve-dp=8 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=OVER

// LTODP: "-mllvm" "-dp-avail=16"
// RESERVE: "-mllvm" "-dp-avail=12"

// NONE-NOT: error:
// NONE-NOT: -dp-avail

// BAD: error: invalid direct page amount: lots; direct page amounts must be unsigned integers
// OVER: error: reserved more direct page than available: 8; cannot reserve more bytes than -mlto-dp gives the compiler

int main(void) { return 0; }
