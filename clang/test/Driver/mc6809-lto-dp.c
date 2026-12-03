// Direct-page allocation at link time is not finished, so the driver refuses
// its flags rather than pass them on.  (It no longer touches stack frames,
// which it used to miscompile; what it does with global variables has not
// been made fit for this processor yet.)
//
// RUN: not %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=16 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=LTODP
// RUN: not %clang -### --target=mc6809-unknown-os9 -flto -mlto-dp=16 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=LTODP
// RUN: not %clang -### --target=mc6809-unknown-unknown -flto -mlto-dp=16 -mreserve-dp=4 %s 2>&1 \
// RUN:   | FileCheck %s --check-prefixes=LTODP,RESERVE
// RUN: %clang -### --target=mc6809-unknown-unknown -flto %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=NONE

// LTODP: error: '-mlto-dp=16' is not supported yet: direct-page allocation is not finished
// RESERVE: error: '-mreserve-dp=4' is not supported yet: direct-page allocation is not finished
// LTODP-NOT: -dp-avail

// NONE-NOT: error:
// NONE-NOT: -dp-avail

int main(void) { return 0; }
