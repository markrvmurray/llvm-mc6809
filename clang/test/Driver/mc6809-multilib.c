// A sysroot may hold more than one library, with multilib.yaml saying which
// flags choose which.  The rules do not name the triple: the file already
// lives inside the sysroot for one, and naming it would mean spelling every
// way of writing it -- `mc6809-clang` computes `mc6809` where the long name
// computes `mc6809-unknown-unknown`.  clang puts <sysroot>/<Dir> on the library path ahead
// of the default, so a variant is found first and the default stays behind
// it as the fallback.
//
// RUN: rm -rf %t && mkdir -p %t/sysroot/lib %t/sysroot/include
// RUN: mkdir -p %t/sysroot/hd6309 %t/sysroot/fp/include
// RUN: mkdir -p %t/sysroot/Os %t/sysroot/fp-Os
// RUN: touch %t/sysroot/lib/libc.a %t/sysroot/hd6309/libc.a %t/sysroot/fp/libc.a
// RUN: touch %t/sysroot/Os/libc.a %t/sysroot/fp-Os/libc.a
// RUN: echo 'MultilibVersion: 1.0'                             > %t/sysroot/multilib.yaml
// RUN: echo 'Variants:'                                       >> %t/sysroot/multilib.yaml
// RUN: echo '- Dir: lib'                                      >> %t/sysroot/multilib.yaml
// RUN: echo '  Flags: [-mcpu=mc6809, -mlibc=integer]'         >> %t/sysroot/multilib.yaml
// RUN: echo '- Dir: hd6309'                                   >> %t/sysroot/multilib.yaml
// RUN: echo '  Flags: [-mcpu=hd6309, -mlibc=integer]'         >> %t/sysroot/multilib.yaml
// RUN: echo '- Dir: fp'                                       >> %t/sysroot/multilib.yaml
// RUN: echo '  Flags: [-mcpu=mc6809, -mlibc=float]'           >> %t/sysroot/multilib.yaml
// RUN: echo '- Dir: Os'                                       >> %t/sysroot/multilib.yaml
// RUN: echo '  Flags: [-mcpu=mc6809, -mlibc=integer, -Os]'    >> %t/sysroot/multilib.yaml
// RUN: echo '- Dir: fp-Os'                                    >> %t/sysroot/multilib.yaml
// RUN: echo '  Flags: [-mcpu=mc6809, -mlibc=float, -Os]'      >> %t/sysroot/multilib.yaml
// RUN: echo 'Mappings: []'                                    >> %t/sysroot/multilib.yaml

// Plain 6809 gets the default library, and no complaint about matching
// nothing -- which is what happens if the default has no rule of its own.
// RUN: %clang --target=mc6809-unknown-unknown --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=PLAIN
// PLAIN-NOT: warning: no multilib
// PLAIN-NOT: -L{{.*}}hd6309
// PLAIN-NOT: -L{{.*}}Os
// PLAIN: "-L{{.*}}sysroot{{/|\\\\}}lib"

// So does `-mcpu=6809`, the 6809 spelled the short way.
// RUN: %clang --target=mc6809-unknown-unknown -mcpu=6809 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=PLAIN

// -mcpu=hd6309 gets the variant first, then the default.
// RUN: %clang --target=mc6809-unknown-unknown -mcpu=hd6309 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=HD6309
// HD6309-NOT: warning: no multilib
// HD6309: "-L{{.*}}sysroot{{/|\\\\}}hd6309" "-L{{.*}}sysroot{{/|\\\\}}lib"

// `-mcpu=6309` is the same processor spelled differently, and must choose the
// same library.
// RUN: %clang --target=mc6809-unknown-unknown -mcpu=6309 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=HD6309

// A library variant may differ in its headers as well as its code, and the
// floating-point one does: picolibc.h decides there whether plain printf can
// format a double.  So the variant's include directory goes ahead of the
// default's -- and a variant without one (the 6309 library shares the
// default headers) must not add a directory that is not there.
// RUN: %clang --target=mc6809-unknown-unknown -mlibc=float --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=FLOAT
// FLOAT-NOT: warning: no multilib
// FLOAT: "-internal-isystem" "{{.*}}sysroot{{/|\\\\}}fp{{/|\\\\}}include"
// FLOAT: "-internal-isystem" "{{.*}}sysroot{{/|\\\\}}include"
// FLOAT: "-L{{.*}}sysroot{{/|\\\\}}fp" "-L{{.*}}sysroot{{/|\\\\}}lib"

// RUN: %clang --target=mc6809-unknown-unknown -mcpu=hd6309 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=NOVARINC
// NOVARINC-NOT: "-internal-isystem" "{{.*}}hd6309{{/|\\\\}}include"

// Each library may be there twice: built with -Oz, which is the one in the
// directories above, and built with -Os, faster and larger, in a directory
// of its own.  The link's -O chooses.  One that asks for no optimisation,
// for -O0 or for -Oz gets the small library and never sees the other.
// RUN: %clang --target=mc6809-unknown-unknown -O0 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=PLAIN
// RUN: %clang --target=mc6809-unknown-unknown -Oz --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=PLAIN
// RUN: %clang --target=mc6809-unknown-unknown -O2 -Oz --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=PLAIN

// Any other -O gets the -Os library, with the small one behind it: a rule
// for it comes after the small library's own and both match, so its
// directory is searched first and anything it lacks is still found.
// RUN: %clang --target=mc6809-unknown-unknown -Os --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// RUN: %clang --target=mc6809-unknown-unknown -O1 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// RUN: %clang --target=mc6809-unknown-unknown -O2 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// RUN: %clang --target=mc6809-unknown-unknown -O3 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// RUN: %clang --target=mc6809-unknown-unknown -Og --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// RUN: %clang --target=mc6809-unknown-unknown -Oz -O2 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=SPEED
// SPEED-NOT: warning: no multilib
// SPEED: "-L{{.*}}sysroot{{/|\\\\}}Os" "-L{{.*}}sysroot{{/|\\\\}}lib"

// It has no headers of its own: the floating-point one is found behind the
// floating-point library's, whose headers it uses.
// RUN: %clang --target=mc6809-unknown-unknown -mlibc=float -O2 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=FLOATSPEED
// FLOATSPEED-NOT: warning: no multilib
// FLOATSPEED: "-internal-isystem" "{{.*}}sysroot{{/|\\\\}}fp{{/|\\\\}}include"
// FLOATSPEED: "-L{{.*}}sysroot{{/|\\\\}}fp-Os" "-L{{.*}}sysroot{{/|\\\\}}fp"

// A sysroot from before there were two has rules that name no -O, and they
// match as they did: the processor's library, whatever the link's -O.
// RUN: %clang --target=mc6809-unknown-unknown -mcpu=hd6309 -O2 --sysroot=%t/sysroot -### %s 2>&1 \
// RUN:   | FileCheck %s --check-prefix=HD6309

int main(void) { return 0; }
