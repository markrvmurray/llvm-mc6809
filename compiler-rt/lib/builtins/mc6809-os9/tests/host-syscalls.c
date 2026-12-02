/* Compile the real adapters with separate host storage. Attribute removal
 * makes the target's ELF aliases ordinary unused declarations on any host.
 * None of these substitutions changes an adapter's body. */
#define errno os9_test_errno
#define __attribute__(attributes)
#include "../syscalls.c"
