// RUN: %clang_cc1 -triple mc6809-unknown-unknown -fsyntax-only -verify %s
// RUN: %clang_cc1 -triple mc6809-unknown-os9 -fsyntax-only -verify %s

// The current function's frame address and return address are supported.
// One further out is not: a function keeps no link to its caller's frame.

void *frame(void) { return __builtin_frame_address(0); }
void *ret(void) { return __builtin_return_address(0); }

void *frame1(void) { return __builtin_frame_address(1); }  // expected-error {{__builtin_frame_address with a level other than 0 is not supported on the MC6809: a function keeps no link to its caller's frame}}
void *ret2(void) { return __builtin_return_address(2); }   // expected-error {{__builtin_return_address with a level other than 0 is not supported on the MC6809: a function keeps no link to its caller's frame}}
