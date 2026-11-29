//===-- syscalls.c - OS-9 / NitrOS-9 POSIX-style system calls -------------===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// The out-of-line half of the OS-9 system-call layer: errno, the POSIX-style
// _exit/_read/_write, and their NitrOS-9 names. The calls themselves are the
// native assembly entries from nitros9-c-libs; nothing here touches a register by hand.
//
//===----------------------------------------------------------------------===//

#include <os9.h>

// The C library's when one is linked (picolibc's is a plain int too); this
// definition serves programs without one.
#ifdef OS9_HOST_ADAPTER_TEST
#include <errno.h>
#else
__attribute__((weak)) int errno;
#endif

// The floating-point module crt1 linked, if this program has one.
extern void *__os9_fp_module;

// F$Exit takes the status in B and does not return.  Every way out of a
// program comes through here -- a return from main, exit(), abort() -- so
// this is where a linked module is given back: the kernel does not unlink
// what a process linked, and a module nobody gives back stays in memory
// with nobody using it.
__attribute__((noreturn)) void _exit(int status) {
  if (__os9_fp_module) {
    void *fp = __os9_fp_module;
    __os9_fp_module = 0;
    __os9_unlink(fp);
  }
  n9_exit(status);
  __builtin_unreachable();
}

// Bytes written, or -1 with errno set.
int _write(int fd, const void *buf, int n) {
  int error = _os_write(fd, buf, &n);
  if (error) { errno = error; return -1; }
  return n;
}

// Bytes read (0 at end of file), or -1 with errno set.
int _read(int fd, void *buf, int n) {
  int error = _os_read(fd, buf, &n);
  if (error) { errno = error; return -1; }
  return n;
}

// The same functions under their OS-9 names. Darwin host tests cannot emit ELF aliases.
#ifndef OS9_HOST_ADAPTER_TEST
__attribute__((noreturn, alias("_exit"))) void F$Exit(int status);
__attribute__((alias("_write"))) int I$Write(int fd, const void *buf, int n);
__attribute__((alias("_read"))) int I$Read(int fd, void *buf, int n);

#endif
