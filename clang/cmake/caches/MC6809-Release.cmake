# MC6809-Release.cmake
# Configure llvm-mc6809 for a build somebody else will use.
#   cmake -C [path-to-this-file] -G Ninja -S llvm -B build
#
# The development cache builds Debug with assertions, and its clang reports
# LLVM's own `24.0.0git` with the repository and revision, which is what a
# working tree should say.  A release, and a candidate for one, says something
# different; the differences live here rather than as flags somebody has to
# remember.
include(${CMAKE_CURRENT_LIST_DIR}/MC6809.cmake)

set(CMAKE_BUILD_TYPE Release CACHE STRING "" FORCE)
set(LLVM_ENABLE_ASSERTIONS OFF CACHE BOOL "" FORCE)

# **Edit this line for each candidate**: 1.1.0-rc1, 1.1.0-rc2, then 1.1.0.  A
# candidate is built exactly like the release it is a candidate for, so the
# only thing that changes between them is this string.
#
# It cannot be overridden with `-DMC6809_RELEASE=`: cmake reads this file
# before it applies any -D, so the two strings below are already derived from
# whatever this line said.  A one-off build with a different number sets those
# two directly instead:
#
#   -DCLANG_REPOSITORY_STRING="llvm-mc6809 X"
#
# and not -DPACKAGE_VENDOR=, which sets what llc reports while clang goes on
# reporting the number below -- a split identity, and the roll script names
# the bundle from clang.
set(MC6809_RELEASE "SNAPSHOT-20261213" CACHE STRING "Which llvm-mc6809 release this is")

# Forced, and all three of them: clang and lld copy PACKAGE_VENDOR into their
# own cache entries the first time a tree is configured and keep what they
# copied, so setting only PACKAGE_VENDOR leaves a carried-over cache saying
# something else.  A vendor with a number in it is the one thing that must
# never reach a release (see below).
set(PACKAGE_VENDOR "llvm-mc6809" CACHE STRING "" FORCE)
set(CLANG_VENDOR "llvm-mc6809" CACHE STRING "" FORCE)
set(LLD_VENDOR "llvm-mc6809" CACHE STRING "" FORCE)

# The number goes *after* the version, in the parentheses where the
# repository and revision are printed, and never before it: a build system
# reads the first dotted number in the banner as the compiler's version, so a
# number ahead of "clang version 24.0.0" makes meson see clang 1.0 and refuse
# to build anything.  So:
#
#   clang --version   llvm-mc6809 clang version 24.0.0 (llvm-mc6809 1.1.0 rev)
#   ld.lld --version  llvm-mc6809 LLD 24.0.0 (<repository> rev)
#
# Only clang carries the number, and that is deliberate.  The obvious way to
# give it to lld and the llvm tools as well is LLVM_FORCE_VC_REPOSITORY --
# but forcing the repository without also forcing the revision makes
# GenerateVersionFromVCS leave the revision undefined, and both tools then
# print no revision at all.  Trading the revision for the release number is a
# bad bargain: the number is in clang's banner, in <prefix>/VERSION and in
# the bundle README, while the revision is the only thing that says which
# source built this.
set(CLANG_REPOSITORY_STRING "llvm-mc6809 ${MC6809_RELEASE}" CACHE STRING "" FORCE)

# LLVM appends `git` to its version to say "this is not a release of LLVM".
# On a release of *this* it is noise: the release number is in the vendor
# string beside it, and clang and lld still print the repository and the
# revision they were built from.  It comes back by itself in any development
# build, which uses MC6809.cmake and never reads this file.
set(LLVM_VERSION_SUFFIX "" CACHE STRING "" FORCE)

# What ships names its sources by where they sit in the tree --
# `compiler-rt/lib/builtins/udivsi3.c` -- not by where the building machine
# kept the tree, in every __FILE__ and debug line.  That covers the
# compiler-rt builtins and start-up objects as well as the tools: the builtins
# read the switch themselves (they are a project of their own).  The roll
# script refuses a bundle in which any library still names the building
# machine's directories.
set(LLVM_USE_RELATIVE_PATHS_IN_FILES ON CACHE BOOL "" FORCE)

# lldb, for a build that includes it (the release's Linux and macOS hosts).
# It is in the bundle to debug a program running on a simulator or a board
# over gdb-remote, and it is shaped for that and for being unpacked anywhere:
#
#   * libxml2 is required, not left to chance: the register layout of an
#     MC6809 arrives from the gdb server as target.xml, and an lldb built
#     without libxml2 cannot read it -- it would connect and then know no
#     registers.  The library is part of every macOS and of nearly every
#     Linux installation.
#   * no scripting: a Python or Lua lldb is tied to the exact interpreter
#     version it was built against, which the machine it is unpacked on
#     need not have.
#   * line editing and the curses UI only where the libraries come with the
#     operating system, macOS.  On Linux they are not certain to be there,
#     and a missing shared library stops lldb before it can say anything.
set(LLDB_ENABLE_LIBXML2 ON CACHE STRING "" FORCE)
set(LLDB_ENABLE_PYTHON OFF CACHE STRING "" FORCE)
set(LLDB_ENABLE_LUA OFF CACHE STRING "" FORCE)
if(CMAKE_HOST_APPLE)
  set(LLDB_ENABLE_LIBEDIT ON CACHE STRING "" FORCE)
  set(LLDB_ENABLE_CURSES ON CACHE STRING "" FORCE)
else()
  set(LLDB_ENABLE_LIBEDIT OFF CACHE STRING "" FORCE)
  set(LLDB_ENABLE_CURSES OFF CACHE STRING "" FORCE)
endif()
