# Build + install the OS-9 / NitrOS-9 runtime artifacts so
# `clang -target mc6809-unknown-os9` works as a one-shot from the
# install tree (no per-test absolute paths).
#
# Artifacts produced into <resourcedir>/lib/mc6809-unknown-os9/:
#   - libclang_rt.os9.a   (startup, POSIX support and canonical native calls)
#   - mc6809-os9.lds      (the program-module linker script)
#   - FPO9                (the floating-point module)
#   - nitros9-os-calls.json / .NOTICE (source provenance and known notices)
#
# And into <resourcedir>/include/:
#   - os9.h / os9raw.h     (canonical OS-call API)
#
# `cmake --build . --target all` triggers `mc6809-os9-runtime` via
# its `ALL` attribute, so a normal full build deposits these files.
# `cmake --install` (or `ninja install`) copies them to the install
# prefix's resourcedir.

# OS calls are owned by nitros9-c-libs, not duplicated in compiler-rt.
include(FetchContent)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_program(NITROS9_LWASM NAMES lwasm)
if(NOT NITROS9_LWASM)
  message(FATAL_ERROR "OS-9 runtime needs lwasm. Run scripts/setup-lwasm.py --prefix <tools>, add <tools>/bin to PATH, or set NITROS9_LWASM. See llvm/docs/MC6809-Toolchain-Build.md.")
endif()
set(NITROS9_C_LIBS_SOURCE_DIR "" CACHE PATH "Existing nitros9-c-libs checkout (development override)")
# Reading the revision does not by itself make CMake watch the file.  Without
# this an existing build tree keeps the sources it fetched first, however far
# the pin has moved since.
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
  "${CMAKE_CURRENT_SOURCE_DIR}/nitros9-c-libs.revision")
file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/nitros9-c-libs.revision" _OS9_N9_REV LIMIT_COUNT 1)
if(NOT NITROS9_C_LIBS_SOURCE_DIR)
  FetchContent_Declare(nitros9_c_libs
    GIT_REPOSITORY https://github.com/nitros9project/nitros9-c-libs.git
    GIT_TAG ${_OS9_N9_REV})
  FetchContent_MakeAvailable(nitros9_c_libs)
  set(NITROS9_C_LIBS_SOURCE_DIR "${nitros9_c_libs_SOURCE_DIR}")
endif()
set(_OS9_N9 "${NITROS9_C_LIBS_SOURCE_DIR}")
file(GLOB_RECURSE _OS9_N9_DEPS CONFIGURE_DEPENDS
  "${_OS9_N9}/lib/*.as" "${_OS9_N9}/include/*.d" "${_OS9_N9}/include/*.h"
  "${_OS9_N9}/c3/*.py" "${_OS9_N9}/os9/*.py" "${_OS9_N9}/os9/include/*.h")

set(_OS9_TRIPLE "mc6809-unknown-os9")
set(_OS9_BUILD_LIB_DIR
    "${COMPILER_RT_OUTPUT_LIBRARY_DIR}/${_OS9_TRIPLE}")
set(_OS9_BUILD_INC_DIR
    "${COMPILER_RT_OUTPUT_DIR}/include")

# Common flags for the runtime C and assembly compiles.  -fdollars-in-identifiers
# is auto-passed by the driver, but spelling it here too is defensive.
set(_OS9_FLAGS
    --target=${_OS9_TRIPLE}
    -nostdinc -nostdlib
    -fdollars-in-identifiers
    -I "${_OS9_N9}/os9/include"
    -I "${_OS9_N9}/include")

set(_OS9_LIB_OUT "${_OS9_BUILD_LIB_DIR}/libclang_rt.os9.a")
set(_OS9_SOURCE_MANIFEST "${_OS9_BUILD_LIB_DIR}/nitros9-os-calls.json")
set(_OS9_SOURCE_NOTICE "${_OS9_BUILD_LIB_DIR}/nitros9-os-calls.NOTICE")
set(_OS9_CRT0_OUT "${_OS9_BUILD_LIB_DIR}/crt0.o")
set(_OS9_SYSCALLS_OUT "${_OS9_BUILD_LIB_DIR}/syscalls.o")
set(_OS9_CRT1_OUT "${_OS9_BUILD_LIB_DIR}/crt1.o")
set(_OS9_LDS_OUT "${_OS9_BUILD_LIB_DIR}/mc6809-os9.lds")
set(_OS9_HDR_OUT "${_OS9_BUILD_INC_DIR}/os9.h")
set(_OS9_RAW_HDR_OUT "${_OS9_BUILD_INC_DIR}/os9raw.h")
set(_OS9_FP_OUT  "${_OS9_BUILD_LIB_DIR}/FPO9")

# Inside the compiler-rt sub-project, ${CMAKE_C_COMPILER} is the
# already-built clang and ${CMAKE_AR} is llvm-ar (both passed in via
# -D from the outer LLVM cmake invocation).  We can't use
# $<TARGET_FILE:clang> here because those LLVM targets don't exist in
# the runtimes sub-project's namespace.  So each command that compiles names
# the compiler among its DEPENDS by path: without it nothing here is rebuilt
# when the compiler is, and every OS-9 program goes on linking start-up code
# from whichever compiler first built this tree.

# crt0.o
add_custom_command(
    OUTPUT  "${_OS9_CRT0_OUT}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_OS9_BUILD_LIB_DIR}"
    COMMAND ${CMAKE_C_COMPILER} ${_OS9_FLAGS} ${COMPILER_RT_PATH_MAP_FLAGS}
            -c "${CMAKE_CURRENT_SOURCE_DIR}/crt0.S"
            -o "${_OS9_CRT0_OUT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/crt0.S" "${CMAKE_C_COMPILER}"
    COMMENT "[OS-9] Building crt0.o"
    VERBATIM
)

# syscalls.o -- errno and the POSIX-style entry points, C over the
# native calls declared by the canonical os9.h.
add_custom_command(
    OUTPUT  "${_OS9_SYSCALLS_OUT}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_OS9_BUILD_LIB_DIR}"
    COMMAND ${CMAKE_C_COMPILER} ${_OS9_FLAGS} ${COMPILER_RT_PATH_MAP_FLAGS} -Os
            -c "${CMAKE_CURRENT_SOURCE_DIR}/syscalls.c"
            -o "${_OS9_SYSCALLS_OUT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/syscalls.c" "${CMAKE_C_COMPILER}"
            "${_OS9_N9}/os9/include/os9.h"
            "${_OS9_N9}/include/os9raw.h"
    COMMENT "[OS-9] Building syscalls.o"
    VERBATIM
)

# crt1.o -- the C half of start-up: heap claim (F$Mem), argc/argv, main.
add_custom_command(
    OUTPUT  "${_OS9_CRT1_OUT}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_OS9_BUILD_LIB_DIR}"
    COMMAND ${CMAKE_C_COMPILER} ${_OS9_FLAGS} ${COMPILER_RT_PATH_MAP_FLAGS} -Os
            -c "${CMAKE_CURRENT_SOURCE_DIR}/crt1.c"
            -o "${_OS9_CRT1_OUT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/crt1.c" "${CMAKE_C_COMPILER}"
            "${_OS9_N9}/os9/include/os9.h"
            "${_OS9_N9}/include/os9raw.h"
    COMMENT "[OS-9] Building crt1.o"
    VERBATIM
)

# Build the actual shared assembly entries into the runtime archive. The
# selector adapts each body at build time; no ABI wrapper objects are emitted.
add_custom_command(
    OUTPUT "${_OS9_LIB_OUT}" "${_OS9_SOURCE_MANIFEST}"
    COMMAND ${CMAKE_COMMAND} -E env PYTHONUTF8=1 ${Python3_EXECUTABLE} "${_OS9_N9}/os9/build.py"
      --clang "${CMAKE_C_COMPILER}" --ar "${CMAKE_AR}"
      --lwasm "${NITROS9_LWASM}"
      --out "${_OS9_BUILD_LIB_DIR}/shared-os9"
      --archive "${_OS9_LIB_OUT}" --revision "${_OS9_N9_REV}"
      --extra-object "${_OS9_CRT0_OUT}"
      --extra-object "${_OS9_CRT1_OUT}"
      --extra-object "${_OS9_SYSCALLS_OUT}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
      "${_OS9_BUILD_LIB_DIR}/shared-os9/sources.json" "${_OS9_SOURCE_MANIFEST}"
    DEPENDS "${_OS9_CRT0_OUT}" "${_OS9_CRT1_OUT}" "${_OS9_SYSCALLS_OUT}" "${CMAKE_C_COMPILER}"
      ${_OS9_N9_DEPS} "${_OS9_N9}/os9/NOTICE"
    COMMENT "[OS-9] Building canonical native OS calls"
    VERBATIM
)

# The floating-point module, staged under the name OS-9 knows it by.  A
# program that does floating point links FPO9 at run time rather than
# carrying the ROM, so it has to be on the system: this is the copy to put
# on a disk, next to the linker script the same programs are built with.
add_custom_command(
    OUTPUT  "${_OS9_FP_OUT}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/../mc6809/Float09.bin"
            "${_OS9_FP_OUT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/../mc6809/Float09.bin"
    COMMENT "[OS-9] Staging FPO9"
)

# Stage the linker script + header into the resourcedir.
add_custom_command(
    OUTPUT  "${_OS9_LDS_OUT}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${CMAKE_CURRENT_SOURCE_DIR}/mc6809-os9.lds"
            "${_OS9_LDS_OUT}"
    DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/mc6809-os9.lds"
    COMMENT "[OS-9] Staging mc6809-os9.lds"
)
add_custom_command(
    OUTPUT  "${_OS9_HDR_OUT}" "${_OS9_RAW_HDR_OUT}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_OS9_BUILD_INC_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${_OS9_N9}/os9/include/os9.h"
            "${_OS9_HDR_OUT}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different
            "${_OS9_N9}/include/os9raw.h" "${_OS9_RAW_HDR_OUT}"
    DEPENDS "${_OS9_N9}/os9/include/os9.h" "${_OS9_N9}/include/os9raw.h"
    COMMENT "[OS-9] Staging os9.h"
)

add_custom_command(
    OUTPUT "${_OS9_SOURCE_NOTICE}"
    COMMAND ${CMAKE_COMMAND} -E make_directory "${_OS9_BUILD_LIB_DIR}"
    COMMAND ${CMAKE_COMMAND} -E copy_if_different "${_OS9_N9}/os9/NOTICE" "${_OS9_SOURCE_NOTICE}"
    DEPENDS "${_OS9_N9}/os9/NOTICE"
    COMMENT "[OS-9] Staging source notices"
)

add_custom_target(mc6809-os9-runtime ALL
    DEPENDS
        "${_OS9_LIB_OUT}"
        "${_OS9_SOURCE_MANIFEST}"
        "${_OS9_SOURCE_NOTICE}"
        "${_OS9_LDS_OUT}"
        "${_OS9_HDR_OUT}"
        "${_OS9_RAW_HDR_OUT}"
        "${_OS9_FP_OUT}"
)
add_dependencies(builtins mc6809-os9-runtime)

# Install rules — match the resourcedir layout so the in-tree paths
# and the installed paths are byte-identical relative to the prefix.
install(FILES "${_OS9_LIB_OUT}" "${_OS9_SOURCE_MANIFEST}" "${_OS9_SOURCE_NOTICE}" "${_OS9_LDS_OUT}" "${_OS9_FP_OUT}"
        DESTINATION "${COMPILER_RT_INSTALL_LIBRARY_DIR}/${_OS9_TRIPLE}"
        COMPONENT mc6809-os9-runtime)
install(FILES "${_OS9_HDR_OUT}" "${_OS9_RAW_HDR_OUT}"
        DESTINATION "${COMPILER_RT_INSTALL_INCLUDE_DIR}"
        COMPONENT mc6809-os9-runtime)
