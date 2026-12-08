//===-- MC6809Toolchain.h - MC6809 ToolChain --------------------*- C++ -*-===//
//
// Part of the LLVM Project, under Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#ifndef CLANG_LIB_DRIVER_TOOLCHAINS_MC6809TOOLCHAIN_H_
#define CLANG_LIB_DRIVER_TOOLCHAINS_MC6809TOOLCHAIN_H_

#include "clang/Driver/Tool.h"
#include "clang/Driver/ToolChain.h"

#include "llvm/Support/Compiler.h"

namespace clang {
namespace driver {

namespace toolchains {

class LLVM_LIBRARY_VISIBILITY MC6809ToolChain : public ToolChain {
public:
  MC6809ToolChain(const Driver &D, const llvm::Triple &Triple,
                  const llvm::opt::ArgList &Args);

protected:
  Tool *buildLinker() const override;

public:
  bool isPICDefault() const override { return false; }
  // Bug #197 v2: PIE is the default. Pure PCR-relative globals (LEAX
  // label,PCR + R_MC6809_PCREL_16) make the code section position-
  // independent, so binaries built with default flags load at any
  // address — fits the OS-9 module model and ROMs that float across
  // boards. PIC (full GOT/PLT) is NOT the default and not implemented;
  // -fno-pie / -static still produces the absolute LDX #addr form for
  // ROMs hard-coded to a single load address.
  bool isPIEDefault(const llvm::opt::ArgList &Args) const override {
    return true;
  }
  bool isPICDefaultForced() const override { return false; }

  bool HasNativeLLVMSupport() const override { return true; }
  bool IsIntegratedAssemblerDefault() const override { return true; }

  const char *getDefaultLinker() const override { return "ld.lld"; }
  RuntimeLibType GetDefaultRuntimeLibType() const override {
    return ToolChain::RLT_CompilerRT;
  }

  bool SupportsProfiling() const override { return false; }

  // Where the C library that goes with this clang lives: `--sysroot` if
  // given, otherwise beside the binary that was invoked.
  std::string computeSysRoot() const override;

  void
  AddClangSystemIncludeArgs(const llvm::opt::ArgList &DriverArgs,
                            llvm::opt::ArgStringList &CC1Args) const override;
  void
  addClangTargetOptions(const llvm::opt::ArgList &DriverArgs,
                        llvm::opt::ArgStringList &CC1Args, BoundArch BA,
                        Action::OffloadKind DeviceOffloadKind) const override;

  // C++ here is the language over the C library: there is no standard
  // library, and libc++ would not fit one if there were.  What exists is a
  // directory of thin covers over the C headers (<cstdio> and friends) and a
  // small runtime -- operator new and delete, the guard functions -- in
  // libclang_rt.cxx.
  void AddClangCXXStdlibIncludeArgs(
      const llvm::opt::ArgList &DriverArgs,
      llvm::opt::ArgStringList &CC1Args) const override;
  void AddCXXStdlibLibArgs(const llvm::opt::ArgList &Args,
                           llvm::opt::ArgStringList &CmdArgs) const override;
  CXXStdlibType GetCXXStdlibType(const llvm::opt::ArgList &Args) const override;

  // Neither is implemented, and refusing them plainly beats a link failing
  // on __cxa_allocate_exception.
  UnwindTableLevel
  getDefaultUnwindTableLevel(const llvm::opt::ArgList &Args) const override {
    return UnwindTableLevel::None;
  }
};

} // namespace toolchains

namespace tools {
namespace mc6809 {

class LLVM_LIBRARY_VISIBILITY Linker : public Tool {
public:
  Linker(const ToolChain &TC) : Tool("mc6809::Linker", "ld.lld", TC) {}
  bool isLinkJob() const override { return true; }
  bool hasIntegratedCPP() const override { return false; }
  void ConstructJob(Compilation &C, const JobAction &JA,
                    const InputInfo &Output, const InputInfoList &Inputs,
                    const llvm::opt::ArgList &TCArgs,
                    const char *LinkingOutput) const override;

private:
  void AddLTOOptions(const toolchains::MC6809ToolChain &TC,
                     const llvm::opt::ArgList &Args, const InputInfo &Output,
                     const InputInfoList &Inputs,
                     llvm::opt::ArgStringList &CmdArgs) const;
};

} // namespace mc6809
} // namespace tools

} // namespace driver
} // namespace clang

#endif // not CLANG_LIB_DRIVER_TOOLCHAINS_MC6809TOOLCHAIN_H_
