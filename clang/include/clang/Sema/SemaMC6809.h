//===----- SemaMC6809.h --- MC6809 target-specific routines ---*- C++ -*---===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
/// \file
/// This file declares semantic analysis functions specific to MC6809.
///
//===----------------------------------------------------------------------===//

#ifndef LLVM_CLANG_SEMA_SEMAMC6809_H
#define LLVM_CLANG_SEMA_SEMAMC6809_H

#include "clang/AST/DeclBase.h"
#include "clang/Sema/SemaBase.h"

namespace clang {
class ParsedAttr;

class SemaMC6809 : public SemaBase {
public:
  SemaMC6809(Sema &S);

  void handleInterruptAttr(Decl *D, const ParsedAttr &AL);
  void handleInterruptNorecurseAttr(Decl *D, const ParsedAttr &AL);
  void handleInterruptNoISRAttr(Decl *D, const ParsedAttr &AL);
  void handleDirectPageAttr(Decl *D, const ParsedAttr &AL);

  // Bug #199: validate MC6809-specific builtin calls (e.g. cwai constant arg).
  bool CheckMC6809BuiltinFunctionCall(unsigned BuiltinID, CallExpr *TheCall);

  /// __builtin_frame_address and __builtin_return_address: refuses a level
  /// other than 0. True if the call was refused.
  bool checkFrameOrReturnAddress(unsigned BuiltinID, CallExpr *TheCall);
};

} // namespace clang

#endif // LLVM_CLANG_SEMA_SEMAMC6809_H
