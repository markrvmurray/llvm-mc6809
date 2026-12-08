//===-- MC6809AlignedLocals.h - Align locals by rounding --------*- C++ -*-===//
//
// Part of LLVM-MC6809, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
// This file declares the MC6809 aligned-locals pass.
//
//===----------------------------------------------------------------------===//

#ifndef LLVM_LIB_TARGET_MC6809_MC6809ALIGNEDLOCALS_H
#define LLVM_LIB_TARGET_MC6809_MC6809ALIGNEDLOCALS_H

#include "llvm/Pass.h"

namespace llvm {

FunctionPass *createMC6809AlignedLocalsPass();

} // end namespace llvm

#endif // LLVM_LIB_TARGET_MC6809_MC6809ALIGNEDLOCALS_H
