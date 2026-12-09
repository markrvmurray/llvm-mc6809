//===------ SemaMC6809.cpp ------ MC6809 target-specific routines ---------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//
//
//  This file implements semantic analysis functions specific to MC6809.
//
//===----------------------------------------------------------------------===//

#include "clang/Sema/SemaMC6809.h"

#include "clang/AST/ASTContext.h"
#include "clang/AST/Decl.h"
#include "clang/Basic/TargetBuiltins.h"
#include "clang/Basic/TargetInfo.h"
#include "clang/Sema/Attr.h"
#include "clang/Sema/Sema.h"
#include "llvm/ADT/APSInt.h"

using namespace llvm;

namespace clang {

// An interrupt handler is entered by IRQ, NMI or a software interrupt, with
// the processor's registers already stacked, and returns with RTI. Only a
// bare-metal program owns its vectors: under OS-9 the kernel fields the
// interrupt and calls a service routine as a subroutine, and Color BASIC
// keeps the vectors for itself.
void SemaMC6809::handleInterruptAttr(Decl *D, const ParsedAttr &AL) {
  const llvm::Triple &T = getASTContext().getTargetInfo().getTriple();
  if (T.isOSOS9() || T.isOSDECB()) {
    Diag(AL.getLoc(), diag::err_attribute_not_supported_on_arch)
        << AL << T.getOSName();
    return;
  }

  if (!isFuncOrMethodForAttrSubject(D)) {
    Diag(D->getLocation(), diag::warn_attribute_wrong_decl_type)
        << AL << AL.isRegularKeywordAttribute() << ExpectedFunction;
    return;
  }

  // The argument, if there is one, names the interrupt. All but "firq" are
  // entered with every register stacked and are handled alike.
  if (AL.getNumArgs() > 1) {
    Diag(AL.getLoc(), diag::err_attribute_too_many_arguments) << AL << 1;
    return;
  }
  StringRef Str;
  SourceLocation ArgLoc;
  if (AL.getNumArgs() == 1 &&
      !SemaRef.checkStringLiteralArgumentAttr(AL, 0, Str, &ArgLoc))
    return;
  MC6809InterruptAttr::InterruptType Kind;
  if (!MC6809InterruptAttr::ConvertStrToInterruptType(Str, Kind)) {
    // An error, not the usual warning: the function would otherwise be
    // compiled as an ordinary one and return with RTS.
    Diag(ArgLoc, diag::err_attribute_wrong_decl_type_str)
        << AL << AL.isRegularKeywordAttribute()
        << "the interrupts 'irq', 'nmi', 'swi', 'swi2', 'swi3' and 'firq'";
    return;
  }

  // Nothing passes a handler arguments, and nothing reads a result.
  if ((hasFunctionProto(D) && getFunctionOrMethodNumParams(D) != 0) ||
      !getFunctionOrMethodResultType(D)->isVoidType()) {
    Diag(AL.getLoc(), diag::err_attribute_wrong_decl_type_str)
        << AL << AL.isRegularKeywordAttribute()
        << "functions that take no parameters and return 'void'";
    return;
  }

  D->addAttr(::new (getASTContext())
                 MC6809InterruptAttr(getASTContext(), AL, Kind));
}

// The two variants inherited with the attribute are not implemented: nothing
// gives a handler that promises not to recurse its own static storage, and
// nothing opts a function out of being treated as one. Refuse them: accepted
// and ignored, they would describe code the compiler does not produce.
static void diagnoseInterruptVariantUnsupported(SemaBase &S,
                                                const ParsedAttr &AL) {
  S.Diag(AL.getLoc(), diag::err_attribute_not_supported_on_arch)
      << AL << S.getASTContext().getTargetInfo().getTriple().getArchName();
}

void SemaMC6809::handleInterruptNorecurseAttr(Decl *D, const ParsedAttr &AL) {
  diagnoseInterruptVariantUnsupported(*this, AL);
}

void SemaMC6809::handleInterruptNoISRAttr(Decl *D, const ParsedAttr &AL) {
  diagnoseInterruptVariantUnsupported(*this, AL);
}

// Bug #178: __attribute__((directpage)) → addrspace(1) global on
// MC6809 direct page ($00-$FF). Subjects=[Var] in Attr.td already
// restricts to variables; here we additionally enforce that the
// variable has static storage duration. Cross-TU sharing would
// complicate the link-time DP allocation model and isn't supported.
void SemaMC6809::handleDirectPageAttr(Decl *D, const ParsedAttr &AL) {
  if (!AL.checkExactlyNumArgs(SemaRef, 0))
    return;
  auto *VD = dyn_cast<VarDecl>(D);
  if (!VD) {
    Diag(D->getLocation(), diag::warn_attribute_wrong_decl_type)
        << "'directpage'" << ExpectedVariable;
    return;
  }
  if (VD->getStorageClass() != SC_Static) {
    Diag(D->getLocation(), diag::err_attribute_requires_static_storage)
        << AL << AL.getRange();
    return;
  }

  // Bug #192 follow-up: also stamp the variable's TYPE with the
  // addrspace(1) qualifier — without this, the global itself lives
  // in addrspace(1) but every load/store gets an addrspacecast back
  // to addrspace(0) (Clang's default). The MC6809 backend can't
  // legalize G_ADDRSPACE_CAST p1→p0, and even if it could, the cast
  // would lose the information that the access should select the
  // DP-mode opcode (LDAd/STAd/LDDd/STDd). Stamping the QualType
  // makes loads/stores emit directly in addrspace(1).
  QualType OrigTy = VD->getType();
  LangAS DPAddrSpace = getLangASFromTargetAS(1);
  if (OrigTy.getAddressSpace() != DPAddrSpace) {
    QualType NewTy = SemaRef.Context.getAddrSpaceQualType(OrigTy, DPAddrSpace);
    VD->setType(NewTy);
    if (TypeSourceInfo *TSI = VD->getTypeSourceInfo())
      VD->setTypeSourceInfo(SemaRef.Context.CreateTypeSourceInfo(NewTy));
  }

  handleSimpleAttribute<MC6809DirectPageAttr>(*this, D, AL);
}

SemaMC6809::SemaMC6809(Sema &S) : SemaBase(S) {}

bool SemaMC6809::CheckMC6809BuiltinFunctionCall(unsigned BuiltinID,
                                                CallExpr *TheCall) {
  switch (BuiltinID) {
  default:
    return false;
  case MC6809::BI__builtin_mc6809_cwai: {
    // CWAI takes an 8-bit immediate that is ANDed with CC before the CPU
    // halts waiting for an interrupt.  The MC6809 hardware only supports an
    // immediate operand, so the argument must be a compile-time constant.
    // The unsigned char parameter type already constrains the value to 8 bits;
    // BuiltinConstantArgRange with [0,255] mishandles values ≥128 because the
    // APSInt for an 8-bit unsigned char is sign-extended to negative, so use
    // BuiltinConstantArg (checks constness only — range is type-enforced).
    llvm::APSInt Val;
    return SemaRef.BuiltinConstantArg(TheCall, 0, Val);
  }
  }
}

bool SemaMC6809::checkFrameOrReturnAddress(unsigned BuiltinID,
                                           CallExpr *TheCall) {
  // Only the current function's is known. Most functions have no frame
  // pointer, and one that has does not save its caller's where it could be
  // found, so there is no chain to follow to a frame further out.
  Expr::EvalResult Level;
  const Expr *Arg = TheCall->getArg(0);
  if (Arg->isValueDependent() || !Arg->EvaluateAsInt(Level, getASTContext()) ||
      Level.Val.getInt() == 0)
    return false;
  Diag(TheCall->getBeginLoc(), diag::err_mc6809_frame_address_level)
      << (BuiltinID == Builtin::BI__builtin_return_address
              ? "__builtin_return_address"
              : "__builtin_frame_address")
      << TheCall->getSourceRange();
  return true;
}

} // namespace clang
