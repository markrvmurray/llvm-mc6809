//===- MC6809.cpp
//------------------------------------------------------------===//
//
// Part of the LLVM Project, under the Apache License v2.0 with LLVM Exceptions.
// See https://llvm.org/LICENSE.txt for license information.
// SPDX-License-Identifier: Apache-2.0 WITH LLVM-exception
//
//===----------------------------------------------------------------------===//

#include "InputFiles.h"
#include "OutputSections.h"
#include "SymbolTable.h"
#include "Symbols.h"
#include "Target.h"
#include "lld/Common/ErrorHandler.h"
#include "llvm/ADT/StringExtras.h"
#include "llvm/BinaryFormat/ELF.h"
#include "llvm/BinaryFormat/MC6809Flags.h"
#include "llvm/Object/ELF.h"
#include "llvm/Support/Endian.h"

using namespace llvm;
using namespace llvm::object;
using namespace llvm::support::endian;
using namespace llvm::ELF;

namespace lld {
namespace elf {
namespace {
class MC6809 final : public TargetInfo {
public:
  MC6809(Ctx &ctx);
  uint32_t calcEFlags() const override;
  RelExpr getRelExpr(RelType type, const Symbol &s,
                     const uint8_t *loc) const override;
  void relocate(uint8_t *loc, const Relocation &rel,
                uint64_t val) const override;
};
} // namespace

MC6809::MC6809(Ctx &ctx) : TargetInfo(ctx) {
  defaultMaxPageSize = 1;
  defaultCommonPageSize = 1;
}

static uint32_t getEFlags(InputFile *file) {
  return cast<ObjFile<ELF32BE>>(file)->getObj().getHeader().e_flags;
}

uint32_t MC6809::calcEFlags() const {
  uint32_t outputFlags = 0;

  for (InputFile *f : ctx.objectFiles) {
    const uint32_t flags = getEFlags(f);
    outputFlags |= flags;
  }

  return outputFlags;
}

RelExpr MC6809::getRelExpr(RelType type, const Symbol &s,
                           const uint8_t *loc) const {
  switch (type) {
  default:
    return R_ABS;
  case R_MC6809_PCREL_8:
  case R_MC6809_PCREL_16:
    return R_PC;
  }
}

static uint64_t getSymbolVA(Ctx &ctx, StringRef name) {
  if (Symbol *s = ctx.symtab->find(name))
    if (isa<Defined>(s))
      return s->getVA(ctx);
  ErrAlways(ctx) << "missing OS-9 linker symbol " << name;
  return 0;
}

// An OS-9 program's writable data lives in a per-process data area addressed
// from U. The link lays the read-only images out in module-body space; the
// linker script says, for each region, where its image is in the body and
// where the region sits in the data area (as a U-relative offset). Map a
// body address inside one of the regions to its data-area offset.
std::optional<uint64_t> getOS9DataAreaOffset(Ctx &ctx, uint64_t va) {
  struct Region {
    const char *imageStart, *imageEnd, *start;
  };
  static const Region regions[] = {
      {"__dp_data_image_start", "__dp_data_image_end", "__dp_data_start"},
      {"__dp_bss_image_start", "__dp_bss_image_end", "__dp_bss_start"},
      {"__data_image_start", "__data_image_end", "__data_start"},
      {"__bss_image_start", "__bss_image_end", "__bss_start"},
  };
  for (const Region &r : regions) {
    uint64_t imageStart = getSymbolVA(ctx, r.imageStart);
    uint64_t imageEnd = getSymbolVA(ctx, r.imageEnd);
    if (imageStart <= va && va < imageEnd)
      return getSymbolVA(ctx, r.start) + (va - imageStart);
  }
  // One past a region's end (an end-of-table symbol such as
  // __fini_array_end) belongs to that region when no region starts there.
  for (const Region &r : regions) {
    uint64_t imageStart = getSymbolVA(ctx, r.imageStart);
    uint64_t imageEnd = getSymbolVA(ctx, r.imageEnd);
    if (va == imageEnd && imageStart < imageEnd)
      return getSymbolVA(ctx, r.start) + (va - imageStart);
  }
  return std::nullopt;
}

// Where a loaded input section's bytes start in the output buffer.
static const uint8_t *getOutputStart(Ctx &ctx, const InputSection &isec) {
  return ctx.bufferStart + isec.getParent()->offset + isec.outSecOff;
}

// The loaded input section whose bytes in the output buffer hold loc.
// getErrorPlace will not do in OS-9 output: it also places non-ALLOC sections
// (debug info) at their output section's file offset, which binary and OS-9
// output never assign, so their ranges alias the module body and can claim a
// word that belongs to a loaded section.
static const InputSection *findLoadedSection(Ctx &ctx, const uint8_t *loc) {
  if (!ctx.bufferStart)
    return nullptr;
  for (InputSectionBase *d : ctx.inputSections) {
    auto *isec = dyn_cast<InputSection>(d);
    if (!isec || !isec->getParent() || !(isec->flags & SHF_ALLOC) ||
        isec->type == SHT_NOBITS)
      continue;
    const uint8_t *start = getOutputStart(ctx, *isec);
    if (start <= loc && loc < start + isec->getSize())
      return isec;
  }
  return nullptr;
}

// The "file:(section+offset): " prefix for a diagnostic at loc, found without
// getErrorPlace in OS-9 output for the reason above.
static std::string getRelocErrorLoc(Ctx &ctx, const uint8_t *loc) {
  if (ctx.arg.oFormatOS9) {
    if (const InputSection *isec = findLoadedSection(ctx, loc))
      return isec->getLocation(loc - getOutputStart(ctx, *isec)) + ": ";
    return "";
  }
  return getErrorLoc(ctx, loc);
}

// The data-area offset of a relocation's target, val = S + A. The body-to-data
// mapping is linear within a region, and an input section lies wholly inside
// one, so map S and add A afterwards: S + A itself may lie outside the object,
// even before its region starts (a loop's base one stride before an array).
static std::optional<uint64_t>
getOS9TargetDataAreaOffset(Ctx &ctx, const Relocation &rel, uint64_t val) {
  if (std::optional<uint64_t> offset =
          getOS9DataAreaOffset(ctx, val - rel.addend))
    return *offset + rel.addend;
  return std::nullopt;
}

static uint64_t getOS9DataOffset(Ctx &ctx, uint8_t *loc, const Relocation &rel,
                                 uint64_t val) {
  if (std::optional<uint64_t> offset =
          getOS9TargetDataAreaOffset(ctx, rel, val))
    return *offset;
  // An undefined weak symbol (`stdin` in a program that never reads it) has
  // no place in the data area.  Offset 0 is the "undefined" sentinel the
  // code generator tests for -- nothing real lives at offset 0 of either
  // region -- so the address comes out null (Lea_iPtr_OS9Weak).
  if (rel.sym && rel.sym->isUndefWeak())
    return 0;
  // Debug info (a DW_OP_addr of a data-area object, say) may name a symbol
  // that was discarded or never defined; it is not loaded, so best effort.
  // Only ELF output relocates debug info. OS-9 output writes and relocates
  // loaded sections alone, and getErrorPlace would place a debug section
  // over the module body there (it has no file offset), hiding this error.
  if (!ctx.arg.oFormatOS9)
    if (InputSectionBase *isec = getErrorPlace(ctx, loc).isec)
      if (!(isec->flags & llvm::ELF::SHF_ALLOC))
        return val;
  const char *name = rel.sym ? rel.sym->getName().data() : "";
  const char *section = "";
  if (auto *d = dyn_cast_or_null<Defined>(rel.sym))
    if (d->section)
      section = d->section->name.data();
  ErrAlways(ctx) << getRelocErrorLoc(ctx, loc)
                 << "OS-9 data-area relocation target is not in .dp.data, "
                    ".dp.bss, .data or .bss: "
                 << name << " (" << section << ")";
  return 0;
}

void MC6809::relocate(uint8_t *loc, const Relocation &rel, uint64_t val) const {
  switch (rel.type) {
  case R_MC6809_IMM_8:
  case R_MC6809_ADDR_8:
    *loc = static_cast<unsigned char>(val);
    break;
  case R_MC6809_PCREL_8:
    checkInt(ctx, loc, val - 1, 8, rel);
    // MC6809's PC relative addressing is off by one from the standard LLVM PC
    // relative convention.
    *loc = static_cast<unsigned char>(val - 1);
    break;
  case R_MC6809_ADDR_16:
    // In an OS-9 program module a pointer held in initialised data cannot be
    // an absolute address: the module and the data area are both placed at
    // run time. Store the pointer as an offset the CRT can rebase -- into the
    // data area if it points there, else into the module body -- and let the
    // .os9_reloc table say which (see OS9RelocSection).
    if (ctx.arg.oFormatOS9) {
      // OS-9 output relocates only loaded sections, so every word lies in
      // one; failing to find it is a linker fault, and guessing would write
      // a word the CRT then rebases wrongly.
      const InputSection *isec = findLoadedSection(ctx, loc);
      if (!isec) {
        ErrAlways(ctx) << "OS-9 program module: no loaded section holds the "
                          "16-bit word at file offset 0x"
                       << utohexstr(loc - ctx.bufferStart);
        break;
      }
      const OutputSection *os = isec->getOutputSection();
      if (os && (os->name == ".data" || os->name == ".dp.data"))
        if (std::optional<uint64_t> off =
                getOS9TargetDataAreaOffset(ctx, rel, val))
          val = *off;
    }
    write16be(loc, static_cast<unsigned short>(val));
    break;
  case R_MC6809_PCREL_16:
    // MC6809's PC relative addressing is off by two from the standard LLVM PC
    // relative convention.
    write16be(loc, static_cast<unsigned short>(val - 2));
    break;
  case R_MC6809_OFFSET_5:
    // 5-bit signed indexed offset, packed into the low 5 bits of the
    // postbyte at *loc. The upper 3 bits (5-bit-form marker + 2-bit
    // register selector) must be preserved.
    checkInt(ctx, loc, val, 5, rel);
    *loc = (*loc & 0xE0) | (static_cast<unsigned char>(val) & 0x1F);
    break;
  case R_MC6809_OFFSET_8:
    // 8-bit signed indexed offset. Whole byte at *loc.
    checkInt(ctx, loc, val, 8, rel);
    *loc = static_cast<unsigned char>(val);
    break;
  case R_MC6809_OFFSET_16:
    // 16-bit signed indexed offset (big-endian). Full 6809 address
    // space fits, so no bounds check.
    write16be(loc, static_cast<unsigned short>(val));
    break;
  case R_MC6809_OS9_OFFSET_16:
    write16be(
        loc, static_cast<unsigned short>(getOS9DataOffset(ctx, loc, rel, val)));
    break;
  case R_MC6809_OS9_OFFSET_8: {
    // Direct-page operand for an object in the first page of the data area:
    // DP = U >> 8, so the one-byte operand is the data-area offset itself.
    uint64_t off = getOS9DataOffset(ctx, loc, rel, val);
    if (off > 0xFF)
      ErrAlways(ctx) << getRelocErrorLoc(ctx, loc)
                     << "OS-9 direct-page operand: object is not in the first "
                        "page of the data area (offset "
                     << off << ")";
    *loc = static_cast<unsigned char>(off);
    break;
  }
  case R_MC6809_FK_DATA_4:
    write32be(loc, static_cast<unsigned long>(val));
    break;
  case R_MC6809_FK_DATA_8:
    write64be(loc, static_cast<unsigned long long>(val));
    break;
  default:
    error(getRelocErrorLoc(ctx, loc) + "unrecognized relocation " +
          toStr(ctx, rel.type));
  }
}

void setMC6809TargetInfo(Ctx &ctx) { ctx.target.reset(new MC6809(ctx)); }
} // namespace elf
} // namespace lld
