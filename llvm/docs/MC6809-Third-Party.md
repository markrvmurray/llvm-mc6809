# Third-party code in an MC6809 toolchain

Two pieces of this toolchain were not written for it, and travel in every
bundle. This says what they are, where they came from and on what footing,
so that nobody has to work it out from a hex dump. LLVM and picolibc, which
the toolchain is built from, carry their own licences: a bundle has them in
`share/doc/mc6809/licenses/`.

## The MC6839 floating-point ROM

**File**: `Float09.bin`, 8192 bytes.
**SHA-256**: `c5332caac4cda960d240b059b6fccc9f450140ce94a0ebf5893c1f8f0fb83813`.
**Written**: for Motorola by Joel Boney, 1980; the image carries
`COPYRIGHT (C) MOTOROLA 1982` and is revision `$82`.

All floating-point arithmetic on this target is done by this ROM.  The
compiler emits calls to small wrappers —
`compiler-rt/lib/builtins/mc6809/fp_*.S` — which hand their arguments to it through the register interface at
`ROM_BASE+$3D`.  Nothing here reimplements IEEE 754.

### Where it appears in a bundle

The same 8192 bytes, unaltered, in two places, because the two targets reach
it differently:

* `lib/clang/<ver>/lib/mc6809-unknown-unknown/libclang_rt.builtins.a` — the
  image is `.incbin`-ed into an object (`mc6839_rom.S`) and linked into a
  program that does floating point.  A program that does none carries none:
  the reference is weak.  DECB links the same library.
* `lib/clang/<ver>/lib/mc6809-unknown-os9/FPO9` — a straight copy of the file.
  Motorola shipped the ROM *as* an OS-9 module (it begins `87 CD`), so no
  wrapping is needed; an OS-9 program links it at run time by name, and it
  has to be present on the target machine.

### Footing

Rich Kottke's 1989 documentation for the ROM — preserved as `doc/kottke.txt`
in the reconstruction repository — states on its title page:

>                                 F P O 9
>
>                  Floating point routines for the 6809
>
>                Written for Motorola by Joel Boney, 1980
>           **Released into the public domain by Motorola in 1988**
>      Docs and apps for Tandy Color Computer by Rich Kottke, 1989

and explains how he came by it: *"The 6839 floating point ROM was never
available from Motorola, but I recently noticed that the code from the ROM
was available on Motorola's PD software BBS so I downloaded it."*  He closes
by thanking "Motorola for releasing it into the Public Domain".

That is the basis on which it is included here: a contemporaneous account of
a public-domain release by the copyright holder.  It is an account, not a
licence document, and this note makes no legal claim beyond repeating it.

### Chain of custody

Motorola's public-domain BBS (by 1988) → Rich Kottke's posting, archived on
Usenet in 1994 → [github.com/brouhaha/fp09](https://github.com/brouhaha/fp09)
→ [markrvmurray/nfp09](https://github.com/markrvmurray/nfp09), a fork
carrying a byte-identical reconstruction from the original Motorola
sources → `compiler-rt/lib/builtins/mc6809/Float09.bin` in this tree.

The reconstruction matters for confidence rather than for provenance: the
original `.sa` sources, adapted for `lwasm`, assemble to an image identical
to this one, which is a strong check that the file is the ROM and nothing
else.  Five differences between the published sources and the shipped ROM
were found and corrected in doing it — a truncated `VALID` routine, a
revision and copyright year, `FSQRT` using `SNORM` and `ASRA`, a module
missing from the build manifest, and zero-offset indexed encodings.

### If you would rather not ship it

Nothing else in the toolchain depends on it, and a program that does no
floating-point arithmetic never links it.  The choice of library does not
keep it out: any arithmetic on a `float` or a `double` calls the wrappers
above, and they reach the ROM, whether the C library was built with
`-mlibc=float` or not.  Replacing it
would mean building compiler-rt's portable C soft-float for this target
instead — which is a real piece of work, and slower and larger on a machine
where both matter.

## Canonical native OS-9 calls

`libclang_rt.os9.a` contains native calls selected from
[nitros9-c-libs](https://github.com/nitros9project/nitros9-c-libs), in addition
to compiler-rt's startup and standalone adapters. The exact requested commit
is in `compiler-rt/lib/builtins/mc6809-os9/nitros9-c-libs.revision`; bundled
VERSION repeats it and hashes the installed `nitros9-os-calls.json`, which
records individual source hashes even for a development checkout override.

The selector uses `lib/{io,process,mod,os_gs_ss,attr,id,time,sleep,stat,syscall,
syscommon,os9raw}.as`. `lib/os9raw.as` and `os9/include/os9.h` explicitly carry
Apache-2.0 WITH LLVM-exception notices. **The other eleven inherited assembly
units have no identified copyright-holder license grant. Their licensing
remains unresolved.** The project's historical Kreider-library provenance
is not itself a grant; no blanket Apache or public-domain status is asserted.

The bundle carries the upstream scoped `os9/NOTICE` as
`share/doc/mc6809/licenses/NOTICE-nitros9-c-libs.txt`, beside the existing LLVM,
compiler-rt and picolibc licenses. That notice records known scope and the
unresolved units; it is not a substitute license for them.
