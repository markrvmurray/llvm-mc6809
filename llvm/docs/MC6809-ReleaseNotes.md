# llvm-mc6809 release notes

Each release has a section headed `## <version>`, which the release workflow
publishes on that release's GitHub page above the table of test results.  A
tag with no section here is not published.

## Next release

<!-- For the next candidate or release: rename this heading to that
     version, which is what the release workflow looks for, and delete this
     comment. -->

### Faster and smaller

* **6309: `x / k` and `x % k` together are one DIVQ.** DIVQ leaves the
  quotient in W and the remainder in D, but a quotient and a remainder of
  the same operands were each given a DIVQ of their own. With a variable
  divisor the 6309 called both `__divhi3` and `__modhi3`; it now calls the
  first and makes the remainder as `x - q * y` with MULD (and a `long`, as
  `__divsi3` and a multiply, not `__modsi3`). The 6809 already did this.
* **A `long long` tested for equality is inline.** `x == y` and `x != 0`
  on a `long long` built a frame, copied both operands into it and called
  `__ucmpdi2`; they are now the OR of the four words' differences, as a
  `long` already was (`x != 0` is `ldd ; orb ; ora` three times, or `ldq ;
  ord` on the 6309). Ordered compares are still calls. The stdbit tests run
  15% faster (19% on the 6309), and the C library is smaller at every
  level, `-O0` included (13,348 bytes at `-Os` on the 6309 with floating
  point).
* **The inliner counts a `long long` as four words.** It charged every
  operation it could not simplify the same, so a helper looping over the
  bits of a `long long` (each step a call to `__ashldi3` and `__ucmpdi2`
  with its operands passed in memory) looked as cheap as one over a byte,
  and was copied into every caller even at `-Os`. An operation now counts
  for the 16-bit words it works on, and one that becomes a library call
  counts as a call. At `-Os` the `stdc_count_ones` and `stdc_has_single_bit`
  tests run 6.7% and 6.6% faster and are 17% and 16% smaller; the C library
  is smaller at every level but `-O0`, which is unchanged (170 bytes at
  `-Os`, 3,079 at `-O2`). The call that inlining removes is counted the
  same way, by the words of its arguments: a `double` is four words
  pushed, so a small function that tests a double's bits is cheaper
  inline than called, and is inlined at `-Os`.
* **A byte multiply stays in the accumulator.** `a * 5` on a byte was
  `lda #5 ; std <__rs0 ; mul ; std <__rs0 ; ldx <__rs0`: the product could
  never be given D, so every MUL went by way of a direct-page register. It
  is now `lda #5 ; mul ; tfr d,x`.
* **Less traffic through the direct-page registers.** A value kept in one of
  the compiler's direct-page registers was stored there after every step of
  a computation and read back, a byte at a time, though D still held it.
  Stores that nothing reads are now deleted, reloads of what a register
  still holds are dropped, and a value moved between D and an index register
  through such a register is transferred (`tfr x,d`).
* **16-bit instructions where two byte ones stood.** A 16-bit value in two
  adjacent bytes was often loaded, stored, added or subtracted a byte at a
  time: `ldb <__rs0lo ; lda <__rs0hi`, `addb 9,s ; adca 8,s`. Those pairs are
  now `ldd <__rs0` and `addd 8,s`, and the low half of a 32-bit add or
  subtract is one `addd` or `subd` whose carry the high half takes.

* **Wide arithmetic a word at a time.** A 32- or 64-bit add or subtract
  computed every byte of the result before storing any of it, so the low
  word's bytes had to be put aside while the high word was worked out.
  Each word is now loaded, computed and stored before the next is touched,
  with the carry passing between them: `p->n--` on a 32-bit field went from
  twenty instructions to `ldd 2,x ; addd #-1 ; std 2,x ; ldd ,x ; adcb #-1 ;
  adca #-1 ; std ,x`.
* **No chains of moves between the direct-page registers in a loop.** A
  loop counter stacked across the calls in its loop, but kept in D where
  it is stepped and compared, could throw a value out of `__rs0` to stay in
  a register; that value threw out the one in `__rs1`, and so on, and every
  pass through the loop then moved the values from one direct-page register
  to the next and back. newlib's `memcpy-1` test at `-Oz` spent a quarter of
  its cycles doing that; it is now 27% faster, and the `-Oz` tests 1.2%
  faster in all.
* **No round trips between the stack and the direct-page registers in a
  loop.** A value that could not keep one register for its whole life was
  split, and a piece of it could be given a direct-page register for a
  stretch where nothing used it: it was loaded from its stack slot into
  `__rs0` on the way into the stretch and stored back on the way out, on
  every pass of a loop. A value live across a call in a loop was stored
  before the call and loaded back into `__rs0` after it. Such a piece now
  stays in its stack slot unless its uses outweigh those moves. The C
  library is 0.7 to 2.9 KB smaller without floating point and 1.9 to 8.2 KB
  smaller with it, the tests run 0.7% to 1.7% faster in total at the 6809
  levels without floating point, and `test-iconv` with LTO is 23% faster.
* **A message printed on one side of a branch is taken to be unlikely.** A
  call to a variadic function made on one side of a branch only, as in
  `if (got != want) fprintf(stderr, ...)`, was given even odds, or better
  than even when the test was against zero. A loop that checks its data and
  reports what is wrong was laid out, and its registers given out, for a
  message printed on every other pass: values the message needed were kept
  where the call would not disturb them rather than where the loop was
  quickest. Such a branch is now predicted not to go to the call, 78 to 22.
  newlib's `memcpy-1`, which checks 1024 bytes after each copy and can
  report a mismatch from four places, is 2.3% to 13% faster at thirteen of
  the fourteen levels measured and 1.6% slower at one, and the C library is
  within 30 bytes of its size before. A call to any other function predicts
  nothing, as it may be the work the loop is there to do.
* **A value in a direct-page register is not loaded twice running.** A value
  kept in a direct-page register is loaded into D or X in each block that
  uses it. The load was dropped when the register still held the value from
  earlier in the same block, and no further: the block after a compare
  loaded it again (`ldd <__rs3 ; cmpd #1024 ; beq ; ldd <__rs3`), and the
  head of a loop loaded what the loop's end had just stored
  (`std <__rs0 ; ldd <__rs0 ; bne`). What each register holds is now followed
  from block to block. A load of what every way into the block already holds
  goes, and one at the head of a block moves to the ways in that lack the
  value, which for a loop is the block before it. The C library is 285 to
  665 bytes smaller at every optimizing level, and its tests are 0.06% to
  1.16% faster in total, most at `-Oz`, where newlib's `memcpy-1` is 15%
  faster.
* **A reload that nothing reads is deleted.** The register allocator
  sometimes reloads a value and then supplies the use another way, which
  leaves the reload with nothing reading it. It used to stay
  (`ldd 24,s` with D dead after it), because a load sets flags and that
  counted as an effect to keep. What the allocator puts in (a spill, a
  reload, a constant or an address made again) now says nothing of the flags
  until the registers are assigned. Then each becomes the plain instruction,
  unless something after it tests a flag that it would set, in which case CC
  is saved round it (`cmpu #5 ; pshs cc ; ldb 1,s ; puls cc ; bgt`); a load
  between an unsigned compare and the carry taken from it is plain, as it
  leaves C alone. Nothing in the C library needs CC saved, at any of 14
  levels checked. The library is 17 to 115 bytes smaller at eight of the ten
  levels measured (the same at `-O0`, 16 bytes larger for OS-9 at `-Os`),
  and its tests take the same time.
* **A wide add loads each word of an argument as it is needed.** A 32- or
  64-bit add or subtract stores each word of its result as it is made and
  loads the next word's operand then. An operand that is an argument was
  not loaded then: its load had to pass the store of the word before, which
  goes through a pointer and might, for all that was checked, have written
  the argument. An argument's place on the stack is never written. `a + b`
  on two `long long` arguments loaded all four words of `a` into direct-page
  registers before the first add; it is now `ldd 8,s ; addd 16,s ; std 6,x`
  and three steps like it with the carry, 16 instructions where there were
  24. The C library's own code does not change.
* **A `long long` shifted by 8, 24, 40 or 56 bits is its bytes moved, on
  the 6809.** Each was a call to `__lshrdi3`, `__ashrdi3` or `__ashldi3`,
  which shift one bit at a time with the value passed in memory. `x >> 8`
  is 64 bytes where the call was 79, and `x << 24` is 52. A signed shift
  makes its fill byte with seven shifts of the top byte, and `x >> 8` on a
  signed value is 82 bytes: a function built with -Oz keeps the call for
  that one. The `<stdbit.h>` tests run up to 9% faster at -Os and -Og and
  up to 23% faster at -O2 and -O3 with LTO, and `__ultoa_invert` in the
  floating-point `printf` is 49 bytes smaller. The 6309 keeps the call: a
  `long` there is in Q, its bytes come out one at a time, and moving them
  is larger than the call.
* **A `long` or a `long long` shifted by one bit is shifted through the
  carry.** `x << 1` and `x >> 1` were calls to library routines
  (`__ashlsi3`, `__lshrdi3` and the rest) that take the value in memory and
  loop. Each is now a shift of one word and a rotate of each word after it,
  a word loaded when its turn comes and stored as soon as it is shifted:
  `ldd 4,s ; aslb ; rola ; std 2,x ; ldd 2,s ; rolb ; rola ; std ,x` for a
  `long`, with `asld` and `rold` on the 6309. A function that returns its
  `long` argument shifted is 13 bytes where it was 41 (32 on the 6309), and
  for a `long long` 25 where it was 79 (58). The 6809 C library is 34 to
  123 bytes smaller without floating point and 1.8 KB smaller with it, the
  6309 library 0.7 KB smaller with it, and the `<stdbit.h>` tests run up to
  22% faster. On the 6309 a chain in the middle of other arithmetic can be
  larger than the call was: six functions of its floating-point library
  grow, by 39 to 106 bytes. The inliner still counts such a shift as the
  call it was, so that a loop over the bits of a `long long` is not copied
  into every caller of a function built for size.
* **A record's member is compared through the pointer that has stepped past
  it.** In a search of a table (`for (;; p++) if (p->key == k) ...`) the
  compare is made at the branch, after the pointer has moved on, and the
  pointer as it was used to be copied to a second register on every pass to
  read the member through. The member is now read back from the stepped
  pointer: `leax 5,x ; cmpb -2,x ; bne` for `tfr x,u ; leax 5,x ;
  cmpb 3,u ; bne`, and no register to save. `strstr` at `-Oz` is 53 bytes
  where it was 67.
* **A word in an index register is compared with memory and branched on in
  one step.** Where the word compared was in X, Y or U (the first argument
  of a function, most often) and the other side was in memory, the compare
  built a 0 or a 1 from the flags and the branch tested that: `cmpx 4,u ;
  bhi ; clrb ; bne ... ; ldb #1 ; beq`. It is now `cmpx 4,u ; bls`.
  `sig2str` is 7 to 11 bytes smaller at every level above `-O0`, and its
  test runs up to 3.7% faster.
* **A loop's count is compared after its step.** A loop that steps its count
  and tests it at the bottom (`do { ...; i += 10; } while (i < 340);`)
  reached the backend comparing the count as it was before the step, so
  the old count and the new were both held at the compare: `tfr d,y ;
  leay 10,y ; cmpd #330` and `tfr y,d` back at the top. The compare is now
  made of the stepped count (`leay 10,y ; cmpy #340`), where the count is
  no wider than a register and nothing else uses the old one. `sig2str`
  is up to 10 bytes smaller again and its test up to 8.9% faster; `fgets` is 8
  to 10 bytes smaller. `vfprintf` changes in one loop and is allocated
  differently for it: 56 bytes smaller at `-Os`, 58 larger at `-O2`.
* **A byte of a word just stored is not read back.** Where the word in D is
  stored to its stack slot and one of its bytes is then loaded from the slot
  into the half of D that already is that byte (`std 47,s ; ldb 48,s`), the
  load is removed. Six library functions are 2 to 6 bytes smaller.
* **A value made in a loop and kept across a call is made in its stack
  slot.** A `long` count stepped in a loop, passed to a call there and kept
  across it was stepped into direct-page registers and copied from those to
  its slot on every pass. It is now stepped in the slot. picolibc's
  `test-iconv` is 7.4% faster at `-O2` and `-Os` and 2.1% faster with
  link-time optimisation; `getopt` is 50 bytes smaller at `-O2` and 71 at
  `-Os`.
* **A flag and a comparison are each branched on.** For
  `if (flag && a < b)` with the flag set earlier, the comparison's result was
  made into a value, and'ed with the flag and tested: eleven instructions in
  the test for this, now four. `strverscmp` is 5 bytes smaller and its test
  1.6% faster (14 bytes and 4.9% on the 6309).
* **A byte direct-page register is set to 0, 1 or -1 in place.** Zero is one
  `clr`; with A and B busy, 1 is `clr ; inc` and -1 `clr ; dec`, in place of
  a push, load, store and pull. On the 6309 the C library is 82 bytes smaller
  at `-Os`, 191 with the math library.
* **A byte of a stack argument is compared where it lies.** `strchr(s, c)`
  loaded the low byte of `c` into B and compared each character with it
  through the stack (`pshs b ; cmpa ,s+`); it now compares with the argument's
  slot (`cmpb 3,s`). `strchr` is 6 bytes smaller and its test 8.8% faster at
  `-Os`.
* **A floating-point comparison is called once.** A comparison whose result
  is used in more than one block was made again in each of them, and each was
  another call to the compare routine. One call now serves. `fma` is 280
  bytes smaller at `-Os`, and a test that checks every comparison of pairs of
  values is 14.7% faster.
* **A 16-bit count whose low byte is used in its loop is stepped in X.** In
  `for (i = 0; i < n; i++) c ^= (char)i;` the 6809 kept the count in D as two
  byte additions, and the byte being built in memory. The count is now one
  addition in an index register. The tests of `memset` and `strncpy`, which
  fill and check buffers with `(char)i`, are 4% to 5% faster. (The 6309
  already did this, in W.)
* **A loop no longer reloads a direct-page value it has just stored, when
  the reload is not its first instruction.** A loop whose end stores X to a
  direct-page register and whose start loads it again had the load moved out
  of the loop only when the load came first. It now moves from behind
  instructions that have nothing to do with it (`lda <__rs0lo ; ldx <__rs0`).
* **Two index registers are compared through a slot one of them is already
  in.** The 6809 compares two registers by pushing one and comparing the
  other with the top of the stack (`pshs y ; cmpx ,s++`). Where the pushed
  register has just been stored to a stack slot, or loaded from one, the
  compare reads the slot (`cmpx 28,s`): seven cycles for sixteen and a byte
  or two less. An index register stored to a slot is also now known to hold
  it, so a reload of the slot into the same register goes. The qsort tests
  are 0.2% to 0.9% faster on the 6809.
* **A call through a pointer kept in the frame reads it there.** When a
  function pointer has to live in the frame, each call through it is
  `jsr [2,s]`, made that way by the register allocator as it puts the pointer
  there. It used to reload the pointer for the call, and the reload could
  take an index register from a value that was being held across the call,
  so that both ended up in the frame and the register was saved and restored
  for nothing: `puts` kept both the stream and its put function in the frame
  with U unused. The C library is 74 to 335 bytes smaller at every level, and
  several of the sprintf tests are 2% to 6% faster.
* **An index register is copied with `lea` on the 6809.** `tfr u,x` is six
  cycles there and `leax ,u` four, in the same two bytes. Every copy between
  two of X, Y, U and S is now the `lea`, except a copy into X or Y where the
  Z flag is still wanted (`leax` and `leay` set it). The 6309, whose transfer
  is four cycles in native mode, keeps `tfr`. Code size does not change; the
  6809 levels are 0.08% to 0.17% faster, with nearly every test a little
  quicker.
* **An index register is stored and loaded itself, not through D.** A word
  that arrived in an index register and was given D to live in was moved
  there to be stored, `tfr x,d ; std 2,s`, and one wanted in an index
  register was loaded into D and moved, `ldd 2,s ; tfr d,x`. With D wanted
  for nothing else these are `stx 2,s` and `ldx 2,s`, at every optimisation
  level. picolibc is 158 bytes smaller at `-Os` and 173 at `-Oz`; 1,301 of
  3,586 measured runs are faster and none slower.
* **OS-9, with a frame pointer: a value that X has in it is stored and
  compared from X.** Such a function has X as its one index register, and
  what would live in an index register lives in D or the direct page. An
  address just formed in X, or a pointer a call returned in it, was moved to
  D to be stored or compared, `leax 4,y ; tfr x,d ; std ,s`; it is now
  `leax 4,y ; stx ,s`, and `cmpx #100` for `tfr x,d ; cmpd #100`. picolibc
  for OS-9 built with `-fno-omit-frame-pointer` is 706 bytes smaller at
  `-Os`.
* **A function with a frame pointer has a smaller frame around its calls.**
  The frame was allocated before the frame pointer was pushed, so the
  pointer stood beyond the whole frame from the return address, the area
  for outgoing arguments was pushed and popped around every call that had
  any (`leas -4,s` ... `leas 4,s`), and the return could not be folded into
  the pull. The saved registers are now pushed first and the frame pointer
  set there, the frame allocated after it with the outgoing-argument area in
  it, and the smallest objects put nearest the pointer, where they cost no
  offset byte: `pshs y ; leay ,s ; leas -10,s` ... `leas ,y ; puls y,pc`. A
  function that moves the stack pointer itself (a variable-length array)
  still pushes its arguments. picolibc for OS-9 built with
  `-fno-omit-frame-pointer` is 10,384 bytes smaller at `-Os`: 5.4% larger
  than without the option, where it was 16.3% before this and the two
  changes above. Code without a frame pointer does not change.
* **A function with a frame pointer and no frame does not put S back.** Its
  epilogue set S from the frame pointer, `leas ,y ; puls y,pc`, to give up
  a frame. With no locals and no outgoing-argument area there is none, S is
  where the frame pointer points, and the return is `puls y,pc` alone. A
  function that moves S itself (a variable-length array) still sets it.
  With `-g` the call-frame information follows S again from the pull.
  picolibc for OS-9 built with `-fno-omit-frame-pointer` is 402 bytes
  smaller at `-Os`.
* **A word on its way to a direct-page register is fetched by the register
  that reads it next.** A value kept in the direct page gets there through a
  machine register. When that was D and the next thing wanted the value in
  an index register, it was loaded back: `ldd 4,y ; std <r ; ldx <r`. With D
  wanted for nothing else the index register makes the fetch, `ldx 4,y ;
  stx <r`. It is mostly a function with a frame pointer on OS-9 that does
  this, where every pointer lives in D or the direct page: picolibc for OS-9
  built with `-fno-omit-frame-pointer` is 326 bytes smaller at `-Os`.
  Elsewhere it is 8 bytes at `-O2` and 7 at `-Og`.
* **A result set on each way to the return is put in X there.** A value
  kept in a direct-page register across the ways into a block, and read
  there once into another register, was stored on each way in and loaded
  at the join: `std <__rs0` before each branch and `ldx <__rs0` ahead of
  the return. Each way in now transfers it (`tfr d,x`), and the stores and
  the load go. A transfer between two registers that hold the same number
  is dropped.
* **A word loaded into D only to be moved to X is loaded into X at the end
  of a block too.** `ldd 4,y ; tfr d,x` is `ldx 4,y`, and `ldd #7 ; tfr d,x`
  is `ldx #7`, when D is wanted for nothing else. At the end of a block
  that goes on, D counted as wanted; the blocks it goes on to now say
  whether it is. The same for a word fetched through D into a direct-page
  register and read next by an index register.
* **OS-9, a copying loop in a function with a frame pointer keeps the
  word copied in D.** With X the only index register both pointers live in
  the direct page, and the count had D: D was pushed and pulled around the
  load of each word and around its store. The word now has D and the count
  waits in the direct page (in W on the 6309); a pass of the loop is 10
  instructions where it was 15. A loop that swaps two words (`permute` in
  getopt) gives D to the word stored first, and the other waits in the
  direct page: 16 instructions a pass where it was 20, with no push or pull.
* **OS-9, a pointer lent to X more than once is not kept in D between.**
  With a frame pointer X is the only index register, and a pointer kept in
  the frame was loaded into D and copied to X for each use: `ldd -2,y ;
  tfr d,x ; leax 2,x ; stx -2,y ; tfr d,x ; ldd ,x` for `va_arg`. Where
  nothing else wants D, the pointer is loaded into X, and a later use finds
  it there, stepped back if it was stepped, or loads it again: `ldx -2,y ;
  leax 2,x ; stx -2,y ; ldd ,--x`. vfprintf and vfprintf_s are 26 bytes
  smaller each.
* **A word kept in the direct page is compared with memory in a free index
  register.** A 16-bit value the allocator kept in a direct-page register
  was loaded into D to be compared with memory, and D was pushed and pulled
  round the compare where it was in use. Where X, U or Y is free the value
  is loaded and compared there, as it already was for a compare with a
  constant. The stack protector's test in a function that returns a byte
  was `ldx 8,s ; pshs d ; tfr x,d ; cmpd __stack_chk_guard,pc ; puls d` and
  is `ldx 8,s ; cmpx __stack_chk_guard,pc`. The C library is 34 to 162 bytes
  smaller at the ten levels measured; the `fmemopen` test is 2.9% to 4.5%
  faster at six of the twelve levels timed and `sig2str` 3.7% to 4.1% at
  three.
* **A volatile read is made by the instruction that uses the value.** A
  volatile read is a load of its own when instructions are chosen, which is
  what makes it happen exactly once. With the other operand in a register
  the 6809 then went through the stack, `lda ,x ; pshs a ; andb ,s+` for
  `*p & b`, and the 6309 through a second register, `lda ,x ; andr a,b`.
  The load is now folded into the instruction that uses the value where
  that reads its operand with one instruction and nothing between the two
  touches memory: `andb ,x` here, `addb REG,pc` for `REG + b`, `addb ,x`
  for a device register summed in a loop. The read is still made once, and
  in its place among the other reads and writes. The stack protector's test
  is `ldd 8,s ; cmpd __stack_chk_guard,pc`, 4 bytes shorter in each
  protected function (2 to 4 for OS-9). The C library has no such read and
  is unchanged.
* **An array closed up over a removed entry is three instructions a pass.**
  `for (; (p[0] = p[1]) != NULL; p++) ;`, the loop in `unsetenv`, was
  `ldy ,x ; sty -2,x ; leax 2,x ; leay ,y ; bne` and is
  `ldy ,x++ ; sty -4,x ; bne`.  Where the loop is left stepping the
  pointer it stores through (as at `-Og`) it is
  `ldd 2,x ; std ,x++ ; bne`.  A load or a store at a constant offset
  from a stepped pointer no longer keeps the step from being folded into
  the access through the pointer itself, and a test of the value just
  stored is the store's own flags.
* **A pointer stepped in a loop is not copied each time round for a use after it.**
  `p + 1` after `while (*(p += 4))` was worked out from where the pointer
  was before its last step, so that pointer was kept beside the stepped
  one, `tfr u,x` every time round.  The use now reads the stepped
  pointer (`leax 4,x ; ldd ,x ; bne` and `leax 1,x` after), and a use of
  the pointer as it was before its last step is one `leax -4,x` after the
  loop where the loop itself only steps it.  `-Og` is 0.08% faster; the
  C library is 67 bytes smaller at `-O2`, 5 at `-Os` and 9 larger at
  `-Og`.
* **A value that is only handed on does not hold a register others need.**
  An argument on its way to a call is loaded from the frame straight into
  its register (`ldx ,s`), within a cycle or two of a copy from the
  register it would have been kept in.  The register allocator counted
  that copy as a use like any other, and so could keep a stream's address
  in U while the function called for every character went through the
  frame (`jsr [,s]`).  The copy now counts for nothing on the 6809 at
  `-O2`, `-O3`, `-Og` and `-Os`.  `-O2` and `-Og` are 0.16% and 0.18%
  faster, programs that do little but print up to 4%; the C library is
  279 bytes larger at `-O2` and 101 at `-Og`.  At `-Os` the four levels
  benched are 0.02% to 0.11% faster, programs that do little but print 2%,
  and the library is 189 bytes larger.  Nothing changes at `-Oz` or
  `-O0`, or on the 6309.
* **A pointer member is read and written in one instruction.**
  `p->next` was an add and a load through its result, where an `int`
  member is `ldd 4,x`: pointers are selected by hand, and that code did
  not take a constant offset.  It does now, for loads and stores, and for
  members of a local struct.  A `FILE` set up in the frame with three
  pointers in it was eighteen instructions and is fourteen.  The C
  library is 1,408 bytes smaller at `-Os`, 1,626 at `-O2`, 1,744 at `-Og`
  and 1,869 for OS-9; `sprintf` of a time is 4.8% faster.
* **The address of a place inside a local is one instruction.**
  `&buf[7]`, or a member of a local struct handed to a function, was the
  local's address and then an add (`leax ,s ; leax 7,x`).  It is
  `leax 7,s`.  A struct with two members handed on no longer has its
  address kept in U, saved and restored, for the second.  The address of
  an aligned local, a place inside the room made for it, is an
  instruction shorter too.  The C library is 93 bytes smaller at `-Os`,
  97 at `-O2`, 273 for OS-9 and 451 at `-O0`.
* **`-g` gives the same code as no `-g`.**
  Debug information is carried through the compiler as instructions of its
  own, and five passes counted them: as a reader of a direct-page register
  (so a store and a reload stayed where a transfer would do), as a user of
  a value about to be moved, as the instruction above a branch, as a read
  of a frame slot.  Eleven of the 566 C files of the library compiled
  differently with `-g` at `-Os`.  Now none does, at any of eighteen
  levels.  The library the bench builds is built with
  `-g`, and is 3 bytes larger at `-Os` and 7 to 133 bytes smaller at the
  eight other optimised levels measured (24 at `-O2`, 101 at `-Og`).
* **A value kept in the frame is reloaded straight into the register that wants it.**
  When the register allocator splits a value into pieces, a copy starts each
  new piece, and where the value is in the frame that copy is simply a
  reload.  It was made one only for byte registers: for anything wider, in a
  function that does not recurse (nearly every one), the value was reloaded
  into a register of its own and copied from there.  The rule came with the
  6502 backend this one started from, where a non-recursive function's frame
  is static memory.  Without it the C library is 764 to 801 bytes smaller at
  `-O2`, `-Os` and `-Oz` (600 at `-Og`, 33 for the 6309 at `-Os`), and the
  tests are faster at each of the fourteen levels measured: 0.27% at `-Os`,
  1.0% for the 6309 at `-Os`, 0.12% at `-Og`.  `test-many-malloc` is 10.5%
  faster at `-Os` and 15.2% on the 6309.  With floating point on the 6309
  the library is 130 bytes larger at `-Os`.
* **A loop's count is stepped and tested by one instruction where the loop leaves on several conditions.**
  `strncmp` leaves its loop when the bytes differ, when one is zero, or when
  the count runs out.  The three were one branch when the loop strength
  reducer chose where to step the count, so the step stayed above them all
  and the count was tested as it had been before the step, a copy kept for
  the purpose and a pointer spilled to make room.  The branch is now split
  into a branch on each condition before the reducer runs, and the test of
  the count follows its step: `leay -1,y ; beq`, and `addw #-1 ; beq` on the
  6309.  test-setenv is 24% faster at `-Os` and 37% on the 6309, and
  test-getsubopt 5.9% and 8.6%.  The C library is 99 bytes smaller at `-Os`
  and 105 at `-Oz`, 8 larger at `-O2` and 99 at `-Og`.
* **Short of index registers, the least used value gives way, not all of them.**
  A 16-bit value that is only loaded, stored, compared and stepped can live
  in an index register, and is moved there when a loop or a stretch of
  straight-line code has one to spare.  Where there were more such values
  than registers, none was moved, and they queued for D through direct-page
  registers and the stack.  Now the value the function uses least stays
  behind, then the next, until the rest fit: `x << 16` on a `long` is
  `ldd #0 ; std 2,x ; ldd 4,s ; std ,x`, two instructions fewer.  On the
  6309, straight-line code whose values D and W hold between them is left
  alone.  The C library is 233 bytes smaller at `-O2`, 295 at `-Os`, 176 at
  `-Os` on the 6309 and 223 at `-Oz`.  All ten levels measured are faster in
  total, by 0.004% to 0.064%; test-sprintf-time is 5.6% faster at `-Os` with
  LTO and the qsort-r tests 2.3% to 3.5% at `-Os` with and without it, and
  at `-Og` the qsort and bsearch tests are 2.0% to 2.8% slower.
* **Debug information no longer decides which values get an index register.**
  The pass that moves a 16-bit value from the accumulator to an index
  register shares out the index registers of each loop and block, and it
  counted debug records among their users: built with `-g`, `strncmp` kept
  its count in a direct-page register, and built without, in Y.  The two now
  give the same code.  The C library is built with `-g`, and is 10 bytes
  smaller at `-O2` and 7 at `-Os`; test-getsubopt is 1.1% faster at `-Os`
  and test-setenv 0.8%.
* **A value a loop hands on when it is left is copied on the way out, not in
  the loop.** A search that returns the pointer it walks keeps using that
  pointer while it runs, so the copy into the result's register was made
  inside the loop, every time round: the compare-and-branch instruction
  that ends each of the loop's blocks hid the way out from the passes that
  would have put the copy there. They now see such a branch like any other.
  Over the tests the code is 0.1% to 0.6% faster at each of the ten levels
  measured, and the C library is 0.4% to 1.4% smaller at every optimising
  level (1,698 bytes at `-Os` on the 6309).
* **A branch on several conditions is a branch on each, with `||` or `&&`
  among them too.** A branch on `c | (a || b)` built a 0/1 value for
  `a || b` and tested it with `c`; in `strncmp`'s loop at `-Os` that value
  was a flag stored on the stack every pass. It is now three branches and no
  value. `strncmp` is 14 bytes smaller at `-Os` (21 on the 6309, 26 at
  `-Oz`), and test-setenv, which spends its time there, is 22% faster at
  `-Os` on the 6809 and 24% on the 6309.
* **A byte compared in a loop and wanted again after it is compared from
  memory.** The 6809 cannot compare A with B, so a loop that loaded two
  bytes and compared them went through the stack every pass
  (`lda ,u+ ; pshs a ; cmpb ,s+`), and it loaded both because the bytes are
  wanted again where they differ. The compare now reads the second byte
  itself (`cmpb ,u+`) and the byte is read again, once, after the loop
  (`subb -1,u`). `memcmp`'s loop takes 23 cycles a pass where it took 35 and
  the function is 8 bytes smaller at `-Os` (12 on the 6309); memmove1 is
  12.4% faster at `-Os` on the 6809 and 5.7% on the 6309. A volatile byte is
  never read twice and stays loaded. The byte may be wanted anywhere down
  that way out of the loop, not only in the first block after it:
  `strverscmp`'s loop is `lda ,x+ ; cmpa ,y+ ; bne`, 12 cycles a pass
  shorter, for 14 bytes more after the loop at `-O2` and `-Os` on the 6809.
* **A byte wanted wide after a loop is no longer widened inside it.** A
  generic rule moves an extension from after a phi to the phi's inputs,
  expecting each to take it in; it counts a load among those, for CPUs with
  an extending load. Here the extension became an instruction after each
  load, and a 16-bit value to keep, on every pass of a loop that compares
  bytes and wants the last pair wide once, afterwards. The rule now leaves
  loads alone (constants, truncations and other extensions still take the
  extension in). test-setenv is 22.9% faster at `-O2`, 16.2% at `-Og` and
  40.1% on the 6309 at `-Os`; test-strverscmp is 2.4% to 3.4% faster at nine
  of ten levels measured. On the 6809 at `-Os` test-setenv is 5.0% slower:
  strncmp's loop there keeps its two bytes and a flag in frame slots.
* **A count beside a byte the loop only reads is stepped in an index
  register.** A loop that looks for a byte holds that byte in B all the way
  round, so D is not free for a 16-bit count. Such a loop was not seen as
  short of accumulators, because it makes no byte of its own, and its count
  stayed in the accumulator bank: in a direct-page register, stepped through
  D, with the byte loaded again every pass. The count is now stepped in X or
  Y. A backwards search (`memrchr` at `-Os` on the 6809) takes 17 cycles a
  pass where it took 31; the function is 4 bytes larger there, 1 at `-Oz`,
  and 19 smaller at `-O2`. The 6309 keeps such a count in W and is
  unchanged.
* **A hot value is no longer left in a direct-page register by a cold one
  in a real register.** Where a value cannot have one register for the
  whole of its life it is split, and the split was costed against what was
  in each register at the time, though the pieces go on to evict whatever
  they outweigh. So a loop's index, live across a call in a block that
  reports an error, could find W held by a loop limit that is read once a
  pass, be split for a direct-page register instead, and be loaded, stepped
  and stored on every pass (`ldd <__rs2 ; addd #1 ; std <__rs2`) with W
  idle. When a split would leave a value in a direct-page register, or
  would not be made at all, it is now costed again with the lighter values
  out of the way, where each of them has another real register to go to.
  On the 6309 `memcpy-1` is 12.6% faster at every level measured and
  `test-memset` 10.7% at `-Os`; the C library's tests are 1.33% faster in
  total at `-Os` and 0.08% to 0.20% at four levels with floating point. On
  the 6809, where the accumulator is the only register of its kind, the
  eight levels measured move by between -0.010% and +0.023%.
* **Loops are laid out with the reach of a short branch in mind.** The
  blocks of a loop can start at any one of them, and the choice was made by
  counting the jumps and fall-throughs each start gives. That count took a
  branch to cost the same wherever it goes, where one out of the reach of an
  8-bit offset is two bytes and two or three cycles more. So a long loop
  body could be put between a loop's head and its step to turn one jump
  into a fall-through, leaving the head, a `continue` and the step each a
  long branch from the next (`lbsr wctomb ; cmpx #1 ; bge ; lbra`). The
  branches each start would leave out of short range are now counted too.
  `test-iconv`, most of which is one such loop, is 1.7% faster at `-O3` and
  1.6% at `-O2` on the 6309, 0.8% to 1.4% elsewhere; `memcpy-1` is 2.3%
  faster at `-Os`. The C library's tests are faster in total at all ten
  levels measured, by up to 0.23%.
* **At `-Os` and `-Oz` a two-way branch tests for the likely target.** A
  block that ends in a conditional branch and a jump, neither to the code
  that follows it, runs the jump whenever the branch is not taken. Above
  `-Os` the branch already tested for the likelier target; for size the
  pair was left as written, so the likely path could pay for both
  (`bne Report ; bra Next`, 6 cycles, where `beq Next ; bra Report` is 3).
  The two are the same size, so it is now done at every level. The C
  library's tests are 0.27% faster in total at `-Os` and 0.43% on the 6309
  (`memmove1` 3.3% and 4.5%); the library's size does not change.
* **A loop counter is not left in U while Y holds something used less.** A
  counter stepped by LEA and tested for zero costs nothing to test in X or
  Y, whose LEA sets Z (`leay -1,y ; bne`), and a `cmpu #0` on every pass
  in U, whose LEA does not. With X and Y both taken and U free it was given
  U. It now takes X or Y from a value that is used less, a pointer held
  across the loop for one, and that value moves. With this and the next
  item, `memmove1` is 3.9% faster at `-O2`, 3.1% at `-Os` and 5.7% at
  `-Os` with link-time optimization.
* **A spilled direct-page byte is read in place more often.** A byte taken
  from a direct-page register for a wide add, subtract or compare and
  spilled is read where it is (`sbca <__rs1hi`) when nothing can still read
  its stack slot. A later store of a pointer to the same slot (`sty 4,s`)
  was not seen as ending the byte's life there, and the byte went through
  the stack (`ldb <__rs1hi ; stb 4,s ; sbca 4,s`). The C library is 66 to
  491 bytes smaller at every level but `-O0`.
* **A string walked to its terminator keeps its test.** `while ((c = *s++))`
  with `c` used in the loop tests the byte with a branch alone, a load
  having set the flags (`ldb ,u+ ; beq`). Where the string is a constant
  the number of passes is known, which is what `puts("...")` becomes when
  link-time optimization puts it inline, and the test was replaced by one
  of a counter. With the pointer and the output routine in the two saved
  index registers, the counter went to the stack and back round every call
  (`std ,s ; ldb ,y+ ; ... ; ldd ,s ; addd #-1 ; bne`). The test now stays
  as written when the loop uses what it loads, and the loop is the load,
  its branch and the call. With link-time optimization at `-O2`, 44 of the
  C library's 235 tests take fewer cycles, the ones that mostly print by up
  to a fifth (`test-except` 18.5%). Without link-time optimization nothing
  in the library changes.
* **D saved less often.** A value kept in a direct-page register is now
  tested, compared with a constant and stepped by a constant in a free index
  register (`ldx <__rs3 ; leax 1,x ; stx <__rs3 ; cmpx #1024`) where D used
  to be pushed and pulled round each of those; on the 6309 W is stored to
  such a register directly. The 6809 C library has 316 of these push-and-
  pull pairs where 1.1.0 had 576.
* **32-bit AND, OR and XOR in line on the 6309.** Each was a call to a
  library routine, with both operands copied to the stack first and the
  result loaded back from it. They are now two 16-bit operations, as on the
  6809. The C library for the 6309 made 98 such calls at `-Oz` and 181 at
  `-O2`, and none now; it is 0.8% to 1.9% smaller.
* **Fewer compares with zero, and shorter ones.** A compare with zero was
  already left out after an instruction that had set the flags from the
  same value, for `==`, `!=` and a plain sign test. The compiler now knows
  what each instruction leaves in V and C too. After a load, a store or a
  logical operation any signed condition follows directly (`ldd 4,s ;
  blt`); after an addition, which sets V from the sum, the compare stays
  for those. A compare that stays is the shortest instruction that sets
  the flags its branch tests: `tstb` for `cmpb #0`; on the 6809 `tsta` for
  the sign of D and `subd #0` otherwise, a byte and a cycle less than `cmpd
  #0`; `leax ,x` and `leay ,y` for `cmpx #0` and `cmpy #0` when only
  zero-ness is wanted. A 16-bit test of a byte widened with a zero (`andb
  #2 ; clra ; cmpd #0`) is the byte's own, and a value copied from X to D
  only to be tested is tested in X. The 6809 C library at `-Oz` is 1,174
  bytes smaller for it (0.8%), the 6309's 513 (0.4%).
* **Constants loaded once, and where they are wanted.** A constant was
  loaded wherever it was used, whatever the register already held: a fresh
  `clra ; clrb` for each field zeroed, the start value of a guarded loop
  once for the skipped-loop result and again for the loop. The compiler now
  follows the constants in the registers through a function and drops a
  load of what is already there; `ldd #3` after `ldd #2` is `ldb #3`. It
  knows what a branch has just proved, too, so `if (!p) return NULL;` loads
  nothing. A constant wanted after a branch no longer sits between a value
  and its test (`anda #16 ; ldb #7 ; tsta ; beq` is `ldb #7 ; anda #16 ;
  beq`), and where it wants the very register the branch is testing it is
  loaded after the branch: `if (fd == -1) ... return 0;` was `pshs u ;
  tfr x,u ; ldx #0 ; cmpu #-1 ; beq`, and is `cmpx #-1 ; beq` with the
  `ldx #0` on the other side.
* **Shorter forms where the long one was used.** A byte step that leaves
  the carry unread is `incb`, `decb` or `comb`, not `addb #1`, `subb #1` or
  `eorb #$ff`, and `andb #$ff` is gone. Shifts, rotates, negation and
  complement of a byte in memory are one instruction (`lsr 2,x`), not a
  load, the operation and a store. An address step is folded into the U-based
  access or the store that follows it. A frame of one or two bytes is
  made by the push that saves the registers (`pshs u,d`), not by a
  `leas -2,s` after it.
* **An unsigned comparison's value without a branch.** `return a < b;` for
  unsigned operands was `cmpx 2,s ; blo .t ; clrb ; bra .j ; .t: ldb #1`.
  The answer is the carry, so it is now `cmpx 2,s ; ldb #0 ; rolb`, and
  `a >= b` is `ldb #1 ; sbcb #0`.
* **Multiplication without a call.** `n * 10` called
  `__mulhi3`: 12 bytes at the call and about 140 cycles. On the 6809 a
  constant with up to three non-zero digits in signed binary, the highest
  no more than 64, is now shifts and adds: `n * 10` is `((n << 2) + n) <<
  1`, about 25 cycles. On the 6309 any constant is one `muld`, and so is a
  multiply of two variables, the second factor in a direct-page register
  (`ldd 2,s ; stx <__rs0 ; muld <__rs0 ; tfr w,x`); the 6309 C library no
  longer calls `__mulhi3`. On the 6809 the rest, a constant the shifts and
  adds do not take or two variables, are the runtime's three byte `mul`s
  in line, about 85 cycles for 150, except at `-Os` and `-Oz`.
* **Division by a constant without a call.** A 16-bit divide or remainder
  by a constant called the runtime, about 815 cycles on the 6809. On the
  6309 it is now one `divq`: `x % 10` is `tfr x,w ; clrd ; divq #10 ; tfr
  d,x`, about 35 cycles. On the 6809, except at `-Os` and `-Oz`, it is a
  multiply by the reciprocal and some shifts: `x / 10` at `-O2` is about
  230 cycles in 91 bytes. A function takes at most four that way, the rest
  calls, so one full of them (`mktime`) does not grow by kilobytes. At
  `-Os` the call stays, for size. A divisor that
  is not a constant is still a call on both, as it could be zero.
* **A faster runtime divide.** The 16-bit divide and remainder routines
  share one unrolled core, with no loop counter and no register exchange
  each step, and skip the steps that can only give zero quotient bits: a
  full divide on the 6809 takes about 640 cycles where it took 815, and a
  divide by 256 or more, or of a dividend under 256, about half that. Each
  program that divides is about 160 bytes larger for it.
* **Counted loops test the step's own flags.** A loop counter was stepped
  at the top of the body and tested again at the bottom (`decb ; lda ,u+ ;
  sta ,x+ ; tstb ; bne`). The step now sits next to the branch, which
  reads its flags: `lda ,u+ ; sta ,x+ ; decb ; bne`. It is moved past any
  instruction that does not touch memory; the compiler had taken every
  instruction with an immediate operand (`ldb #8`, `cmpx #n`) for one that
  reads memory, and could not move it past those. A 16-bit counter goes
  in X or Y, whose `lea` sets Z, rather than U, whose `leau` sets no flags
  and needed a `cmpu #0` each time round: `addd ,x++ ; leay -1,y ; bne`.
* **A loop's 16-bit sum stays in D on the 6809.** A loop adding into a
  16-bit value, counted by a byte that arrived in B, kept the count in B
  and the sum in a direct-page register, so each pass was `decb ; pshs d ;
  ldd <__rs0 ; addd ,x++ ; std <__rs0 ; puls d ; tstb ; bne`, about 40
  cycles. The sum now has D, and the count is stepped and tested where it
  is kept on the stack: `dec ,s ; addd ,x++ ; tst ,s ; bne`, about 24. The
  6309 already kept such a sum in W.
* **U saved less often.** A 16-bit value that was only loaded, stored,
  compared or stepped was put in U when X was taken, and U had to be saved
  and restored, though D was free: `pshs u ; ldu 1,x ; leau 1,u ; stu 1,x ;
  puls u,pc`. Such a value is now kept in D (`ldd 1,x ; addd #1 ; std 1,x ;
  rts`), and 50 fewer functions in the 6809 C library save U.
* **A constant result loaded where it is returned.** Where every path into
  a function's return block loaded its constant result into D and the block
  moved it to X, each path now loads `ldx #0` or `ldx #12` itself and the
  `tfr d,x` is gone.
* **A tested condition is not tested again.** A condition a branch has
  tested is known on both of its edges. Returned or used in a block both
  edges reach (`if (next == r->tail) return false; ... return true;` as
  `return next != r->tail`), it was compared a second time and its 0/1
  built with another branch; it is now the constant each way in brings.
* **A wide add or subtract reads its operand in the direct page.** On the
  6809, a 32- or 64-bit add or subtract of a value kept in the compiler's
  direct-page registers took each byte of it out into A or B, spilled it to
  the stack and read it back. It now reads the bytes where they are:
  `*a += *b` on 32 bits is `ldd 2,x ; addd <__rs1 ; std 2,x ; ldd ,x ; adcb
  <__rs0lo ; adca <__rs0hi ; std ,x`, 14 instructions for 29 and no stack
  frame. The 6809 C library at `-Oz` is 1,157 bytes smaller for it.
* **An unsigned compare's value without a branch.** `a < b` used as a
  value, or as a mask in `x | -(a < b)`, was built by branching on the
  compare. It now comes from the carry the compare leaves: `cmpb ,s+ ; ldb
  #0 ; sbcb #0` is 0 or -1. Flags and masks carried round a loop that fit
  in a byte are kept in bytes and widened once after it. So
  `timingsafe_memcmp` no longer branches on the bytes it compares, and
  takes the same time whatever they hold, as its name promises; at `-Os`
  it is 96 bytes where it was 149.
* **`&&` and `||` branch on each compare.** A branch or a choice of value
  on `p >= lo && p < hi` built a 0 or 1 from the first compare and tested
  it; it now branches on each compare in turn. The C library is 0.3-0.6%
  smaller at every optimised level.
* **Compares with the direct page save nothing.** A compare and branch of
  D or W against a direct-page register (`cmpd <__rs0`) was wrapped in a
  push and pull of D, which it does not touch, and two direct-page words
  were compared through a saved D (`pshs d ; ldd <__rs0 ; cmpd <__rs1 ;
  puls d`); they are now compared through a free index register (`ldx
  <__rs0 ; cmpx <__rs1`). A loop bounded by a direct-page register no longer
  pays 11-14 cycles a pass for it: `test-malloc-stress` is 19% faster on
  the 6309, and `memset_probe` 20% faster at `-Og`.
* **Loops that walk memory get a pointer for each access.** The compiler was
  never told that an access can step its pointer (`,x+`, `,x++`), and where
  a loop was written with an index it kept the index: two strings compared
  at `l[i]` and `r[i]` were a `leax d,x` each, every time round, through
  the accumulator the bytes were in. Each now has a pointer of its own, and
  only a step of one or two, on a register that is itself the address,
  counts as free. picolibc's tests take 1.3% fewer cycles at `-O2`, 1.0% at
  `-Og` and 0.9% at `-Os`, the 6309 at `-Os` the same, with the copying
  and filling tests ahead of that (`memmove1` 25% at `-O2`, `memcpy-1` 9%,
  `test-memset` 7-9%).
* **At `-Os`, `inline` no longer overrides the request for size.** A
  function marked `inline` was inlined at `-Os` almost as freely as at
  `-O2`, however many callers it had: `qsort`, whose two swap helpers are
  `static inline` and called from twelve places, was 3,275 bytes against
  1,935 at `-Oz`. At `-Os` such a function is now inlined when it would be
  without the word, and no sooner. The `-Os` C library is 3.1% smaller for
  the same cycles over its tests; a few programs are 1-3% slower (sorting,
  and writing through `fwrite`). `-O2` and `-Oz` are unchanged. Where one
  helper matters, `__attribute__((always_inline))` still inlines it at any
  level.
* **A loop tested at the bottom steps its pointer with the read.**
  `if (*s) do ... while (*++s);` stepped the pointer and then read through
  it, `leax 1,x ; lda ,x`, every time round, because the 6809 has `,x+` and
  nothing that steps first; so did any loop whose pointers the optimiser
  had rewritten that way after they were chosen. The pointer that goes
  round such a loop is now the stepped one, and the read steps it:
  `lda ,x+`, with the first step taken by the read ahead of the loop. Two
  strings compared in step are `ldb ,x+ ; cmpb ,u+` and a branch, 6 cycles
  a byte less than before, and the compare no longer wants a third pointer
  register. Small over the whole of picolibc's tests (0.02% fewer cycles
  at `-O2`, 0.04% at `-Os`, 0.07% on the 6309, nothing at `-Og`), larger
  where a program lives in such a loop: `test-setenv` takes
  5-6% fewer cycles, `test-getsubopt` 3% at `-Os`. Where no read ahead of
  the loop can take the first step it is an `leax` before the loop, made
  only if the loop cannot be left before its own step (a loop that
  compares first, like `strcmp`'s, is left as it was), and at `-Oz` not at
  all: there the C library is 2 bytes smaller for the change and no
  function is larger.

Measured over every level of the bench against 1.1.0, on the tests whose
source has not changed since (about 150 a level): on the 6809 the test
programs take 6-8% fewer cycles at every optimised level and 14-16% fewer
at `-O0`, and are 4-5.5% smaller (all but `-O3` with link-time
optimisation, 1% larger). On the 6309, which leans on the direct-page
registers much less, they take 3-6% fewer cycles and are 1.5-3.5% smaller.
The 6809 C library at `-Oz` is 7.0% smaller (151,188 to 140,555 bytes of
text). picolibc's own source moved on in the meantime, and that, not the
compiler, is behind the few tests that got slower: the smallest programs
pay about a thousand cycles more for its new checks at exit, and `fwrite`
now checks that a file is open for writing.

* **More 16-bit adds and subtracts kept whole.** A 16-bit add or subtract
  whose result was also used again later -- a remainder stored and then
  corrected by `rem - d` -- or one of whose operands another add or
  subtract also used, was done a byte at a time (`subb ; sbca`). Those are
  now one `subd`/`addd` (`subr`/`addr` on the 6309): the 6309 library at
  -Os has 23 such byte pairs where it had 84, and each library is 2.1 to
  3.6 KB smaller.
* **6309: a `long` moves between two places in memory as one.** A 32-bit
  value copied from one stack slot to another, as an argument put in place
  for a call is, went a word at a time through D
  (`ldd 26,s ; std ,s ; ldd 28,s ; std 2,s`). With Q free it is now
  `ldq 26,s ; stq ,s`. The C library is 1.9 to 3.1 KB smaller and its
  floating-point builds 70 to 73 KB (8%) smaller, the tests run 0.7% to
  1.3% faster with none slower, and up to nine more of the floating-point
  tests that were too big for the memory now fit.
* **A member of a local array or structure is reached from the stack
  pointer.** `a[1] = x; return a[2];` on a local array made the array's
  address in U first, which also meant saving and restoring U:
  `pshs u ; leas -8,s ; leau ,s ; stx 2,u ; ldx 4,u ; leas 8,s ; puls u,pc`.
  A load, store or arithmetic operand at a constant offset into a frame
  object is now addressed like the object itself
  (`leas -8,s ; stx 2,s ; ldx 4,s ; leas 8,s ; rts`), in frames small
  enough for a one-byte offset. The C library is 0.7 to 2.2 KB smaller on
  the 6809 and the tests run 0.4% to 0.5% faster.
* **Part of a value in memory is loaded by itself.** `(int)l` for a
  `long l` in memory read all four bytes on the 6309 and moved the low
  word twice, `ldq 2,s ; tfr w,d ; tfr d,x`; it is now `ldx 4,s`. The same
  goes for a byte of a word or of a long on either processor, and for a
  part taken with a shift: `l >> 16` is a load of the high word, and
  `(unsigned)(ll >> 48)`, which called `__lshrdi3`, is one load. The 6309
  C library is 0.8 KB smaller at -Os (3.0 KB with floating point) and its
  tests run 0.3% faster; the 6809 library is 30 to 54 bytes smaller with
  cycles unchanged, one test apart (`memrchr` at -Os is 10% slower: its
  byte argument is now loaded inside the loop).
* **A `long long` shifted by 16, 32 or 48 bits is its words moved.** Each
  was a call to `__lshrdi3`, `__ashrdi3` or `__ashldi3` with the value
  passed in memory, on both processors. The C library's floating-point
  code takes a `double` apart with `x >> 32` and puts it back with
  `hi << 32`, so `copysign` made three library calls to move one bit: it
  is now 25 instructions and no call. Any 64-bit generator that returns
  its high half gains too. Measured over the test suite, the totals at
  -O2, -Og and -Os fall by 16% to 18% on the 6809 and 25% on the 6309,
  with and without floating point or LTO (`test-memmem` and `test-memchr`
  by 44%, the `stdbit` leading-zero tests by 46%, `test-catan` by 37%). The
  6309 floating-point C library is 14 KB smaller at -Os, and eight more
  floating-point tests fit in memory.
* **A `long` shifted right by 31 is its sign, taken from the top byte.**
  `x >> 31` called `__ashrsi3` or `__lshrsi3`; it is how `isinf`, `isnan`
  and a signed division by a power of two turn a sign into a number. It is
  now `ldb ; sex` and two stores. The 6309 floating-point tests at -Os run
  5% faster in total (`test-casin` and `test-catan` 9%), and
  `test-malloc-stress` 4% to 8% faster at every level.

### A debugger, and a bundle for Windows on arm64

* **lldb is in the Linux and macOS bundles**, as `lldb` and `mc6809-lldb`.
  It attaches over gdb-remote to a program running on USim
  (`usim09batch --gdb`) or any other 6809 gdb server: breakpoints,
  stepping, backtraces, and registers and variables in every frame. Each
  host's build runs it against a program on USim, and each bundle is
  checked the same way after it is unpacked. It needs libxml2, which macOS
  and nearly every Linux system have, and has no Python or Lua scripting.
  How to use it is in `MC6809-Toolchain-Usage.md`. The Windows bundles do
  not have it yet.
* **Debuggers can show values in the direct-page registers.** From `-O1`
  up the compiler keeps many values in `__rs0`..`__rs3` and
  `__rc0`..`__rc15`, and its debug information gave them register numbers
  no debugger knows, so lldb and gdb showed them as unavailable. It now
  gives their address in the direct page, wherever the page is and under
  OS-9, and ends such a value before a call that reuses its register, so
  that a caller's frame never shows the callee's value instead. With
  `-gdwarf-4` a location that changes within a function still cannot name
  them.
* **lldb can show values in the 6309's own registers.** A variable the
  compiler keeps in W, E, F or Q (a `long` in Q, say) was unreadable: the
  emulators sent only the 6809's registers and lldb had no numbers for
  the 6309's. USim with `--hd6309` and MAME's 6309 now send E, F, W, Q,
  V and MD, and lldb knows them. CI and the release now use that USim.
  gdb needs a longer register description for a 6309 (see
  `MC6809-Toolchain-Usage.md`).
* **lldb's unwinder takes its rules from the compiler.** Where a frame has
  no unwind information of its own, lldb now builds its rule for it from
  the compiler's description of a function's entry, instead of a copy of
  that rule written into lldb.
* **The libraries no longer say where they were built.** picolibc and the
  compiler-rt builtins and start-up objects named the building machine's
  directories in every `__FILE__` and debug line.  They now name their
  sources by where they sit in their own trees (`picolibc/libc/...`,
  `compiler-rt/lib/...`), with the same code as before, and the bundle is
  refused if any library still names the build's directories.  To list a
  library's source in lldb, map those names to a checkout (see
  `MC6809-Toolchain-Usage.md`).
* **Every host's compiler makes the same code.** In SNAPSHOT-20261212 the
  linux-x86_64 bundle's libraries differed from the arm64 bundles' in 15
  of 1,838 files (registers chosen differently, a function 2 bytes longer).
  Its compiler was built by GCC, which on x86-64 evaluates a call's
  arguments right to left, and in seven places the legalizer built two
  instructions as the arguments of one call, so their order, and the
  register allocation after it, depended on what had compiled the
  compiler. Each is now built in a statement of its own, in the order the
  arm64 hosts already used; their libraries are unchanged. A release is
  now refused if two bundles' libraries or start-up objects differ.
* **The Windows bundles' libraries are the same bytes as the others'.**
  Their code already was, but a compiler running on Windows wrote the
  directories of a library's headers into its debug information with `\`
  (`picolibc\libc\include`), and their `picolibc.h` ended its lines with
  CR LF. Debug paths for the 6809 are now written with `/` whatever the
  host, and the installed headers end their lines with LF. A release is
  refused if any of the target's files -- code, debug information or
  headers -- differs between bundles.
* **Windows on arm64 has a bundle of its own**,
  `mc6809-toolchain-<version>-windows-aarch64.tar.gz`, built natively on
  an arm64 runner and checked as the x86-64 one is. Like that one, it is
  experimental and cannot run what it builds. Its tools are compiled with
  clang-cl rather than MSVC, whose arm64 compiler stops with internal
  errors on LLVM's sources.

### Calls in tail position

A call that is the last thing a function does is now a jump. `return g(x +
1);` was `leax 1,x ; lbsr g ; rts` and is `leax 1,x ; lbra g`: `g` returns
straight to this function's caller. It is shorter and faster, and it uses no
stack, so two functions that call each other in turn, or a long chain of
calls each made last, run in constant stack.

* **What is jumped to.** A named function (`lbra g`); a library routine the
  compiler calls for you (`return a / b;` is `lbra __divhi3`); and a function
  reached through a pointer. A pointer that is in memory is read by the jump
  itself: `return s->put(s, c);` is `jmp [4,x]`, a handler in a global is `jmp
  [handler,pcr]` (in an OS-9 module, `jmp [mc6809_os9_data(handler),u]`), and
  a function handed over on the stack is `jmp [2,s]`. An entry of a table
  chosen at run time is read by the jump too: `return ops[i]();` is `jmp
  [d,x]` (and a call that is not last is `jsr [d,x]`). A pointer read from
  memory and tested first, as in `if (f) return f(x);`, is read again by the
  jump when nothing between could have written to memory. Any other goes
  through X (`jmp ,x`), or through D when X carries an argument (`tfr d,pc`).
* **When.** The arguments in X and B are free. An argument on the stack goes
  where the callee will find it, which is space this function's caller pushed
  and will pop: so it has to land exactly on one of this function's own
  arguments, of the same size. If it is that very argument, unchanged, it is
  left where it is; otherwise it is written over it, just before the jump
  (`return g(p, n + 1);`, with `n` on the stack, is `ldd 2,s ; addd #1 ; std
  2,s ; lbra g`). An argument is written over only where that costs nothing
  elsewhere: where it is not needed after another call, nor handed to one.
  So `long f(const char *s, char **e, int b) { return g(s, e, b); }` is `lbra
  g`, two functions that call each other with changing arguments on the
  stack run in constant stack, and a callee that takes more on the stack than
  its caller was given stays a call. A result too large for a register
  (`long`, `long long`, floating point, a structure) is written through a
  pointer the caller hands over in X; that pointer is passed on when the two
  functions' results are of the same type.
* **A return that several paths share.** In `if (a) return g(b); return b +
  1;` the call becomes a jump too, through a pointer as well as to a named
  function. At `-Oz` this is done only where it does not cost a byte, and at
  `-Os` and `-Oz` not where an argument has to be written over.
* **`[[clang::musttail]]`** is accepted wherever the call can be made as a
  jump, at any optimisation level, and is an error where it cannot
  (`musttail call cannot be made as a jump`).
* **Where it is not done.** At `-O0` (it is done from `-O1` up, and at
  `-Og`); in an interrupt handler; and with `-fno-optimize-sibling-calls`,
  which turns it off.
* **Debugging.** A function that left by a jump is not on the stack any more,
  so it is missing from a backtrace taken in the function it jumped to.

In the 6809 C library built for size (`-Oz`), 54 functions are smaller and
none is larger (755 bytes in all): a wrapper such as `strtol_l` went from 44
bytes to the 3 of its `lbra`. At `-O2` it is 55 functions and 592 bytes, again
with none larger.

### Corrections to 1.1.0

* 1.1.0 shipped without its Windows bundle, though its notes describe one.
  The roll mistook the Windows path to picolibc for a relative one, so it
  could not find picolibc's licence and stopped before packing; the Linux
  and macOS rolls were not affected.  The roll now takes each licence's path
  as given.  Until a release has a Windows bundle again, the 1.1.0-rc3
  bundle is the nearest: the compiler and C library are the same as
  1.1.0's.
* Where the notes for 1.1.0 and before give a figure "at `-Os`", for the
  test suite or for the C library, the code measured was compiled with
  `-Oz`. The C library's build system spells its size setting `-Oz` for
  clang, and the levels named `Os` were set up with it, so they measured
  the same code as the `Oz` levels beside them. The figures stand, as
  figures for `-Oz`. The C library in every bundle up to 1.1.0 is built
  that way too; from this release there is an `-Os` one beside it (see "A
  fast C library beside the small one").
  `-Os` itself is measured from this release on: on the 6809 it takes 4.8%
  fewer cycles than `-Oz` over the test suite, and makes a C library 9.8%
  larger.

### Wrong code fixed

* **A volatile location is read once.** `char f(volatile char *p, char b)
  { return *p + b; }` compiled to `lda ,x ; addb ,x`: the byte was read
  twice, by a load whose value was then not used and again by the add. The
  same happened to a byte read through a pointer and an offset, at a fixed
  address (`*(volatile char *)0xFF41`), or from a volatile local, wherever
  the instruction using the value could take it from memory; two reads in
  the source became three. A device register that changes or acknowledges
  when it is read saw the extra access. Volatile globals, and 16-bit reads
  whose other operand came from memory, were not affected. 1.0 and 1.1.0
  both do this. Each volatile read is now one instruction, here `addb ,x`.
* **A test of one byte of a 16-bit value is no longer dropped.** The
  compiler removes a test of a register when the instruction before it has
  already set the flags from that register. It took an instruction that
  sets them from all of D (`ldd`, `mul`) to have set them for A and for B
  too, and dropped a `tsta` or `tstb` that followed. 1.1.0 does this after
  a 16-bit load or addition, and at `-O0` it is wrong code there: with `x`
  a 16-bit value, `if ((unsigned char)x)` compiles to `ldd ,s ; beq` and
  branches on all of `x`, so $0100 is taken for non-zero. With
  optimisation 1.1.0 tests such a byte another way, and the lost test
  shows only where the other byte was known to be zero: seven places in
  the 6809 C library, each testing the result of a 64-bit compare, none of
  them wrong in effect. During the work on this release it reached
  optimised code too, when a byte product began to stay in the
  accumulator: `if ((a * b) >> 8)` branched on the whole product. Each
  instruction now records the one register its flags describe, and nothing
  else is taken for it.

* **A load through a pointer no longer overtakes the store of the
  pointer.** The indirect forms (`ldd [4,s]`, `ldq [n,r]`, `std [n,r]`)
  read memory twice: the pointer, and then what it points at. The compiler
  recorded only the second read, so nothing kept a store to where the
  pointer lives ahead of the instruction. In 1.1.0 and before, at `-O0` on
  the 6309, `long v = *p;` in a function taking `p` compiled to `ldq
  [4,s]` nine instructions before the `stx 4,s` that puts `p` there, and
  loaded through whatever the slot held. Every indirect form on both
  processors was open to it; unoptimised code is where a pointer sits in
  a slot that has just been written, and the 6309 was not tested
  unoptimised. It is now: the bench has an `O0-hd6309` level.

* **A byte negate says what it changes.** `nega`, `negb` and, on the 6309,
  `negd`, when the compiler made them from its own negate, named neither
  the accumulator they negate nor the carry they set. A later pass could
  then take A for unchanged across `nega`, or the carry for what set it
  before. During the work on this release it did: a step was moved below
  a `nega` to the test of A, and `stdc_bit_ceil` of an 8-bit 254 gave 2
  instead of 0. The
  defect is in 1.1.0 too, with passes there that could act on it; no wrong
  code from it has been found in the 1.1.0 C library.

* **With `-g`, the variables of a function with a frame pointer were
  described in the wrong place.** The debug information gave each an offset
  from the frame pointer that was short by the bytes of the registers the
  function saved on entry: `a` at offset 4 from U where the code kept it at
  `6,u`, so a debugger showed the variable next to it. Where the code
  addresses an object of the frame and where the debug information says it
  is now come from one calculation. Functions without a frame pointer were
  described correctly.

* **6809: `a & **pp` no longer loses the caller's Y.** A 16-bit AND, OR or
  XOR whose operand was read through a pointer that was itself read from
  memory (`a & **pp`, `a | *q->p`) loaded that pointer into Y and did the
  two bytes from there, without Y being saved or restored: a register the
  caller relies on came back changed. `unsigned f(unsigned a, unsigned
  **pp) { return a & **pp; }` at -O1 or above shows it: `ldy [4,s] ; andb
  1,y ; anda ,y` with no push of Y. In a function with a frame pointer on
  OS-9 the register overwritten was the frame pointer itself. The pointer
  is now loaded into a register the compiler has to hand. The 6309, which
  has `andd [n,r]`, was not affected; 8-bit operations and 16-bit
  addition, subtraction and comparison were not either. 1.0 and 1.1.0
  both do this.

### Compiler failures fixed

* **An overflow flag kept in a variable, with `-g`.** `_Bool c =
  __builtin_add_overflow(a, b, &s);` on `long` operands, branched on,
  stopped the compiler at `-O1` and above when debug information was asked
  for ("PHANTOM_CARRY physreg in EXPLICIT operand"). The flag goes from the
  add to the branch in the carry bit, which is no register a debugger can
  be pointed at, and the debug information named the compiler's stand-in
  for it. The variable now has no location there.

* **"Ran out of registers" on the 6309 with a 32-bit value in a loop.** A
  32-bit value lives in Q, which is all four byte accumulators at once. A
  loop that kept one while storing its low byte through a pointer (a
  wide-to-narrow string copy does) could stop the compiler with "ran out of
  registers during register allocation". The allocator had evicted the
  byte from B to make room for Q on the grounds that the byte could move to
  A, and A is part of Q. 1.1.0 fails the same way. The check now knows
  that a register which overlaps the one being taken is no refuge.

* **"Ran out of registers" on OS-9 in a function with an aligned local.**
  A local declared with an alignment (`alignas`) had the frame rounded down
  to that alignment, which takes a frame pointer, and on OS-9, where U is
  the data-area base, that was Y. The function was left with X alone and
  could not store a pointer through a pointer: "ran out of registers
  during register allocation". `modf` and `modfl` did the same without an
  `alignas` in sight at `-O1` and above, because the temporary for their
  second result asked for the alignment of its size. 1.1.0 fails the same
  way. The frame is no longer realigned on either target. An aligned local
  is given room to spare and its address is rounded up, which costs the
  same few instructions where it is declared and no register afterwards;
  on bare metal such a function keeps U. `alignas` on a local of run-time
  size, and stack-argument access beside an aligned local, work as before.

* **`(a > b) - (a < b)` stops the compiler no longer.** At `-O1` and above
  the optimiser recognises this, the usual way to write the result of a
  comparison function, and turns it into a three-way compare. The backend
  had no rule for one, and stopped with "unable to legalize instruction:
  G_SCMP", at every operand width, signed and unsigned, on both
  processors. 1.1.0 does the same. It is now compiled as the two compares
  it was written as.

* **`-fstack-protector` compiles, and works.** A function given a stack
  protector stopped the compiler with "pseudo instruction was never
  lowered: LOAD_STACK_GUARD": `-fstack-protector`, `-fstack-protector-strong`
  and `-fstack-protector-all` alike, at every level, for both processors
  and both targets. 1.1.0 has no lowering for it either. A protected
  function now keeps a copy of `__stack_chk_guard` between its arrays and
  what was pushed on the way in, and calls `__stack_chk_fail` if the copy
  has changed when it is about to return; picolibc supplies both. It costs
  18 to 20 bytes of code and 2 of stack in each protected function. What it does
  and does not catch on this machine is in
  [the usage notes](MC6809-Toolchain-Usage.md#the-stack-protector).

* **A variable-length array compiles at `-O0`, and inside a loop at any
  level.** The scope of a variable-length array keeps the stack pointer on
  its way in and puts it back on its way out. The backend had a rule for
  making the array and none for those two, and stopped with "unable to
  legalize instruction: G_STACKRESTORE" wherever the optimiser had not
  removed them: always at `-O0`, and at every level when the array was
  declared in a loop, or in a block with more of the function after it. Both
  processors; 1.1.0 has no rule for them either. Each is now a copy of S,
  kept in the frame across a call (`sts 4,u` ... `lds 4,u`), so an array
  made anew each time round a loop lies in the same place every time.

* **Variable-length arrays and `alloca` on OS-9.** Both move the stack
  pointer by an amount known only when the program runs, so the function
  needs a frame pointer to find its locals with. On bare metal that is U.
  On OS-9 U is the base of the process's data, and the compiler stopped
  with "OS-9 MC6809 does not support a taken frame address or
  variable-sized objects". The frame pointer on OS-9 is now Y
  (`pshs y` / `tfr s,y` ... `tfr y,s` / `puls y,pc`), and
  `-fno-omit-frame-pointer`, which OS-9 ignored, gives every function one.

  A function with a frame pointer on OS-9 has X as its only index register,
  and pays for it: pointers live in D or in the direct page and take turns
  in X (`ldx <__rs1` ... `ldd ,x++` ... `stx <__rs1`), a pointer stored
  through a pointer goes by way of D, and a call through a pointer whose
  first argument is a pointer goes through a slot in the frame
  (`jsr [2,y]`).
  Functions without one are compiled exactly as before. picolibc built with
  `-fno-omit-frame-pointer` is 17% larger on OS-9 at `-Os` (147,329 bytes of
  code to 172,241) and 18% on the 6309 (142,590 to 168,648); built that way
  every one of its tests that still fits passes under NitrOS-9, on both
  processors and with floating point.
  Two things are refused in such a function, each with a message that says
  why: inline assembly that uses Y, and an operation that reads through two
  pointers at once and has no form that takes one of them in D (none was
  met in the C library).

* **"Ran out of registers" on the 6309 with a 32-bit value across a
  branch.** At the end of a block the register allocator put the copy that
  starts a new piece of a value immediately above the branch. Where the
  branch tests something just loaded or computed for it (a 32-bit operand
  reloaded into Q, a byte in A or B), the copy landed between the two, and
  a 32-bit value has no register that avoids either. The C library's `y0`,
  `y1` and `rootn` stopped the compiler that way when built with link-time
  optimization and floating point. The copy now goes above the load. Code
  for the 6809 is unchanged; on the 6309 the C library with floating point
  at `-Os` is 52 bytes smaller.

* **`__builtin_return_address` and `__builtin_frame_address`.** Both stopped
  the compiler with "unable to legalize instruction", at every level and on
  both targets, and so did `-finstrument-functions`, which passes each
  function's return address to its hooks. With a level of 0 they now
  compile: the return address is one load (`ldx ,s` in a function with no
  frame), and in an interrupt handler it is the interrupted program's PC.
  The frame address is the frame pointer, which taking it gives the
  function. A level other than 0 is an error with the line it is on: a
  function keeps no link to its caller's frame.

* **"Broken module" at link with `-g`, `-flto` and `-O3`.** A loop that
  counts characters up to a zero is compiled as a call of `strlen`. When the
  loop had been duplicated for the case where a pointer is null, the call
  had no source line, and with the C library linked in by `-flto` the
  link stopped: "inlinable function call in a function with debug info
  must have a !dbg location". The call now has the line of the load it
  replaces. `mbstowcs` in the C library was one such loop.

* **`ldexp` and `frexp` as builtins.** `__builtin_frexp` and
  `__builtin_frexpf` stopped the compiler at every optimization level with
  "unable to legalize instruction", and so did `__builtin_ldexp`, and with
  `-ffast-math` (`-Ofast`) anything the optimizer turns into it: `x *
  exp2(n)`, `pow(2.0, n)`, `exp2f(n)` with `n` an integer. All of them are
  now calls of the C library's `ldexp`, `ldexpf`, `frexp` and `frexpf`.

### Direct-page allocation

* **`-mlto-dp=N` works, and is no longer refused.** At link-time
  optimisation it tells the compiler the program has N bytes of direct page
  to spare, and the compiler puts in them the global variables that gain
  most, as if each had been declared `__directpage`. It takes a variable
  that only this program uses and that is only ever read or written whole:
  an integer or a pointer. Zero-initialised and value-initialised variables
  alike. `-mreserve-dp=M` keeps M of the
  bytes back. The usage guide's new section on the direct page has the
  details.
* **A `__directpage` array no longer compiles to a trap.** In 1.1.0 and
  before, a function that reached such an array both at an index computed
  at run time and at a constant one (`da[i] = y; da[3] = da[2] + y;`) was
  compiled with an `swi3` where a register copy should have been, and said
  nothing. It is now compiled correctly. A copy between registers that
  nothing can perform now stops the compiler instead of assembling.
* **An access at a constant offset from a variable names its address.**
  The second word of a 32-bit variable, or a field of a structure, was
  reached by loading the variable's address into an index register and
  indexing from it (`ldx #v ; ldd 2,x`). It is now `ldd v+2`, when the
  function forms no more than two such addresses from the variable; with
  more, the shared register is still the shorter code. In the direct page
  it is always `ldd <v+2`, where before the address was built at run time:
  incrementing a 32-bit `__directpage` variable on the 6809 was about 35
  instructions and is now 16.
* What the flag did in 1.1.0's candidates, before it was refused, is gone:
  the compiler no longer moves a function's stack slots into the direct
  page, which overwrote the caller's stack, nor takes over the direct-page
  registers an interrupt handler saves. Fixed storage for the locals of a
  function that cannot be re-entered remains the static stack's work.

### Shared native OS-9 calls

* OS-9 native `_os_*` and `n9_*` calls are built from pinned nitros9-c-libs
  assembly and no longer set errno. Handle their returned OS-9 error code.
  Standalone `_read`/`_write` still set raw OS-9 errno values; picolibc's
  POSIX adapters map to POSIX errno. Rebuild callers that assumed native
  calls updated errno.
* Building the OS-9 runtime now requires Python 3 and lwasm. CI, Linux/macOS
  releases and Windows use the same checksum-verified LWTOOLS 4.24 installer.
  CMake fetches the pinned library at configure time; an existing checkout
  supplied with `NITROS9_C_LIBS_SOURCE_DIR` permits offline configuration.
  Bundles record the requested revision and source-manifest hash in VERSION.
* `_os_read`, `_os_readln`, `_os_write` and `_os_writeln` check their
  arguments before calling the kernel. A NULL count, a count outside 0 to
  32767, or a NULL buffer with a non-zero count returns `E$BPAddr` (210) and
  does no I/O. A count of zero returns success without calling the kernel,
  so it no longer reports a bad path number. `_os_syscall` and `_os9_sleep`
  refuse a NULL pointer the same way.

### OS-9 heap

* An OS-9 program's heap is the static pool and the pages `F$Mem` grants,
  not one or the other. The pool is used first; the pages come next and
  grow as before, and a request that does not fit in one region goes to
  the other, so neither is wasted. At Level 1, where the kernel often
  grants only a few pages, a program used to run on the 1 KB pool alone
  and hand the pages back; it now has both.
* The start-up code keeps any page the kernel grants, and when it grants
  none, asks again when the heap needs more.
* `__os9_grow` is gone; the runtime's `sbrk` entry point is `__os9_sbrk`.
  A picolibc from before this change does not link with this runtime:
  build the two together.

### OS-9 time functions

* An OS-9 program that called `clock()` did not link (`undefined symbol:
  times`), nor one that called `clock_gettime`, `clock_getres`,
  `clock_settime`, `clock_nanosleep` or `nanosleep`: picolibc's OS-9 layer
  had `gettimeofday` and nothing else. It has them now. The one clock is
  the time of day in whole seconds (`CLOCK_REALTIME`, `F$Time` and
  `F$STime`); a wait gives up the processor a tick at a time until that
  clock reaches the second wanted, so it is never short and up to a second
  long. OS-9 keeps no processor time for a process, so `times` fails with
  `ENOSYS` and `clock()` returns -1, as C says it should.

### A fast C library beside the small one

* Every C library in the bundle is there twice: built for the smallest code
  (`-Oz`), as before, and built with `-Os`. On the 6809 the `-Os` library
  takes 5.6% fewer cycles over the library's own tests and is 4.3% larger.
* The link's `-O` option chooses. With none, with `-O0` or with `-Oz` a
  program gets the small library, as it always has. With any other `-O` it
  gets the `-Os` one. **A program linked with `-O1`, `-O2`, `-O3`, `-Os` or
  `-Og` is therefore a little larger than the same link made with 1.1.0**;
  put `-Oz` last on the link to have the small library with objects
  compiled any way you like.
* This is one more thing a `multilib.yaml` rule can match on: clang names
  the library build a link wants as `-Os` or `-Oz`. A sysroot whose rules
  name neither works as before.

### C library on bare metal

* `access`, `getcwd`, `ftruncate`, `rename`, `mkdir`, `rmdir`, `statvfs`,
  `fstatvfs`, `opendir`, `readdir`, `closedir`, `getrlimit` and `setrlimit`
  now link in a bare-metal program. There is no operating system behind
  them, so each fails with `ENOSYS`, as `open` does there; a program that
  called one used to stop at the link with an undefined symbol.

## 1.1.0

llvm-mc6809 1.1.0.  The compiler and C library are those of 1.1.0-rc3; the
bundle now also carries the licences.  Against 1.0, the code is faster and
smaller, a good deal of wrong code is fixed, interrupt handlers can be
written in C, a debugger can follow the stack through any code in the
toolchain, OS-9 programs use OS-9's own newline, and there is an
experimental Windows bundle.  LLVM and picolibc are updated to their
current upstream versions.  The candidates' sections below give each change
in full.

**Upgrading from 1.0**: rebuild everything.  Most programs need no change,
but four things behave differently:

* `malloc` and `realloc` no longer clear the memory they return, which C
  does not ask of them; `calloc` still does.  A program that read memory
  from `malloc` without writing it first, and relied on it being zero, now
  sees whatever was there.
* For the OS-9 target, `'\n'` is a carriage return ($0D), as in OS-9's own
  C compilers, and the C library writes text lines with `I$WritLn`.  Code
  that wanted a real line feed should say `'\l'`, and a `switch` with both
  `'\n'` and `'\r'` as `case` labels no longer compiles, since they are now
  the same value.  `-fno-os9-newline` keeps the old meaning.
* `-mlibc=float` for DECB is an error: there is no floating-point library
  for DECB, and the flag used to link the integer one without saying so.
* `-mlto-dp` and `-mreserve-dp` are refused until direct-page allocation is
  finished, since they could make a program overwrite its caller's stack.

### Faster and smaller

Measured like for like against 1.0, on the test programs whose own sources
are unchanged since 1.0 (82 to 86 at each level, counting those that pass in
both, and 90 to 96 on OS-9), each built by both releases and run on USim,
the 6309 included.  The C library's own changes are part of what is
measured.

| Speed | Cycles in all | A typical program |
|---|---|---|
| 6809, `-O0` to `-Oz` (20 levels) | 12-20% fewer | 16-24% fewer |
| 6309, `-O2`, `-Og` and `-Os` (8 levels) | 8-13% fewer | 15-22% fewer |

| Program size | Code in all | A typical program |
|---|---|---|
| 6809, `-O0` to `-Oz` | 14-21% smaller | 15-24% smaller |
| 6309, `-O2`, `-Og` and `-Os` | 6-9% smaller | 7-13% smaller |
| OS-9 modules (6809) | 8% smaller | 7-8% smaller |

The 6309 levels include those with link-time optimisation and with the
floating-point library, as the 6809 ones do.  "A typical program" is the
geometric mean of each program's change, which a few long-running tests do
not dominate.  At every level at most three of those programs are slower,
and at `-O0`, `-Os` and `-Oz` on the 6809 none is.  The one that is slower
at most levels is the test of the MC6839 floating-point calls, by 1-3% on
the 6809 and 4-8% on the 6309: those calls now find the ROM at run time, so
they work wherever the program is loaded.  The others are slower by less
than 3%, and only on the 6309.  No program is bigger except the two
smallest OS-9 ones, which print a line and stop, by 188 bytes (4%), and
that same floating-point test on the 6309 with link-time optimisation, by
0.5%.

The C library itself, function for function (the functions both releases
have), is 15-23% smaller on the 6809 and 6-15% on the 6309, the least on
OS-9, whose library now does more.  The update to picolibc also adds
functions, mostly C23 maths and `<stdbit.h>`, which cost nothing unless a
program calls them.

The changes behind it are listed under 1.1.0-rc1: values in the
direct-page registers saved only where they are needed, fewer redundant
loads and stores, better use of the 6309's instructions, `memset` a word at
a time or by `TFM`, overflow checks by multiplying instead of dividing, and
less floating-point support carried by a program that uses little of it.

### New

* **Interrupt handlers in C**: `__attribute__((interrupt))` and
  `interrupt("firq")` on bare metal, for every vector.  See "Interrupt
  handlers" in MC6809-Toolchain-Usage.md.
* **Call-frame information everywhere**: compiled code at every
  optimisation level, every hand-written routine in the C library, the
  runtime and the start-up code, and interrupt handlers' entry frames, so a
  debugger attached through a simulator's remote stub shows the true chain
  of callers from any instruction.  Every bundle is checked for it before it
  is packaged.
* **A Windows bundle** for x86_64, experimental: see Known issues.
* **The licences in every bundle**: those of LLVM, clang, lld and
  compiler-rt (Apache 2.0 with LLVM exceptions) and of picolibc, in
  `share/doc/mc6809/licenses/`.
* **The 6309 runtime library** on OS-9 and DECB with `-mcpu=hd6309`, where
  1.0 linked the 6809 one.
* **picolibc's current version**, with among other things `quick_exit`,
  `call_once`, `free_sized`, C23's `%b` in `printf` and `scanf`, and a
  reworked `malloc`; and `-Wl,--defsym=__heap_size_min=N`, which fails the
  link rather than the program when the heap would be too small.
* **The assembler** accepts Motorola's `,pcr`, and `llvm-objdump` names a
  backward branch's target after the symbol it is in and prints PC-relative
  offsets signed.

### Wrong code fixed

* Floating point: the two infinities treated as one, comparisons with NaN
  that were true, a `double` below `FLT_MIN` converted to NaN, and `printf`
  rounding a `float` up early just below a power of ten.
* On the 6309: several miscompiles, among them a failed OS-9 system call
  that could look successful, which broke `fopen` for writing, `statvfs`,
  `rmdir` and signal delivery.
* A reload removed, or a value reused, across a store that wrote the same
  memory; a library call made while another call's arguments were being
  placed overwriting them; `alignas` on a local ignored; a stale carry at
  `-O0`.
* The linker: a word holding a distance to a symbol in another section
  (`.word target - .`, and every `.eh_frame` entry) linked as an address;
  and an OS-9 module linked with `-g` left pointers in its data as raw
  addresses, which in the C library could lose everything written to
  `stderr`.
* The C library: `freopen` on a `funopen` stream, and a heap smaller than
  the program declared on a Level 1 OS-9 system.
* Crashes on `__builtin_trap`, `-ftrapv`, C23 `fminimum`/`fmaximum` and an
  inline-assembly memory operand; link failures for float-to-unsigned
  conversions, `__builtin_popcount` on a `long`, `fesetexcept` and
  `-mcpu=6809`; the assembler silently dropping a register-pair instruction
  with an unknown register.

### How it is tested

The compiler and C library were run, before rc3 was cut, at every level the
bench covers: 20 on the 6809 and 8 on the 6309 under USim, and three OS-9
builds on NitrOS-9 Level 1 and Level 2, with no failure and no time-out; and
the compiler's own 426 tests passed.  Each Linux and macOS bundle passes all
48 cases of its acceptance check that a runner can run, unpacked from its
own archive somewhere it was never built; the Windows bundle is checked to
compile and link every case, and the compiler's own tests run on every host.

### Known issues

* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file. Names made of letters, digits, `_` and `.` are
  safe on every version. This is fixed on NitrOS-9's `main` branch, after
  v3.3.0, though not yet in a release.
* On NitrOS-9 up to v3.3.0, a file open twice can hide what one path wrote
  from the other. On Level 1 the second path sees only what has reached the
  disk, and the file's size as it was when that path opened, and `fflush`
  does not change this; on Level 2 the same happens after a write of a whole
  sector. This too is fixed on NitrOS-9's `main` branch: a system built from
  it shows every path of a file what the others wrote, on both levels.
* NitrOS-9 Level 2 built from its `main` branch between 23 and 27 November
  2026 hangs just after it starts: a program that chains to a smaller one,
  as the start-up program does to the shell, fails.  Build from `main` as it
  is now, which has the fix.
* The Windows bundle has had much less testing than the others; treat it as
  experimental. Programs built on Windows have to be run somewhere else: on a
  simulator on another host, or on real hardware.
* There is no debugger in the bundle yet.

## 1.1.0-rc3

The third candidate for llvm-mc6809 1.1.0.  On OS-9, `'\n'` is now a
carriage return, the platform's line separator, and the C library writes
text lines the way OS-9 expects; the linker no longer corrupts pointers in
an OS-9 module built with debug information; and `-mlto-dp`, which could
miscompile, is refused until it is finished.  The driver also finds the
right library however the processor is spelled, DECB refuses a
floating-point library it does not have, and the documentation, the
bundle's own README included, has been checked against the code.  Apart
from the OS-9 newline, the code the compiler generates is unchanged from
rc2: every program the bench runs on bare metal takes exactly as many
cycles as it did.

**Upgrading from rc2**: rebuild OS-9 programs.  Their `'\n'` is now a
carriage return, so code that wanted a real line feed should say `'\l'`,
and code that compared a character with both `'\n'` and `'\r'` now tests
the same value twice: a `switch` with both as `case` labels no longer
compiles.  Rebuilding also relinks any OS-9 module that was linked with
debug information (`-g`), which the linker fix below needs.  Otherwise
nothing changes in how a program is built, unless it was built for DECB
with `-mlibc=float`.  That never gave a floating-point C library; it now
says so and stops, so drop the flag.  The same goes for `-mlto-dp` and
`-mreserve-dp`, which are now refused: see below.

### Changed behaviour

* For the OS-9 target, `'\n'` is a carriage return ($0D) in character and
  string literals of every width, as in OS-9's own C compilers: SCF ends a
  line on CR, `I$ReadLn` and `I$WritLn` work in CR-terminated records, and
  text files hold CR.  `'\r'` is a carriage return too, and the new
  `'\l'` names a line feed ($0A).  The C library is built the same way, so
  its lines end in CR with no translation.  `-fno-os9-newline` keeps `'\n'`
  a line feed; `-fos9-newline` asks for the OS-9 newline on another
  target.  An `asm` string keeps its line feeds, since it is assembler
  source.
* `-mlto-dp` and `-mreserve-dp`, which gave a link-time-optimised program
  bytes of the direct page for the compiler to use, are refused with an
  error.  Given those bytes, the compiler could move a function's stack
  slots into the direct page but go on addressing them on the stack, past
  the function's own frame, so the program silently overwrote its caller's
  stack (or, in an interrupt handler, the interrupted code's).  It could
  also link the same input into different programs from one run to the
  next.  They will come back once the direct-page allocation is finished.
* On OS-9 the C library writes a text stream with `I$WritLn`, so an SCF
  device applies its path's own settings, such as the line feed it adds
  after each carriage return, and a file on disk gets every byte as written.
  A stream opened with `b` in its mode, a stream with its own write
  function, and `write` itself still use `I$Write`.  Nothing in the library
  translates CR or LF.
* For the OS-9 target the compiler's rewrites of `printf` into `puts` and
  of `puts("")` into `putchar` follow the C library's newline, a carriage
  return, so they keep doing what the call would have done.

### Fixed

* An OS-9 module linked with debug information could hold wrong pointers in
  its initialised data.  The linker makes each such pointer relative to the
  data area or the module, so that the start-up code can rebase it, but a
  debug section could hide the word, which was then left as a raw address;
  the program saw a pointer to the wrong place, with no error.  Whether a
  word was hit depended only on the link's layout.  In the C library this
  silently lost everything written to `stderr` in some programs, and a
  function pointer could as well have jumped into nothing.  Every such
  pointer is now converted, and one the linker cannot place is an error.
  Bare-metal and DECB programs were not affected.
* `freopen` on a stream made with `funopen` passed the stream's cookie to
  `close` as though it were a file descriptor, instead of calling the
  stream's own close function, and left the stream marked as a cookie
  stream once it had been reopened on a file.  Every target was affected.
* `-mcpu=6809` found no library: it is accepted as the 6809, but the name
  went to the library rules as written, matched none of them, and the link
  failed.  Every spelling of each processor now chooses the same library.
* `-mlibc=float` for DECB quietly linked the integer C library, whose
  `printf` prints nothing for `%f`; there is no floating-point library for
  DECB.  It is now an error that says so.
* The bundle's README now shows the bare-metal example with
  `-mcrt0=semihost`, without which a program never ends on a simulator, and
  says what an OS-9 run needs and that nothing in a Windows bundle runs a
  program.  These release notes now ship in the bundle, beside the guides.

### Documentation

The guides were audited against the code and corrected throughout.  Among
what was wrong: the OS-9 guide said the heap could not grow and gave the
stack as 512 bytes (it grows, and the stack is 2 KB); the build guide
described the Windows bundle as a `.zip` that had never been tried; the
third-party note said an integer-only C library keeps the MC6839 ROM out of a
program, which only doing no floating-point arithmetic does.  The usage guide
now covers running an OS-9 module, the bare-metal memory map, debugging,
Windows, and the supported optimisation levels.

### How it is tested

As for rc2, with one change: each Linux and macOS bundle must now pass all 48
cases of its acceptance check that a runner can run, where before 39 were
enough.

Before this candidate was cut, the compiler and C library were run at every
level the bench covers, 20 on the 6809 and 8 on the 6309 under USim and the
three OS-9 builds on NitrOS-9 Level 1 and Level 2, with no failure and no
time-out, and the compiler's own 426 tests passed.  Every test that passed
in rc2's run passed again, two new tests of OS-9 text output passed at each
OS-9 level, and no bare-metal program's cycle count changed.

### Against 1.0, like for like

Measured on the rc2 compiler and C library, against 1.0's, on the test
programs whose own sources are unchanged since 1.0 (82 to 86 at each level,
counting those that pass in both).  rc3 gives exactly the same cycle counts,
so these figures hold for it. The C library's own changes are part of
what is measured. Both are measured on USim, the 6309 included.

| | Cycles in all | A typical program |
|---|---|---|
| 6809, `-O0` to `-Oz` | 12-20% fewer | 16-24% fewer |
| 6309, `-O2`, `-Og` and `-Os` (the 6309 levels the bench runs) | 8-13% fewer | 15-22% fewer |

"A typical program" is the geometric mean of each program's change, which a
few long-running tests do not dominate.

At every level at most three of those programs are slower, and at `-O0`,
`-Os` and `-Oz` on the 6809 none is. The one that is slower at most levels
is the test of the MC6839 floating-point calls, by 1-3% on the 6809 and 4-8%
on the 6309: those calls now find the ROM at run time, so they work wherever
the program is loaded. The others are slower by less than 3%, and only on
the 6309.

### Known issues

* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file. Names made of letters, digits, `_` and `.` are
  safe on every version. This is fixed on NitrOS-9's `main` branch, after
  v3.3.0, though not yet in a release.
* On NitrOS-9 up to v3.3.0, a file open twice can hide what one path wrote
  from the other. On Level 1 the second path sees only what has reached the
  disk, and the file's size as it was when that path opened, and `fflush`
  does not change this; on Level 2 the same happens after a write of a whole
  sector. This too is fixed on NitrOS-9's `main` branch: a system built from
  it shows every path of a file what the others wrote, on both levels.
* NitrOS-9 Level 2 built from its `main` branch between 23 and 27 November
  2026 hangs just after it starts: a program that chains to a smaller one,
  as the start-up program does to the shell, fails.  Build from `main` as it
  is now, which has the fix.
* The Windows bundle has had much less testing than the others; treat it as
  experimental. Programs built on Windows have to be run somewhere else: on a
  simulator on another host, or on real hardware.
* There is no debugger in the bundle yet.

## 1.1.0-rc2

The second candidate for llvm-mc6809 1.1.0: a debugger can now follow the
stack through any code in the toolchain, and there is a Windows bundle.
The code the compiler generates is unchanged from rc1.

### Debugging

A debugger attached to a program (lldb or gdb, through a simulator's remote
stub) unwinds the stack by the call-frame information (CFI) the compiler and
assembler write. That information is now right everywhere, so a backtrace
shows the true chain of callers from any instruction:

* in compiled code at every optimisation level, with or without a frame
  pointer, including while a function pushes arguments or temporaries;
* in every hand-written routine in the C library, the compiler's runtime and
  the start-up code, which had none before;
* in interrupt handlers, which describe the frame the processor stacked on
  entry (12 bytes for an IRQ, NMI or SWI; 14 on a 6309 in native mode; 3 for
  a FIRQ), so a backtrace continues into the code that was interrupted;
* across saved registers: the CFI names the program counter as the return
  address and says where each preserved register was pushed, so a debugger
  shows a caller's own values, not the callee's.

The program's entry point is marked as the outermost frame, so a backtrace
ends there cleanly. Every bundle is checked for all of this before it is
packaged: a tool follows every path through every routine in its libraries
and start-up objects, and refuses a bundle whose CFI is wrong anywhere.

lldb itself is not yet part of the bundle.

### Windows

There is now a bundle for Windows on x86_64 as well as for Linux and macOS.
It holds the same compiler, tools and libraries.

**The Windows bundle has had much less testing than the Linux and macOS
ones; treat it as experimental.** Those are built from the same sources the
full benchmark suite runs against, thousands of programs run to completion
at 31 combinations of optimisation level, processor, library and target,
and their bundles run every test program on a simulator before release. On
Windows no program is run at all, since there is no simulator for Windows
yet: the compiler's own tests are run, and every test program is compiled
and linked, but nothing checks that what it builds works. It has been
through two complete runs of its checks, both shortly before this release.

A release does not wait for it, so if the Windows bundle fails its checks,
the release is published without it.

### Fixed

* A data word holding a distance to a symbol in another section, such as
  `.word target - .`, was linked as the target's address instead of the
  distance. This also made every `.eh_frame` entry (written with
  `-funwind-tables`) name the wrong code.
* The CoCo (DECB) start-up code saved and restored BASIC's stack through
  absolute addresses; it is now position-independent, like the code the
  compiler generates.

### Assembler and tools

* The assembler accepts Motorola's `,pcr` spelling of PC-relative indexing,
  as well as `,pc`. With `,pcr` the operand is the address to reach, as in
  Motorola's assembler, rather than the offset.
* `llvm-objdump` names a backward branch's target after the symbol it is in,
  and prints signed PC-relative offsets as signed.
* The assembler rejects an unknown register name in a CFI directive instead of
  writing a wrong register number.

### How it is tested

As for rc1. In addition, the compiler's own tests that need no simulator now
run on every host a bundle is built for, Windows included, and each bundle's
CFI is checked as above.

### Known issues

* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file. Names made of letters, digits, `_` and `.` are
  safe on every version.
* On NitrOS-9 up to v3.3.0, a file open twice can hide what one path wrote
  from the other. On Level 1 the second path sees only what has reached the
  disk, and the file's size as it was when that path opened, and `fflush`
  does not change this; on Level 2 the same happens after a write of a whole
  sector. NitrOS-9's file manager is fixed on its `main` branch, after
  v3.3.0, and a system built from that behaves as POSIX expects on both
  levels.
* Programs built on Windows have to be run somewhere else: on a simulator on
  another host, or on real hardware.

## 1.1.0-rc1

The first candidate for llvm-mc6809 1.1.0: faster and smaller code, a good
deal of wrong code fixed, interrupt handlers, and the 6309 under OS-9 tested
as thoroughly as the 6809. LLVM and picolibc are updated to their current
upstream versions.

### Smaller and faster

Against 1.0, the C library for the 6809 at `-Os` is 25% smaller (141,195
bytes of code, from 188,946). On the test programs whose sources are
unchanged since 1.0, code takes 12-20% fewer cycles in all on the 6809 and
8-14% fewer on the 6309, at every optimisation level; a typical program is
16-24% faster on the 6809 and 15-22% on the 6309.

* Values kept in the direct-page registers are no longer saved and restored
  around every use that borrows an accumulator: a register is saved only
  where its value is read again, and two such uses in a row share one save.
* Fewer redundant loads and stores of the same memory, by one set of rules
  shared by the passes that remove them.
* `clr` in place of loading zero, and on the 6309 `aim`, `oim` and `eim`
  in place of loading, changing and storing a byte; `inc` and `dec` on
  memory on both processors.
* An 8-bit by 8-bit multiply uses `MUL`; epilogues end in `puls ...,pc`;
  `strcmp` works a byte at a time.
* A call's register arguments are computed after its stack arguments are
  stored, so the two no longer compete for the accumulators, and `memset`,
  `memcpy` and `memmove` are no longer made to keep a copy of the
  destination they hand back.
* `memset` stores a word at a time on the 6809 and uses `TFM` on the 6309.
* `__builtin_mul_overflow`, and with it `calloc`, `fread` and `fwrite`,
  checks for overflow with multiplies instead of a division: on the 6809
  about 800 cycles less a check at 16 bits and 3,600 at 32 (440 and 2,700
  on the 6309), in less code.
* A program that uses floating point carries only the parts of the
  floating-point support it calls, 240-664 bytes less than before.
* On OS-9 and in Disk BASIC programs, `-mcpu=hd6309` now links the 6309
  build of the compiler's runtime library (multiply, divide and block moves
  in single instructions); it was the 6809 one.

### Changed behaviour

* `malloc` and `realloc` no longer clear the memory they return, which C
  does not ask of them; `calloc` still does. Allocating is much faster as a
  result, but a program that read memory from `malloc` without writing it
  first, and relied on it being zero, now sees whatever was there.

### Wrong code fixed

* Floating point: `+inf` and `-inf` were treated as one unsigned infinity,
  so `sqrt(INFINITY)` gave NaN and `-INFINITY == INFINITY` was true;
  `x > NaN` and `x >= NaN` were true; a `double` converted to `float` below
  `FLT_MIN` became NaN; and `printf` could round a `float` up one digit
  early just below a power of ten (`%.7f` of 0.9999999f gave 1.0000000).
* `alignas` on a local variable was ignored.
* A library call made while another call's arguments were being placed --
  a 64-bit conversion, say -- could overwrite those arguments.
* On the 6309: sign-extending the low part of a loaded `long` read its high
  bytes; negating a value in E, F or W also added the DP register, which is
  not zero in an OS-9 program; and a failed OS-9 system call could look
  successful, so `fopen` for writing or appending, `statvfs`, `rmdir` and
  signal delivery all went wrong; and a carry or overflow flag kept as a
  value could be lost when it was given the E or F register.
* At `-O0`, a branch on the borrow of a subtraction whose result was unused
  tested a stale carry.
* A reload could be removed, or a value reused, across a store that wrote
  the same memory: a store through another pointer that may alias it, a
  store that overlapped it only in part, a 6309 `stq` or `sts`, or an
  access whose offset is a symbol (`tbl,x`) taken for one at offset 0.
* On a Level 1 OS-9 system, a program could get a heap smaller than the one
  it declared, depending only on where it was loaded.

### Compiler and assembler errors fixed

* The compiler no longer crashes on `__builtin_trap`, `-ftrapv` (both now
  call `abort()`), C23 `fminimum`, `fmaximum` and their `_num` forms, or an
  inline-assembly memory operand it has to find a register for.
* Programs using conversions from floating point to unsigned integers,
  `__builtin_popcount` on a `long`, or `fesetexcept` now link.
* The assembler reported nothing for a register-pair instruction (`tfr`,
  `exg`, `tfm`, `adcr` and the like) naming a register it did not know, and
  left the instruction out; it now reports an error. It accepts the 6309's
  zero register, written `0`.

### Interrupt handlers

On bare metal, `__attribute__((interrupt))` makes a function an interrupt
handler: it returns with `rti` and preserves everything the interrupted code
may be using, so it can interrupt any compiled code and call any compiled
function. `interrupt("firq")` makes a fast-interrupt handler, which saves the
registers it uses itself. The start-up code holds the vector table,
`$FFF0`-`$FFFF`; a program installs a handler by defining the function of the
vector's name (`__irq_handler`, `__firq_handler`, `__nmi_handler` and so on).
See "Interrupt handlers" in MC6809-Toolchain-Usage.md.

### C library

* picolibc is updated to its current version, which adds among other things
  `quick_exit`, `call_once`, `free_sized`, `free_aligned_sized` and
  `memalignment`, and a reworked `malloc`.
* `printf` and `scanf` take `%b` for binary, as C23 has it. The formatting
  code is a little larger and slower for it, in programs that use them.
* A program can declare the least heap it needs (`-Wl,--defsym=__heap_size_min=N`);
  if the heap it gets is smaller, the link fails rather than the program.

### How it is tested

As for 1.0, with the 6309 under OS-9 added: about 380 compiler tests, and
the test programs at 31 combinations of optimisation level, processor,
library and target, three of them on NitrOS-9 (Level 1 and Level 2 on the
6809, Level 2 on the 6309). Every test now runs on USim, 6309 included;
MAME remains available for the 6309.

### Known issues

* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file. Names made of letters, digits, `_` and `.` are
  safe on every version.
* On NitrOS-9 Level 1, a file open twice does not show what one path wrote
  to the other: the second path sees only what has reached the disk, and the
  file's size as it was when that path opened. `fflush` does not change
  this. Level 1's file manager keeps no common view of a file's open paths;
  Level 2's does, and behaves as POSIX expects.
* There is no Windows bundle.

## 1.0

llvm-mc6809 1.0, the first release of a C compiler for the Motorola 6809 and
the Hitachi 6309 built on LLVM and clang.  The compiler and C library are
those of 1.0-rc3.

### A toolchain in one archive

Unpack it anywhere and compile: there is no linker script to write, no include
path and no cross file.  Bundles are built for Linux (x86-64 and arm64) and
macOS (Apple silicon), and can be moved or renamed after unpacking.

```sh
mc6809-clang hello.c -o hello.elf          # bare metal
mc6809-os9-clang hello.c -o hello          # an OS-9 / NitrOS-9 module
mc6809-decb-clang hello.c -o HELLO.BIN     # a CoCo LOADM binary
mc6809-run hello.elf                       # run it on a simulator
```

`mc6809-run` picks a simulator to suit what was built.  The simulators, USim
and MAME, are installed separately.

### Three targets

* **Bare metal**: ELF programs, position-independent by default, or at a
  fixed address with `-fno-pie` for a ROM.
* **OS-9**: program modules, run on NitrOS-9 Level 1 and Level 2, with
  `argc`/`argv`, a heap, and files and directories through the operating
  system.
* **Disk Extended Color BASIC**: `LOADM` binaries for the Color Computer.

### Both processors

`-mcpu=hd6309` generates code for the 6309's extra registers and
instructions, such as its W and Q registers and its block moves.  Each target
has a 6309 C library as well as a 6809 one, and a bare-metal 6309 program
starts the processor in native mode.

### A C library, and floating point

* **picolibc**, built for each target and processor.  The default library is
  integer-only, which is smaller and faster.  On bare metal and OS-9,
  `-mlibc=float` selects one that can format floating point and do maths.
* **IEEE 754 floating point**, single and double precision, from Motorola's
  MC6839 floating-point ROM, written in 1980 and since placed in the public
  domain.  It is linked into the program, or loaded as the `FPO9` module on
  OS-9.
* **C++** without a standard library: the C library under its C++ names, and
  `new` and `delete`.  Exceptions and RTTI are off.

### How it is tested

Every change is measured on about 280 test programs, each built at 30
combinations of optimisation level, processor, library and target, plus about
320 compiler tests.  The programs run on simulators of each machine, and on
NitrOS-9 itself booted in a simulator.  Each bundle in this release was
checked again after unpacking, somewhere it was never built.

### Known issues

* The last update of LLVM cost a little speed: code takes about 1% more cycles
  on the 6809 and 2-4% more on the 6309 than before it.
* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file.  NitrOS-9's development branch now reports the
  error, but still ends a name at a character the shell uses, such as `#`,
  `;` or `|`.  Names made of letters, digits, `_` and `.` are safe on every
  version.
* There is no Windows bundle.

## 1.0-rc3

The third candidate for llvm-mc6809 1.0, the first release of a C compiler
for the Motorola 6809 and the Hitachi 6309 built on LLVM and clang.

### A toolchain in one archive

Unpack it anywhere and compile: there is no linker script to write, no include
path and no cross file.  Bundles are built for Linux (x86-64 and arm64) and
macOS (Apple silicon), and can be moved or renamed after unpacking.

```sh
mc6809-clang hello.c -o hello.elf          # bare metal
mc6809-os9-clang hello.c -o hello          # an OS-9 / NitrOS-9 module
mc6809-decb-clang hello.c -o HELLO.BIN     # a CoCo LOADM binary
mc6809-run hello.elf                       # run it on a simulator
```

`mc6809-run` picks a simulator to suit what was built.  The simulators, USim
and MAME, are installed separately.

### Three targets

* **Bare metal**: ELF programs, position-independent by default, or at a
  fixed address with `-fno-pie` for a ROM.
* **OS-9**: program modules, run on NitrOS-9 Level 1 and Level 2, with
  `argc`/`argv`, a heap, and files and directories through the operating
  system.
* **Disk Extended Color BASIC**: `LOADM` binaries for the Color Computer.

### Both processors

`-mcpu=hd6309` generates code for the 6309's extra registers and
instructions, such as its W and Q registers and its block moves.  Each target
has a 6309 C library as well as a 6809 one, and a bare-metal 6309 program
starts the processor in native mode.

### A C library, and floating point

* **picolibc**, built for each target and processor.  The default library is
  integer-only, which is smaller and faster.  On bare metal and OS-9,
  `-mlibc=float` selects one that can format floating point and do maths.
* **IEEE 754 floating point**, single and double precision, from Motorola's
  MC6839 floating-point ROM, written in 1980 and since placed in the public
  domain.  It is linked into the program, or loaded as the `FPO9` module on
  OS-9.
* **C++** without a standard library: the C library under its C++ names, and
  `new` and `delete`.  Exceptions and RTTI are off.

### How it is tested

Every change is measured on about 280 test programs, each built at 30
combinations of optimisation level, processor, library and target, plus about
320 compiler tests.  The programs run on simulators of each machine, and on
NitrOS-9 itself booted in a simulator.  Each bundle in this release was
checked again after unpacking, somewhere it was never built.

### Since rc2

* Built on upstream LLVM as of late October 2026, by way of llvm-mos.  That
  exposed about ten ways to stop the compiler or the link, and one start-up
  crash, all fixed.
* Bare-metal 6309 programs start in native mode.  Define
  `PICOLIBC_MC6809_EMULATION_MODE` to keep emulation mode.
* An OS-9 module named from its output file keeps only the characters every
  NitrOS-9 version accepts, so `-o my-prog` makes a module called `myprog`.

### Known issues

* Code takes more cycles than it did before the LLVM update: about 1% on the
  6809 and 2-4% on the 6309.
* NitrOS-9 up to its current release, v3.3.0, cuts a file name short at the
  first character it does not accept, without an error, so a program can open
  or delete the wrong file.  NitrOS-9's development branch now reports the
  error, but still ends a name at a character the shell uses, such as `#`,
  `;` or `|`.  Names made of letters, digits, `_` and `.` are safe on every
  version.
* There is no Windows bundle.
