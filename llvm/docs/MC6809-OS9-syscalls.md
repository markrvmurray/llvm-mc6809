# OS-9 system calls: what a program can reach from C

Every system call NitrOS-9 defines, with a box per level.  The point of the
table is to be filled in as the work happens, so it lists everything rather
than only what looked useful at the time.

| mark | meaning |
|------|---------|
| `[x]` | wrapped **and exercised** by a test that would fail if it broke |
| `[ ]` | not done, or wrapped but never exercised (the note says which) |
| ✗ | not available at that level, or not a call a program can make |

**On the Level 1 column**: the native entries are level-agnostic -- an
unticked L1 box beside a ticked L2 one means "never run there", not "not
written".  What is ticked there comes from two suites: the runtime cases
(25, green, three of them pinned to Level 1 -- argv[0] is only really tested
where the data area does not start at zero, the directory calls are worth
running in the address space everything shares, and so is growing the heap),
which cover start-up, the module calls and the console; and the picolibc
suite, which runs at Level 1 too (`NITROS9_LEVEL=1`) and reaches 183 OK of
224 there in the 1.1.0 bench.  What is still unticked either was not
reached by a passing Level 1 test, or belongs to a test that does not fit:
of those 224, 19 do not link, 3 are too big for the one 64K space Level 1
shares with the system, and 17 skip by picolibc's own choice.

Native entries below are selected from nitros9-c-libs assembly, not inline
implementations in compiler-rt. `os9.h` exposes the runtime subset and includes
`os9raw.h` for `n9_*`; additional `_os_*` declarations live in the shared
library's compatibility `os.h`. A symbol's presence does not establish kernel
coverage. Existing checkmarks retain their recorded toolchain test scope.

Codes are the byte after `SWI2`.  The source of truth for names and numbers
is `defs/os9.d` in the NitrOS-9 tree.

## Process, memory and time

| Code | Call | What it is | L1 | L2 | Notes |
|------|------|-----------|:--:|:--:|-------|
| $00 | F$Link | link to a module already in memory | [x] | [x] | `n9_link` / `__os9_link`; `__os9_link`; verified with the module already in memory -- on a fresh boot this fails and F$Load does the work |
| $01 | F$Load | load a module from a file and link it | [x] | [x] | `n9_load` / `__os9_load`; `__os9_load` |
| $02 | F$UnLink | drop a link to a module | [x] | [x] | `n9_unlink` / `__os9_unlink`; `__os9_unlink`; `_exit` gives back FPO9, checked with `mdir` at both levels |
| $03 | F$Fork | start a new process | [ ] | [ ] | `_os_fork`; wanted for `system()`, `popen()` |
| $04 | F$Wait | wait for a child to die | [ ] | [ ] | `_os_wait`; with F$Fork |
| $05 | F$Chain | replace this process with another module | [ ] | [ ] | `_os_chain`; the shape of `execve()` |
| $06 | F$Exit | terminate, with a status | [x] | [x] | `n9_exit`; `_exit` adds runtime cleanup; `_exit` |
| $07 | F$Mem | change the data area size | [x] | [x] | `n9_mem` / `_os_mem`; the heap claim at start-up, and `sbrk` growing it (`heap-grow` cases) |
| $08 | F$Send | send a signal to a process | [ ] | [ ] | `_os_send`; half of `kill()` |
| $09 | F$Icpt | install a signal handler | [ ] | [ ] | `n9_icpt`; half of `signal()` |
| $0A | F$Sleep | suspend for a time | [ ] | [ ] | `n9_sleep` / `_os_sleep`; native entry; prior toolchain table had no dedicated runtime case; `clock_nanosleep()` and `nanosleep()` call it, and wait correctly even if it returns at once, so no box |
| $0B | F$SSpd | suspend a process | [ ] | [ ] | no dedicated native entry |
| $0C | F$ID | this process's ID, user number and priority | [ ] | [x] | `n9_id` / `_os_id`; `getpid()` |
| $0D | F$SPrior | set a process's priority | [ ] | [ ] | `_os_setpr`;  |
| $0E | F$SSWI | set a software-interrupt vector | [ ] | [ ] | no dedicated native entry |
| $0F | F$PErr | print an error message | [ ] | [ ] | `n9_prerr`; the kernel's `perror()` |
| $10 | F$PrsNam | parse a path name | [ ] | [ ] | no dedicated native entry |
| $11 | F$CmpNam | compare two names, OS-9 rules | [ ] | [ ] | no dedicated native entry; `__os9_name_eq` does this in C today |
| $12 | F$SchBit | search an allocation bitmap | [ ] | [ ] | no dedicated native entry |
| $13 | F$AllBit | allocate in a bitmap | [ ] | [ ] | no dedicated native entry |
| $14 | F$DelBit | deallocate in a bitmap | [ ] | [ ] | no dedicated native entry |
| $15 | F$Time | the current date and time | [x] | [x] | `_os_getime` / `_os_time`; `gettimeofday()` |
| $16 | F$STime | set the date and time | [x] | [x] | `_os_setime`; `clock_settime()` |
| $17 | F$CRC | compute an OS-9 CRC | [ ] | [ ] | no dedicated native entry |
| $18 | F$GPrDsc | copy a process descriptor | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $19 | F$GBlkMp | copy the system block map | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $1A | F$GModDr | copy the module directory | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $1B | F$CpyMem | copy memory from another task | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $1C | F$SUser | set the user ID | ✗ | [ ] | `_os_setuid` / `_os_asetuid`; Level 2 only |
| $1D | F$UnLoad | unlink a module by name | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $1E | F$Alarm | set an alarm | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $21 | F$NMLink | link without mapping | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $22 | F$NMLoad | load without mapping | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $23 | F$Debug | drop into the system debugger | [ ] | [ ] | no dedicated native entry; nothing a library should call |
| $25 | F$TPS | ticks per second | ✗ | [ ] | no C entry in either header; `OS9_F_TPS` is only a code constant |
| $26 | F$TimAlm | per-process alarm | ✗ | [ ] | no dedicated native entry; Level 2 only |
| $56 | F$XTime | time including fractions of a second | ✗ | [ ] | no C entry in either header; `OS9_F_XTIME` is only a code constant; see system-state note below |

## I/O

| Code | Call | What it is | L1 | L2 | Notes |
|------|------|-----------|:--:|:--:|-------|
| $80 | I$Attach | attach a device | [ ] | [ ] | no dedicated native entry |
| $81 | I$Detach | detach a device | [ ] | [ ] | no dedicated native entry |
| $82 | I$Dup | duplicate a path number | [ ] | [ ] | `n9_dup` / `_os_dup`; native entry; prior toolchain table had no dedicated runtime case |
| $83 | I$Create | create a file | [x] | [x] | `n9_create` / `_os_create`; `open()` with O_CREAT |
| $84 | I$Open | open a file or directory | [x] | [x] | `_os_open`; `open()`, `opendir()`, `access()`; L1 via the runtime suite |
| $85 | I$MakDir | make a directory | [x] | [x] | `_os_makdir`; `mkdir()`; the runtime case makes one at both levels and writes a file in it, and `test-rmdir` makes one from C |
| $86 | I$ChgDir | change the working or execution directory | [x] | [x] | `n9_chgdir` / `_os_chgdir`; `chdir()`; proved by a relative name -- the file is only reachable from the parent as `subdir/f.txt` if the change took |
| $87 | I$Delete | delete a file or directory | [x] | [x] | `n9_delete` / `_os_delete`; `unlink()` and `rmdir()`; a directory has to lose its directory attribute first, which `rmdir()` does through SS.FD |
| $88 | I$Seek | set the file position (X:U) | [x] | [x] | `n9_seek` / `__os9_seek`; `_os_seek`; `lseek()`; asm stub, U is the data base |
| $89 | I$Read | read bytes | [x] | [x] | `_os_read`; `read()` |
| $8A | I$Write | write bytes | [x] | [x] | `_os_write`; `write()`; every runtime case prints through it |
| $8B | I$ReadLn | read a line, with editing | [ ] | [ ] | `_os_readln`; native entry; prior toolchain table had no dedicated runtime case |
| $8C | I$WritLn | write a line, with editing | [ ] | [ ] | `_os_writeln`; native entry; prior toolchain table had no dedicated runtime case |
| $8D | I$GetStt | get path status | [x] | [x] | `n9_getstt`, `n9_getstt_buf`, `n9_getstt_xu`; `_os_getstat`; `fstat()`, `isatty()`, `statvfs()`, `getcwd()` |
| $8E | I$SetStt | set path status | [x] | [x] | `n9_setstt_buf`, `n9_setstt_xu`; `_os_setstat`; `ftruncate()` via SS.Size; `rmdir()` via SS.FD, which is what runs at L1 |
| $8F | I$Close | close a path | [x] | [x] | `_os_close`; `close()`; L1 via the runtime suite |
| $90 | I$DeletX | delete from the execution directory | [ ] | [ ] | no dedicated native entry |
| $91 | I$ModDsc | modify a device descriptor in memory | [ ] | [ ] | no dedicated native entry |

**What NitrOS-9 up to v3.3.0 will not do**: two paths open on one file may
not see each other.  At Level 1 a reader opened after a write, while the
writer still holds the file, is given the sectors the file has been allotted
— sector-rounded, never written -- while the writer's bytes are still in RBF's
buffer; a reader opened before the write sees the size the file had then,
and still does after the writer closes.  At Level 2 the same happens after a
write of a whole sector.  Write, close, then open behaves the same
everywhere.  It is the OS, not these wrappers -- a program calling I$Create,
I$Write and I$Open directly shows it -- and OS-9 has no sync call to work
around it with.  It is a fault in RBF, fixed on NitrOS-9's `main` branch
after v3.3.0 but not yet in a release; on a system built from `main` the
two stdio tests that want this coherency pass at both levels.

### Status calls worth their own boxes

`I$GetStt`/`I$SetStt` are a family; these are the codes used or wanted.

| Code | Status call | What it is | L1 | L2 | Notes |
|------|-------------|-----------|:--:|:--:|-------|
| $00 | SS.Opt | the 32-byte path options | [ ] | [x] | device type, for `isatty()` and `fstat()` |
| $02 | SS.Size | file size; set truncates or extends | [x] | [x] | X:U pair; reopening a file for writing truncates it, and the test then finds it empty |
| $05 | SS.Pos | current position | [x] | [x] | `lseek(SEEK_CUR)`; a backwards seek from where the file is, then a read that has to land right |
| $06 | SS.EOF | at end of file? | [ ] | [ ] | |
| $0E | SS.DevNm | the device a path is on | [x] | [x] | `getcwd()`, `statvfs()`; L1 through `getcwd()`, which returns nothing if it fails |
| $0F | SS.FD | the file descriptor sector | [x] | [x] | `fstat()` dates, attributes, link count; `rmdir()` clears the directory bit by writing one byte of it back |
| $10 | SS.Ticks | lockout duration | [ ] | [ ] | |
| $11 | SS.Lock | lock or release a record | [ ] | [ ] | |
| $20 | SS.FDInf | file descriptor info | [ ] | [ ] | |
| $26 | SS.DSize | disk size (RBF) | [ ] | [ ] | `statvfs()` reads the ident sector instead |

## System-state calls -- not callable from a program

These run in system state, on the kernel's stack and its data.  A program
that calls one either gets an error or takes the machine down with it, so
every box is crossed; they are listed for completeness, and so that nobody
has to work out for themselves which calls a program may actually use.

$56 (F$XTime) belongs to this range too but is listed with the user calls
above, because the plan for `clock()` and `times()` rests on it -- see the
note there about whether a program may call it at all.

| Code | Call | What it is | L1 | L2 | Notes |
|------|------|-----------|:--:|:--:|-------|
| $27 | F$VIRQ | install or delete a virtual IRQ | ✗ | ✗ | system state |
| $28 | F$SRqMem | system memory request | ✗ | ✗ | system state |
| $29 | F$SRtMem | system memory return | ✗ | ✗ | system state |
| $2A | F$IRQ | enter the IRQ polling table | ✗ | ✗ | system state |
| $2B | F$IOQu | enter the I/O queue | ✗ | ✗ | system state |
| $2C | F$AProc | enter the active process queue | ✗ | ✗ | system state |
| $2D | F$NProc | start the next process | ✗ | ✗ | system state |
| $2E | F$VModul | validate a module | ✗ | ✗ | system state |
| $2F | F$Find64 | find a process or path descriptor | ✗ | ✗ | system state |
| $30 | F$All64 | allocate a process or path descriptor | ✗ | ✗ | system state |
| $31 | F$Ret64 | return a process or path descriptor | ✗ | ✗ | system state |
| $32 | F$SSvc | initialise the service request table | ✗ | ✗ | system state |
| $33 | F$IODel | delete an I/O module | ✗ | ✗ | system state |
| $34 | F$SLink | system link | ✗ | ✗ | Level 2 only, system state |
| $35 | F$Boot | bootstrap the system | ✗ | ✗ | Level 2 only, system state |
| $36 | F$BtMem | bootstrap memory request | ✗ | ✗ | Level 2 only, system state |
| $37 | F$GProcP | get a process pointer | ✗ | ✗ | Level 2 only, system state |
| $38 | F$Move | move data, low bound first | ✗ | ✗ | Level 2 only, system state |
| $39 | F$AllRAM | allocate RAM blocks | ✗ | ✗ | Level 2 only, system state |
| $3A | F$AllImg | allocate image RAM blocks | ✗ | ✗ | Level 2 only, system state |
| $3B | F$DelImg | deallocate image RAM blocks | ✗ | ✗ | Level 2 only, system state |
| $3C | F$SetImg | set a process DAT image | ✗ | ✗ | Level 2 only, system state |
| $3D | F$FreeLB | get a free low block | ✗ | ✗ | Level 2 only, system state |
| $3E | F$FreeHB | get a free high block | ✗ | ✗ | Level 2 only, system state |
| $3F | F$AllTsk | allocate a task number | ✗ | ✗ | Level 2 only, system state |
| $40 | F$DelTsk | deallocate a task number | ✗ | ✗ | Level 2 only, system state |
| $41 | F$SetTsk | set a task's DAT registers | ✗ | ✗ | Level 2 only, system state |
| $42 | F$ResTsk | reserve a task number | ✗ | ✗ | Level 2 only, system state |
| $43 | F$RelTsk | release a task number | ✗ | ✗ | Level 2 only, system state |
| $44 | F$DATLog | DAT block/offset to logical address | ✗ | ✗ | Level 2 only, system state |
| $45 | F$DATTmp | make a temporary DAT image (obsolete) | ✗ | ✗ | Level 2 only, system state |
| $46 | F$LDAXY | load A from [X,[Y]] | ✗ | ✗ | Level 2 only, system state |
| $47 | F$LDAXYP | load A from [X+,[Y]] | ✗ | ✗ | Level 2 only, system state |
| $48 | F$LDDDXY | load D from [D+X,[Y]] | ✗ | ✗ | Level 2 only, system state |
| $49 | F$LDABX | load A from 0,X in task B | ✗ | ✗ | Level 2 only, system state |
| $4A | F$STABX | store A at 0,X in task B | ✗ | ✗ | Level 2 only, system state |
| $4B | F$AllPrc | allocate a process descriptor | ✗ | ✗ | Level 2 only, system state |
| $4C | F$DelPrc | deallocate a process descriptor | ✗ | ✗ | Level 2 only, system state |
| $4D | F$ELink | link by module directory entry | ✗ | ✗ | Level 2 only, system state |
| $4E | F$FModul | find a module directory entry | ✗ | ✗ | Level 2 only, system state |
| $4F | F$MapBlk | map a specific block | ✗ | ✗ | Level 2 only, system state |
| $50 | F$ClrBlk | clear a specific block | ✗ | ✗ | Level 2 only, system state |
| $51 | F$DelRAM | deallocate RAM blocks | ✗ | ✗ | Level 2 only, system state |
| $52 | F$GCMDir | pack the module directory | ✗ | ✗ | Level 2 only, system state |
| $53 | F$AlHRAM | allocate high RAM blocks | ✗ | ✗ | Level 2 only, system state |
| $54 | F$ReBoot | reboot, or drop to RSDOS | ✗ | ✗ | Level 2 only, system state |
| $55 | F$CRCMod | toggle or report CRC checking | ✗ | ✗ | Level 2 only, system state |
| $57 | F$VBlock | verify modules in a block and add them | ✗ | ✗ | Level 2 only, system state |
| $70 | F$RegDmp | debugging register dump | ✗ | ✗ | Level 2 only, system state |
| $71 | F$NVRAM | read or write battery-backed RAM | ✗ | ✗ | Level 2 only, system state |

## Filling this in

Tick a box only when something would fail if the call broke -- a test in
`compiler-rt/test/mc6809-os9-runtime/`, or a picolibc test that reaches it
through the C function named in the notes.  A declared native entry with
nothing calling it is not a tick; several of those are here already, and
they are marked as such.
