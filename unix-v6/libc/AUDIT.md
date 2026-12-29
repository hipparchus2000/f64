# int/long/pointer audit: bkunix V6 userland under LP64

Method: `tools/audit.py` grep counts (line hits, triage not
proof) plus hand inspection of every cast-to-int site in
bin/ and libc/.  PDP-11: int=pointer=16, long=32.  LP64:
int=32, long=pointer=64.

## Grep counts

| scope | files | lines | int | long | short | (int) cast | (char*) cast | sizeof | octal>=0100000 | K&R defs |
|---|---|---|---|---|---|---|---|---|---|---|
| bin | 27 | 5530 | 352 | 29 | 1 | 39 | 25 | 19 | 96 | 150 |
| libc | 72 | 3326 | 216 | 56 | 23 | 22 | 13 | 16 | 25 | 79 |
| sys | 30 | 4736 | 239 | 10 | 0 | 14 | 20 | 3 | 25 | 120 |
| etc | 5 | 1727 | 100 | 5 | 26 | 0 | 6 | 11 | 1 | 51 |

189 `-Wall` warnings across bin/*.c, mostly K&R definitions
without prototypes (deprecated, error in C23; `-std=gnu89`
required) and implicit declarations.  Compiling is not the
same as being correct: the classes below are ordered by
whether they break silently at runtime.

## Class 1: pointer stored in int -- silent truncation, must fix

- **bin/sh.c** (worst): parse tree `int t[...]` stores
  pointers via `(int)syn1(...)`, `(int)"/bin/sh"`,
  `(char*)t[DCOM]` etc. (sh.c:404-776, ~15 sites).  Compiles,
  links, translates -- and will crash/garble on any address
  above 4 GiB or with high bits set; at load address
  0x100000 it may even appear to work, which is worse.
  Fix: tree nodes become `long`/`char*` union.  Stage B,
  before sh is run for real.
- **libc/malloc.c**: `#define INT int`, busy bit punned into
  the low bit of a pointer cast to int; `ALIGN int`.
  Fixed here: INT/ALIGN -> long, sizes widened.
- **libc dirent**: `#define DIR int`, fd cast to `DIR*` and
  back `(int)dirp`.  Fixed here: real `struct _DIR`.
- **bin/ed.c**: `(int)signal(...) == 0`, `((int)oldintr & 01)`
  handler tests.  Fixed in patches/ed.patch (pointer
  compares).  ed's line-address `int *zero` array is fine
  (offsets, not pointers), but `braslist[(int)*ep++]` indexes
  by signed char -- pre-existing, check with 8-bit chars.
- **libc/readmtab.c**: kernel pointers as int offsets into
  kernel memory.  Not fixable by widening; excluded, see
  DESIGN.md.
- **libc/fseek.c**: `iop->_ptr += (int)p` truncated a pointer
  difference.  Fixed here.

## Class 2: on-disk layout assumed = in-core layout

- **sys/fs.h** (libc copy): inode/superblock `size`/`time`
  declared `(unsigned) long` -- 4 bytes PDP, 8 LP64, so the
  struct no longer overlays the disk block df/fsck read.
  Fixed here: `unsigned int`, `_Static_assert` 32/416 bytes,
  in-core tail fields dropped.
- **struct stat**: bkunix version overlaid the inode.
  Replaced with a widened LP64 ABI struct; ls.c's inode-read
  hack is already `#ifdef __pdp11__`.
- **struct dirent**: 16 bytes (short ino + 14 name) is the
  disk format; kept exactly and asserted.  Inode numbers
  therefore stay 16-bit on disk whatever the kernel does.
- **bin/df.c**: `int buf[256]` for a 512-byte block (1024
  bytes LP64) and `p += FS_INODE_SIZE/2` int-stride over
  inodes.  Fixed in patches/df.patch (`short buf[256]`).
- **a.out.h**: every field short; the format cannot describe
  an LP64 image.  Not carried over; stage B exec format.
- **bin/od.c**: address kept as `int addr[2]` pair (PDP
  32-bit address in two words) -- works, but `line(a,...)`
  left `a` untyped so the pointer truncated to int.
  Fixed in patches/od.patch (one declaration).

## Class 3: varargs / calling convention

- **libc/stdarg.h**: char*-walking va_arg assumed PDP stack
  args.  Replaced with compiler builtins.
- **printf/fprintf/sprintf**: K&R definitions cannot express
  varargs under the register ABI.  Given proper prototypes;
  sprintf's buffer count was 32767 (16-bit INT_MAX), widened.
- **execl**: PDP stub passed a pointer into the caller's
  stack frame.  Rewritten to collect varargs (DESIGN.md).
- **vfprintf**: already va_list-based; `%ld` now prints
  64-bit (testprintf output shows this: long octal/unsigned
  values differ from PDP, correctly).  `%d` with a long
  argument anywhere would misread -- grep found the bin/
  printf calls consistent, but this is the classic silent
  LP64 bug and stage B should compile with
  `-Wformat` once prototypes exist everywhere.

## Class 4: 16-bit constants and limits

- Octal constants >= 0100000: 96 in bin, mostly od.c PDP-11
  opcode tables (data, fine) and mode bits.  `S_ALLOC
  0100000` and `BSDELAY 0100000` overflowed a 16-bit int;
  both now live in 32-bit int fields.  Sign: 0100000 as a
  16-bit int was negative; any `mode < 0` test would flip --
  none found in bin/libc.
- **bin/halt.c, bin/clock.c**: absolute PDP addresses
  `*(int*)0120000`, `asm("jmp 0100000")`,
  `*((int*)0100000) != 0167` (BIOS probe).  halt patched to
  ebreak; clock compiles but its BIOS check reads address
  32768 -- will fault or lie under a real kernel.  Stage B.
- **setjmp**: `int jmp_buf[3]` -> `long[14]` (ra/sp/s0-s11),
  new src/setjmp.S.
- **sgttyb**: 6 -> 8 bytes (DESIGN.md).
- Length returns (`strlen`, `read`, `write`) stay int:
  bounded by V6 buffer sizes, but flagged -- do not point
  them at unbounded data without widening first.
- `malloc`/`calloc`/`realloc` sizes widened to
  `unsigned long`, returns `void*` (was char*, which forced
  the ls.c cast that hid a type error).

## Class 5: kernel (sys/) -- audited, not ported in stage A

239 int / 14 cast-to-int in 4,736 lines.  Known structural
issues for stage B: `param.h`/`user.h`/`proc.h` layouts,
segmentation assumptions, `u.u_ar0` register save area,
syscall argument fetching from the PDP stack (replaced by
a0..a5), inode `i_addr` short block numbers (disk format,
caps filesystem size), and every `*(int*)` MMIO/driver
access.  The portable kernel C should recompile via
RISC-V+rv2f64 after the same treatment libc got here;
trap entry, context switch, drivers and MM are hand work
(feasibility estimate stands: 6-12 sessions to a shell in
the emulator).
