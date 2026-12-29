# Blockers: portable bkunix kernel C on F64/LP64

Probe (reproduce: `./probe.sh`, output `build/probe.txt`):
clang `--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64
-std=gnu89 -ffreestanding -Wall -DKERNEL` over all 20 kernel C files
in `bkunix/src/sys` + `dev/` (4,005 lines).

**16 of 20 compile. 353 warnings across the 16. Compiling is not
correctness** — most blockers below are silent on LP64. Jeff's rule
applies: warnings as errors is the end state, so 353 is a work list,
not a pass.

## Class 1 — does not compile (4 files, all expected)

| File | Cause | Stage-B replacement |
|---|---|---|
| `main.c` | PDP-11 `asm()` in `ttputc()`, octal icode | `main.c` + `boot.S` user stub |
| `dev/bkfd.c` | PDP-11 `asm()`, floppy ROM at `0160004` | `ramdisk.c` (`fdstrategy` interface kept) |
| `dev/bktty.c` | PDP-11 `asm()`, BK firmware ROM calls | `uart.c` (raw bytes; tty layer above it later) |
| `sys3.c` | `stat1(ip, u.u_arg[1])` int→pointer, now a hard error | fixed by class-2 `u_arg` widening |

Plus the asm files, never portable: `boot.S`, `high.S`, `mch.S`
(526 lines PDP-11) → `boot.S` + `trap.S` here.

## Class 2 — compiles, silently wrong: 16-bit int assumptions

V6 `int` held a pointer. LP64 `int`=32, `long`/pointer=64.

- `user.h`: `int u_arg[5]` truncates every pointer syscall argument
  (pathnames, buffers). → `long u_arg[5]` in `v6f64.h`.
- `proc.h`: `int p_wchan` — wait channels are addresses
  (`sleep(chan)`); truncation makes `wakeup()` miss. → `long`.
- `user.h`: `int *u_ar0` plus `reg.h` negative offsets
  (`R1=-2` … `RPS=2`) index the PDP-11 trap stack. Meaningless on
  F64 → `struct trapframe *u_ar0`, named fields. Every
  `u.u_ar0[RX]` site in sys1/sys4/sig/fio must be rewritten.
- `bio.c` swap code, `sys1.c` exec/fork, `sig.c` core dump: sizes
  in 16-bit words (`p_size`, `>>1`, `BOTUSR` arithmetic). Word
  counts survive only where the convention is kept deliberately
  (`b_wcount=-256` = 512 bytes, kept in `ramdisk.c`).
- `subr.c bmap()`: `bn & 0174000` and `i_addr[]` as `int` block
  numbers — fine to 2^31 blocks, but the indirect-block walk
  assumes 256 `int`s per block; on LP64 a block holds 128 `long`s
  or 256 `int32`s. Must pick the on-disk width (class 3) and cast
  explicitly.
- Signedness/width in `clock.c` (whole file is BK-timer fraction
  arithmetic; replaced), `alloc.c` free-list links stored in
  blocks as `int`.

## Class 3 — on-disk format: in-core layout ≠ V6 image layout

`struct filsys` (superblock), `struct inode` (ilist entries),
directory entries (`DIRSIZ=14` + `int` ino) are read/written raw.
LP64 alignment inserts padding and widens `long i_size`/`s_time`,
so a kernel using the C structs directly cannot read a V6 image
built by `fsutil`/`mkfs`, nor vice versa. Fix: packed fixed-width
on-disk structs (`u16`/`u32`, explicit offsets) with conversion at
`iget`/`iupdat`/`iinit`, or define a new F64-native image format
and port `mkfs`/`fsutil` to match. Decision needed before stage C
mounts root; RAMdisk design in `ramdisk.c` assumes the former
(V6-format image, host-built) until Jeff says otherwise.

## Class 4 — machine semantics with no F64 equivalent

- Syscall args inline after the trap instruction + error in PS
  carry bit → registers `a7`/`a0..a4`, `a0=-1` + `u_error`.
  **Libc syscall stubs must change**; userland is not drop-in.
- `savu`/`retu` saved `sp`+`r5` only and `retu` returned through
  the caller's frame. F64 version saves callee-saved set and
  `savu` returns 0/1 — `slp.c` sleep/psig path must test it.
- `spl0/spl7/splx`: 8 priority levels → SIE on/off. Any code
  relying on masking one device but not the clock (tty vs bio)
  needs re-examination; single-CPU flat stage C can live with it.
- `idle()` polled BK keyboard autorepeat; F64 idle is `wfi` +
  PLIC/timer wakeup. `sleep()`'s non-BGOPTION path is
  single-process polling — a real scheduler (`swtch`) is stage C
  work, not a recompile.
- Fixed addresses: `BOTUSR=02000`, `BOTSYS/TOPSYS`, timer
  `0177706`, ROM vectors. All replaced by the flat map in
  `v6f64.h`; every literal use (bio/sys1/sig/subr) must move to
  the macros.
- `exec` loads a PDP-11 a.out at `BOTUSR`; F64 needs an ELF or
  flat-binary loader + the rv2f64 translation step in the build
  pipeline for userland. `fork` copies the user slot (flat: a
  memcpy of up to 8 MiB; paging stage: copy-on-write or copy).
- Signals: `psig()` builds a PDP-11 stack frame and `rti`s into
  the handler. F64 frame = trapframe edit + ERET to handler with
  a trampoline for `sigreturn`, which V6 does not have — new
  syscall or fixed user-space trampoline page.

## Class 5 — warnings debt (353)

Mostly K&R definitions, implicit declarations, int/pointer
conversions that are class 2 in disguise, and `sysent.c`'s 64
missing-brace initialisers. Clearing to zero (warnings-as-errors)
is mechanical once classes 2–4 fix the types; do not clear them by
casting first, that would hide class 2.

## What is NOT a blocker

Filesystem logic (alloc/bio/iget/nami/rdwri/fio), tty line
discipline (tty.c), syscall bodies (sys1/sys2/sys4) — these are
genuinely portable C once types, `u_ar0`, and device interfaces
are fixed. That is the stage-C job: link them against `v6f64.h`
types + `fdstrategy`/`uart` and mount the RAMdisk root.
