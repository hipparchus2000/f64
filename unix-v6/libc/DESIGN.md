# V6 -> F64 stage A: libc syscall layer design

Source: bkunix (V6-derived, sergev/bkunix) in
`~/workspace/v6-f64-feasibility-20261229/bkunix`.  Licence:
Caldera ancient-UNIX licence for the V6 source
(`Caldera-License`, attribution retained) and MIT for the
bkunix code (`LICENSE-bkunix`).  No Jeff PC/Gowin used, no
public post/push.

## Data model

LP64, as clang/rv2f64 already assume: `int` 32, `long` and
pointers 64, `short` 16, `char` 8 (signedness: clang riscv64
default, signed char -- check `charcode` output in stage B).
V6/PDP-11 was int=pointer=16, long=32.  Everything in
`AUDIT.md` follows from that one change.  Rule applied
throughout: **on-disk structures are fixed-width and asserted;
kernel/user ABI structures are LP64 and documented; V6 int
return values stay int only where the value is bounded.**

## Syscall convention

Matches the F64/rv2f64 register ABI (same GPRs and argument
registers as RISC-V, `ecall` translated word-for-word to F64
SYSTEM/ECALL by rv2f64):

- `a7` = V6 syscall number (unchanged from bkunix
  `syscall.h`/`sysent.c`; see `include/syscall.h`)
- `a0..a5` = arguments, in C order
- `ecall` traps to the kernel (scause 9 from S, 8 from U)
- `a0` = result, or `-errno` with errno in 1..4095
- kernel advances `sepc` by 4, preserves every register
  except `a0`, and returns with ERET (`sret` in RISC-V syntax).
  F64 `sstatus` SPP is inverted (SPP=1 means previous mode U);
  the kernel must not copy RISC-V SPP handling blindly.

This replaces the PDP-11 `sys` instruction plus carry-bit
error flag and `cerror`: there is no carry flag, so the
`-errno` range in `a0` carries the error (RISC-V Linux
convention).  libc stubs (`src/syscall.c`) turn `-errno` into
`errno` set + return -1.  Pointer-returning calls use the
same test; -1..-4095 is never a valid user pointer.

Errno values are the V6/bkunix ones (`include/errno.h`),
including the odd `EFAULT 106`.  Kernel and libc must agree;
renumbering is a stage-B decision, flagged not done silently.

## Per-call semantics that changed from the PDP stubs

- `fork`: `a0` = child pid in parent, 0 in child.  The PDP
  side channel (`_par_uid`) is gone.
- `wait(status*)`: `a0` = pid, status written through the
  pointer (PDP returned status in r1).
- `time(t*)`: returns `long` seconds in `a0` and also stores
  through `t` if non-null.  One 64-bit value replaces the PDP
  two-word array (`mkstemp` patched accordingly).
- `lseek`: returns the new `long` offset (PDP stub returned
  0).  Callers that only tested `< 0` still work.
- `sbrk(incr)`: libc wrapper over `SYS_break`, where the
  kernel takes the **new break address** and returns the old
  break; `break(0)` queries.  `incr` widened int -> long.
- `signal(sig, handler)`: handler is a full 64-bit function
  pointer; `SIG_DFL` 0 and `SIG_IGN` 1 sentinels kept, but
  compare pointers -- the PDP `handler & 01` test truncates
  (ed.c patched).  How the kernel delivers a signal (user
  trampoline, saved context) is stage B; the stub only passes
  the pointer through.
- `execl`: libc collects varargs into a bounded argv vector
  (max 31).  The PDP stub pointed the kernel at the caller's
  stack frame, which does not exist under register varargs.
- `getuid`/`getgid`: separate calls returning the id in `a0`
  (no PDP uid/gid packing).  `getgid` is syscall 47, the slot
  sysent already reserved.
- `stty`/`gtty`: take `struct sgttyb*`, 8 bytes under LP64
  (4 chars + int flags; PDP was 6).  `BSDELAY 0100000` needs
  the 32-bit flags word.
- `stat`/`fstat`: fill the LP64 `struct stat` in
  `include/sys/stat.h`.  This is **not** the on-disk inode;
  the PDP overlay hack in ls.c is already `#ifdef __pdp11__`.
- `sleep`: userland alarm+pause as before, with a real
  handler instead of the PDP `rti` trick.
- `pipe`: still the bkunix userland fake (unlinked temp
  file).  A real `SYS_pipe` (42, reserved) is stage B; sh.c
  has a variable named `pipe`, so unistd.h omits the
  prototype.
- Mount table: `readmtab.c` dereferenced kernel memory found
  via PDP a.out symbols.  Excluded (`src/excluded/`), replaced
  by an honest ENOSYS stub (`src/mtab_stub.c`).  Stage B
  needs a mount-info syscall (proposed 64) and a halt syscall
  (proposed 65, see patches/halt.patch).

## Exec / crt0 ABI

Kernel starts the process with `sp` pointing at
`[argc][argv[0]]...[argv[argc-1]][0][envp[0]]...[0]`, all
8-byte slots, `sp` 16-byte aligned, stack growing down from
above the block.  `src/crt0.S` zeroes .bss, calls
`main(argc, argv, envp)`, then `exit(status)`.  The a.out
format is not carried over; stage B defines the exec image
format (flat rv2f64 image + header is the obvious candidate).

## Emulator harness (not the kernel)

`host/` installs a trap handler in f64-emu so the real ecall
path runs before a kernel exists: write/read over the UART
(0x10000000/0x10000008), break over a heap, fixed time,
everything else `-ENOSYS`/`-ENOENT` loudly.  It proves the
convention, crt0, stdio and malloc; it proves nothing about
a filesystem, processes or signals.
