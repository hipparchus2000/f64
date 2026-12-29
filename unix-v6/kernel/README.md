# V6 → F64, stage B kernel skeleton

Source lineage: sergev/bkunix (LSX/Mini-Unix, V6-derived), in
`../../v6-f64-feasibility-20261229/bkunix`. Licence: Caldera ancient
UNIX licence retained in `Caldera-License`; bkunix MIT terms in
`LICENSE.bkunix`; new port code MIT. This product includes software
developed or owned by Caldera International, Inc.

No Jeff PC/Gowin used. Nothing pushed or posted.

## Build and run

```
./build.sh run     # clang riscv64 -> ld.lld -> rv2f64 -> f64-emu
./probe.sh         # compile-probe the 20 upstream kernel C files
```

Route is the proven FreeRTOS one: compile C/asm as riscv64
(`rv64ima_zicsr_zifencei`, lp64, no compressed), link flat at
0x100000, translate word-for-word to F64 encoding with
`f64-freertos/tools/rv2f64.py`, run in
`f64-tang-top/emulator/target/release/f64-emu`. Image: 5,400 bytes,
1,150 instructions translated. Transcript: `build/transcript.txt`.

## What actually runs (verified in emulator, 29 Dec 2026)

- Boot banner with Caldera attribution, from `_start` → `unixmain`.
- RAMdisk block device through the V6 `fdstrategy(bp)` interface:
  write/read block 5 verified byte-for-byte, out-of-range errors.
- Context switch: `savu`/`retu` ping-pong between main and a worker
  on its own stack, 3 rounds.
- Timer interrupt: 3 ticks delivered (mtime/mtimecmp, supervisor
  timer cause 5), `clock_tick()` V6 policy shape.
- UART RX via PLIC source 1: preloaded input `hi` received by
  interrupt into a ring and printed. TX polled.
- **U mode + syscall entry**: proc 1 stub copied into the user slot,
  entered via ERET (F64 SPP=1 = previous U), three ecalls
  (cause 8): `getpid` (20), `write` (4), `exit` (1). Exit status 42
  = pid 1 + 41 proves getpid's return reached user code. `exit`
  resumes the kernel via `retu(&kernel_label)`.
- PMP protection, found the hard way: first run faulted fetching
  user code from kernel text (cause 1) because U mode is denied
  everywhere without a PMP region. Region 0 now grants RWX on the
  user slot only; kernel/MMIO stay denied to U, and
  `bad_user_ptr()` stops the kernel reading kernel memory on a
  user's behalf.

Emulator diag for the run: traps=7 (3 timer, 1 PLIC, 3 ecall),
`plic_claims[1]=1`, no exceptions.

## What is skeleton / not yet

- No filesystem mount, no scheduler (`swtch` beyond savu/retu), no
  shell, no exec/fork, no signals, no paging. Syscalls other than
  exit/write/getpid/time return `ENOSYS_V6` (100, bkunix `nosys`).
- RAMdisk backing store is a 64 KiB `.bss` array with a magic
  superblock stub, not a V6 filesystem image. Design for stage C:
  host-built V6-format image (fsutil/mkfs) embedded in `.rodata`
  or loaded at `RAMDISK_BASE` (0x400000, reserved), mounted via
  the portable alloc/bio/iget code once on-disk structs are
  fixed-width packed (BLOCKERS.md class 3).
- Flat memory: one user slot 0x800000–0x1000000, PMP is the whole
  of protection. Per-process slots, then Sv39-style paging via
  PTBR, are stage C/D.
- UART is raw bytes; V6 tty line discipline (tty.c) not yet above it.
- Timer period is in mtime units (instructions in the emulator);
  a true 100 Hz needs the board timer frequency on hardware.

## Files

| File | Replaces | Contents |
|---|---|---|
| `boot.S` | `high.S`, icode | `_start`, `enter_user`, U-mode stub |
| `trap.S` | `mch.S` | trap entry/frame, `savu`/`retu`, `spl*` |
| `trap.c` | `trap.c` dispatch | IRQ decode, PLIC, ecall syscall entry |
| `uart.c` | `dev/bktty.c`, `ttputc` | UART TX/RX ring, print helpers |
| `timer.c` | `clock.c` hardware half | mtimecmp tick, `clock_tick()` |
| `ramdisk.c` | `dev/bkfd.c` | `fdstrategy` RAMdisk root design |
| `main.c` | `main.c` | `unixmain`, proc 0/1, self-tests |
| `v6f64.h` | `param.h`/`proc.h`/`user.h`/`buf.h` | flat map, LP64-fixed types |
| `BLOCKERS.md` | — | portable-C probe + classified blockers |

## Next (stage C, in order)

1. Fixed-width on-disk structs + host-built V6 root image in RAMdisk.
2. Link portable alloc/bio/iget/nami/rdwri/fio/tty/sys* against
   `v6f64.h` types; clear warnings to zero as types are fixed.
3. Scheduler on savu/retu (`sleep`/`wakeup`/`swtch`), fork = slot
   copy, exec = flat/ELF loader, init + shell from RAMdisk.
4. Libc syscall stubs for the register convention; userland recompile.
