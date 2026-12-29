# V6 Unix → F64 feasibility slice (29 Dec 2026)

Behind DDR/SD queue. No Jeff PC/Gowin used. No public post.

## Which free version was chosen before?
No record in memory/workspace of a previously chosen free V6 source.
F00 Unix (24 Dec) is native V6-style, explicitly not Bell Labs source.
So this slice picks one now, below. Jeff may be remembering the
Caldera free licence itself.

## Licence — verified
Caldera ancient UNIX licence, 23 Jan 2002: fee-free licence to use,
modify and distribute 16-bit UNIX Versions 1–7 (incl. V6) and 32V,
including derived binary products. BSD-like conditions: retain
copyright notice/conditions/disclaimer in source and binary
redistributions; advertising materials must display "This product
includes software developed or owned by Caldera International, Inc.";
no endorsement use of Caldera/contributor names. Excludes System III/V.
Sources: SPDX Caldera licence text; TUHS Caldera-license.pdf.

## Source picked
sergev/bkunix — LSX/Mini-Unix (V6-derived) already patched from
ancient C dialect toward newer C, Caldera-License file in repo,
new code MIT. Kernel sys/*.c+dev ~4,005 lines, asm boot/high/mch
526 lines (PDP-11), 27 userland bin/*.c, bin+libc ~5,530 lines.
Alternative v6pic32 (full V6, PIC32 port) if full V6 preferred
over Mini-Unix/LSX lineage.

## Proof done tonight
bkunix/src/bin/echo.c (K&R definition, one deprecation warning)
compiled clang --target=riscv64 rv64ima_zicsr_zifencei lp64
freestanding + 20-line printf/UART shim + start.S, linked flat at
0x100000, rv2f64 translated: 107 instructions, 496-byte image.
Run in native f64-emu: printed "hello from v6", traps=0.
Transcript: transcript.txt. Artefacts: echo-rv64.elf, echo-f64.bin,
shim.c, start.S, inc/stdio.h.

Caveat: echo is the easiest utility; printf shim is %s/%c only.
Real userland needs libc port (syscall layer), 16-bit int/long
assumptions audited (LP64 int=32, long=64 vs V6 int=16), a.out
loader/exec format replaced, filesystem image tooling.

## Kernel hand-port scope (estimate, labelled)
Translation cannot do: trap entry/context switch (mch.S/high.S
rewrite for F64 supervisor, sstatus bit deltas, SPP polarity,
ptbr vs satp), boot.S, drivers (UART, SD block, timer/PLIC),
memory management (V6 segmentation -> Sv39-style paging or flat
single-address-space first), syscall entry (ecall convention),
fork/exec address-space copy semantics.
Portable kernel C (~4k lines) recompiles via RISC-V+rv2f64 after
int/long/pointer audit; param.h/user.h/proc.h layout changes.
Estimate: 6–12 sessions to shell in emulator (flat memory, UART
console, RAMdisk root), +3–6 for paging/multiuser hardening,
hardware gated on DDR+SD. Bigger than xv6-riscv route, genuine
V6 lineage story. Userland utilities then mostly recompile.
