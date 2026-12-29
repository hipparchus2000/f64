# V6 Unix on F64

Genuine V6 lineage (bkunix, Mini-Unix/LSX derived) compiled for RISC-V
with clang, then translated instruction-by-instruction to F64 by
rv2f64. Kernel machine-dependent layer hand-ported.

This product includes software developed or owned by Caldera
International, Inc. See Caldera-License. bkunix new code MIT,
see kernel/LICENSE.bkunix.

Status 29 Dec 2026: stage A libc+userland (27/27 utilities compile,
link, translate; 5 run in emulator via ecall harness) and stage B
kernel skeleton (boot, trap, context switch, timer, UART IRQ,
RAMdisk driver interface, user-mode ecall write/exit) verified in
the F64 emulator. No filesystem mount, scheduler, fork/exec or shell
yet. See FEASIBILITY.md, libc/README.md, kernel/README.md.
