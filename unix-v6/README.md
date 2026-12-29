# V6 Unix on F64

Genuine V6 lineage (bkunix, Mini-Unix/LSX derived) compiled for RISC-V
with clang, then translated instruction-by-instruction to F64 by
rv2f64. Kernel machine-dependent layer hand-ported.

This product includes software developed or owned by Caldera
International, Inc. See Caldera-License. bkunix new code MIT,
see kernel/LICENSE.bkunix.

Status 29 Dec 2026: stage A libc+userland, stage B kernel skeleton,
and stage C (F64-native V6 root image mounted from RAMdisk,
scheduler, fork/exec/wait, init -> shell -> echo/cat) verified in
the F64 emulator. Read-only fs, flat slots, no paging/signals yet.
See ROOT-IMAGE.md, FEASIBILITY.md, libc/README.md, kernel/README.md.
