# LenaOS on F64 SMP — foothold (23 Dec 2026)

LenaOS arch/f64 is single-hart today (identity map, paging
off, interrupts masked at boot).  The hardware/BSP side is
ready in simulation for a first SMP dispatch slice:

- Four harts, hartid CSR, per-hart msip/mtimecmp/PLIC
  contexts, boot-release gating (quad TB checks=20).
- C2 MESI coherence: mailbox/lock/barrier/inbox/atomics
  need no CACHE clean/fence handover (DECISIONS #43);
  MP/SB/LB core litmus vs TSO checker passes
  (tools/run_quad_litmus.py).
- BSP (bsp/src/smp.rs): per-hart arena/stack/tp, mailbox
  release with generation ack, IPI inbox, spinlock/barrier,
  generation-tagged TLB shootdown with bounded wait,
  shared accelerator queue.  c2-coherent default on.
- hello-bsp gate re-run on current golden: exact UART,
  instret 311499.

LenaOS dispatch slice landed 23 Dec 2026 (LenaOS
docs/F64-SMP-DISPATCH.md, master-only mirrored=no):
shaped-hart enumeration, per-CPU blocks, DispatchBackend
+ affinity dispatch, IPI inbox (JOB_WAKE=1<<4 added here,
bit-identical both sides), LenaOS-owned mailbox slots
(field order mirrors BSP; BSP fixed arena 0x30_0000 is
inside LenaOS's image and must not be used by LenaOS),
secondary service loop, generation-tagged shootdown
hooks, scheduler affinity stubs, PLIC/WFI pure planners
(also added BSP-side: affinity_pick, plic_affinity_plan,
plic_apply_mask, wfi_allowed, release_allowed).
Release/PLIC contexts 1..3 gated at WIRED_HARTS=1: no
msip rung, no shaped MMIO written. Host-thread simulated
secondaries in LenaOS tests; bsp cargo test 17 passed.

Not done: wired harts 1..3, boot-shim convergence
(sp/tp/sscratch/stvec per hart), vendored-BSP re-sync,
PLIC apply + per-hart tick on secondaries, locking audit,
multi-hart emulator diffing, FPGA.  No LUT/Fmax claim.  Multi-hart
golden + dispatch simulation foothold: docs/MULTIHART-GOLDEN.md
(tools/multihart_golden.py, SC-interleaved; outcome-diff vs
RTL, not exact-trace).
