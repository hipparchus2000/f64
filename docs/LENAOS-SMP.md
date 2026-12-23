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

First LenaOS slice, in order:
1. Secondary entry in arch/f64: park on BSP mailbox,
   per-hart stack/tp, hartid-indexed per-CPU block.
2. Scheduler: work-stealing or pinned queues over the BSP
   inbox; affinity mask shaped 4 (8 widens the map).
3. Shootdown caller wired to paging unmap; SFENCE.VMA
   handler already in BSP protocol.
4. PLIC source affinity: timer/IPI per hart, device IRQs
   pinned hart 0 first, accel completion to submitter.
5. Stop/idle: WFI per hart, clock gating is FPGA work.

Not done: any of the above in LenaOS itself, multi-hart
emulator diffing, FPGA.  No LUT/Fmax claim.  Multi-hart
golden + dispatch simulation foothold: docs/MULTIHART-GOLDEN.md
(tools/multihart_golden.py, SC-interleaved; outcome-diff vs
RTL, not exact-trace).
