# Multi-hart golden / dispatch simulation foothold (23 Dec 2026)

`tools/multihart_golden.py` + `tools/test_multihart_golden.py`
(19 tests, ~2 s). New files only: no golden, emulator, BSP or
RTL edits, so it does not collide with core/quad/Tang work.
VHDL unchanged; nothing here is a board/FPGA claim.

## What was missing

- Golden `F64(hart_id=…)` set the hartid CSR, but each instance
  owned private RAM/SoC and `_hw_pending_bits` hardcoded hart
  0's `msip[0]`/`mtimecmp[0]`/PLIC context 0 (same in the WFI
  fast-forward), so a hart-2 instance never saw its own IPI.
- Emulator is single-hart: hartid CSR is never assigned (reads
  0), no `--hart`, private memory/SoC. Exact multi-hart
  emulator diffing is therefore not possible today; see
  "Emulator slice" below.
- BSP `smp.rs` header/`WIRED_HARTS = 1` and docs/LENAOS-SMP.md
  "multi-hart golden/emulator diffing not done" are stale
  relative to the quad RTL; left for their owners to update.

## What the foothold does

`MultiHartGolden(harts=1..4)`: one shared RAM (write-logging
`SparseMem`) and one shared SoC (mutable device state aliased,
scalar device state synchronised per step) across `F64`
instances with real hartids. Per-hart interrupt pins are
restored by a subclass override of `_hw_pending_bits`
(msip/mtimecmp/PLIC context indexed by hartid); WFI is a NOP.
Schedules: round-robin, seeded-random, or explicit hart order.
Undelivered non-EBREAK traps fault that hart and are reported,
never swallowed.

Verified by the tests:

- Quad TB image (`tools/run_quad_tb.py` SRC) runs on golden
  and passes the same RAM checks as `tb_quad_top` (result/done
  slots, AMO counter = turn = 4, inference 29/77/completed,
  blitter pixel), round-robin and seeded schedules.
- MP/SB/LB litmus images (`tools/run_quad_litmus.py`) under
  nine schedules: outcomes always inside the TSO allowed set
  (`tools/tso_litmus.py`); MP is always (1,1).
- LR/SC: peer same-value store into the reserved 32-byte line
  fails the SC (write log, not value diff); peer store to
  another line keeps it. AMOSWAP spinlock counter exact
  (4×50) with holder-overlap detection.
- IPI/timer handlers land only on their own hart (msip[2]→SS
  on hart 2, mtimecmp[3]→ST on hart 3); PLIC context pending
  is per-hart. Shared UART collects all four harts.
- Single-hart wrapper trace/registers identical to plain
  `F64` (wrapper does not perturb the reference).
- Hart-tagged commit trace (`seq hart pc rd value`) with
  format/parse and exact / per-hart diff.

## Diffing rules (the honest part)

Scheduling is a serialised instruction interleaving, so shared
RAM is sequentially consistent — stronger than quad RTL TSO.
SB (0,0) is TSO-allowed and RTL-reachable but unreachable
here; the test asserts that as a semantics difference.
Consequences:

- vs RTL: diff *outcomes* against the TSO allowed set and
  final RAM/result slots. Exact global trace, and even exact
  per-hart trace (shared-read values differ under TSO), are
  invalid comparisons *under a fixed golden schedule*.
  Exact RTL diffing is done by replay instead: drive this
  scheduler in the RTL's own commit order and match every
  commit/final state (tools/multihart_diff.py,
  docs/MULTIHART-DIFF.md, 50/50 exact 23 Dec 2026).
- vs a future multi-hart emulator: exact trace diff is valid
  only for the same schedule on another SC-interleaved model.
- Time is serialised: shared `mtime` ticks once per retired
  instruction across all harts; cycle/time CSRs tick per own
  hart. No clock gating, no WFI fast-forward, no simultaneous
  MMIO (so C2 MMIO-stall behaviour is not exercised), no cache
  geometry/MESI/snoop modelling — shared RAM is the coherence
  point, i.e. the C2 architectural contract only.

## LenaOS SMP dispatch simulation

Two footholds for docs/LENAOS-SMP.md steps 1–3, neither is
LenaOS itself:

1. `DISPATCH_SRC` / `run_dispatch()`: real F64 code. Hart 0
   publishes 16 jobs, releases harts 1–3 through BSP-layout
   mailbox slots (magic, generation, RELEASED published last,
   ack_generation, RUNNING) plus msip; all four harts claim
   jobs by `amoadd` (exactly-once, per-job claim counts),
   compute, publish results, hart 0 joins on done count.
   Exact results under six schedules; mailbox ack and msip
   clear checked (including the release-ring-after-claim race:
   msip is cleared again before halt).
2. `SmpDispatchSim`: deterministic policy sim — parked
   secondaries, mailbox release (double release refused),
   per-hart queues, submit-time placement to least-loaded
   eligible hart, steal-on-idle that never violates affinity,
   RESCHEDULE IPI bits, generation-tagged TLB-shootdown acks
   mirroring `bsp/src/smp.rs` (parked hart excluded, release
   acks current generation). One tick is not a timing model.

## Emulator slice (next, not done here)

To diff the Rust emulator multi-hart: add a `hart_id` field
set from a `--hart` flag (CSR_HARTID), index msip/mtimecmp/
PLIC-context pending by it (emulator `lib.rs` currently checks
`msip[0]`), share RAM/SoC across instances or run one process
per hart against shared memory, and emit the hart-tagged trace
format above. The golden-side fix worth doing at the same
time: index `_hw_pending_bits`/`_wfi_fast_forward` by
`self.hart_id` in `golden/f64_model.py` and delete the
subclass overrides here; the per-hart interrupt tests pin the
behaviour either way.
