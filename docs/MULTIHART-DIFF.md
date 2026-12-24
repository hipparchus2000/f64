# Exact multi-hart RTL-vs-golden trace diffing (23 Dec 2026)

`tools/multihart_diff.py` + `tools/test_multihart_diff.py`
(10 tests) + `rtl/quad/tb_quad_trace.vhd`. Full suite:
`python3 tools/multihart_diff.py` — **50/50 exact** (24 litmus
runs, 24 seeded-random runs, 2 dispatch runs; ~100 s wall on
this VM, GHDL runs parallelised 4-way). VHDL only, no board
claim. This closes the "exact traces not diffed" gap left by
docs/MULTIHART-GOLDEN.md, whose diffing rules are updated to
point here.

## Why naive exact diffing is invalid, and what is exact

Quad RTL is TSO with caches/coherence; the multi-hart golden
model is a serialised SC instruction interleaving. A fixed
golden schedule therefore cannot be diffed against RTL, and
even per-hart traces differ under racy shared reads. Two
comparisons are exact:

1. **Replay.** `tb_quad_trace` captures every RTL commit
   (cycle, hart, slot, PC, rd, 128-bit value) from the core
   trace ports (now exported through `f64_quad_top`, pure
   pass-through), store-commit addresses, external RAM write
   beats (dmem writeback beats, snoop flushes, DMA), final
   GPRs per hart (debug reg port), PC/cause and a RAM dump.
   The golden scheduler is driven in the RTL's own commit
   order, with deterministic same-cycle tie-breaks (stores
   last first: a load committing in the same cycle as a peer
   store sampled memory before that store landed). Every
   golden step must produce exactly the RTL entry — per-hart
   instret index, PC, rd, value — then final registers, PC,
   cause, instret, per-hart store-address trace, cleaned RAM
   window and external-write-beat replay must all match.
   A run that replays exactly is proved SC-serialisable in
   (nearly) commit order with identical architectural state
   at every commit.
   - One bounded serialisation search: SC success is decided
     at ownership acquisition, which can precede the writer's
     commit while peer SC fails commit first. On that exact
     divergence shape (RTL SC fail, replay SC success), the
     writer hart's intervening commits are moved before the
     failing SC and replay continues (window 128 commits,
     counted as `sc-searches=` in the report; random runs
     needed 2–4). Every commit must still match exactly.
   - A run that does not replay is reported with its first
     divergence, never passed silently. SB (0,0) is the
     canonical legitimate non-replayable outcome: TSO-allowed,
     SC-unreachable. It was not observed in the 8 SB delay
     vectors (outcomes (1,1) and (0,1)); the suite accepts a
     non-replayable litmus run only if its outcome is
     TSO-allowed and outside the exhaustive SC trace set.

2. **Exhaustive small interleavings (golden side).** For the
   two-hart MP/SB/LB litmus programs, DFS over scheduler
   choices with state deduplication and memoised suffix trace
   sets enumerates every distinct outcome and per-hart trace
   the SC model can produce: MP 2 trace pairs / 414 states /
   outcomes {(1,1)}; SB 3 / 921 / {(0,1),(1,0),(1,1)};
   LB 3 / 948 / {(0,0),(0,1),(1,0)}. MP is exact modulo
   poll-loop repetitions (extra polls cannot change the
   outcome; RTL membership uses poll-collapse). RTL litmus
   traces must be in the exhaustive set (all 24 were).

Deterministic RTL interleavings come from per-hart boot
release delays (`REL0..REL3` generics), fixed vectors for
litmus, seeded (`seeded_delays`) for random/dispatch.

## Programs

- **Litmus** MP/SB/LB, two active harts, no done-polling tail
  (TB waits all-halted), results/data lines CACHE-cleaned.
- **Seeded random synchronised** (`gen_random_program(seed)`,
  seeds 1–12 × 2 seeded delay vectors): private
  compute/store/load loop, AMOADD counter (old value
  schedule-dependent), LR/SC retry increment, AMOSWAP
  spinlock, publish + fence + AMO barrier + peer-slot read.
  All synchronisation through RAM.
- **LenaOS dispatch** (`DISPATCH_SRC` + clean epilogue):
  mailbox release, AMOADD job claim, join. 1771/1779 commits
  exact under two delay vectors.

Final-RAM exactness covers a dump window whose written lines
the program CACHE-cleans on every hart before halt (clean by
non-owner is a no-op; the owner cleans after its last store,
so the landed image is exact). Unwritten dump words are zero
both sides.

## Bugs found by this harness (fixed, regression-tested)

1. **Orphaned coherence grant token deadlock.** Four harts
   stuck forever at their first AMOADD (random seed 1):
   a grant token captured by a core whose requesting
   operation completed via another path was never
   install-acked, so the MESI fabric waited in its install
   state and granted nothing further. Fix in
   `rtl/f64_core.vhd`: issuing a new coherence request while
   a token is held cancels the token and acks (the original
   operation re-acquires on retry and rechecks cache state);
   snoop cancelling a token/fill also acks; SC-fail after
   BusUpgr acks via `coh_installed`.
2. **SC-fail reservation timing.** A failing SC acquired
   ownership first, snoop-invalidating peers and dropping
   their reservations for an SC that stores nothing —
   spurious SC failure vs DECISIONS #21 and vs golden.
   Fix: SC with reservation already lost fails without
   BusUpgr/fill (fault checks still run first); a pending SC
   BusUpgr request is withdrawn when a snoop drops the
   reservation; store/atomic fills are read-intent so peer
   invalidation lands at commit, not at fill time. Cost:
   quad TB cycles 1192 -> 1549 (extra BusUpgr round trips);
   correctness/reservation timing chosen over that, revisit
   if lock traffic ever shows it matters.

Both are pinned by `test_random_seed1_deadlock_and_sc_regression`.

## Coverage limits (honest)

- Exact replay covers RAM-synchronised programs. MMIO status
  polling (accel BUSY/DONE, mtime, PLIC claim timing),
  cycle/time CSR reads and interrupt timing are
  timing-observable and excluded; the quad TB program
  (accel/blitter polling) is therefore outcome-checked by
  `tools/run_quad_tb.py`, not exact-replayed. Dispatch msip
  *writes* are included; no program polls msip.
- Racy plain shared load/store (no synchronisation) can
  legitimately diverge from commit-order replay when a load
  samples before a peer store that commits earlier; only
  the SC-fail shape has a serialisation search. Litmus
  covers the racy cases via outcome sets instead.
- Exhaustive interleavings are two-hart litmus only, MP
  modulo poll repetitions; four-hart exhaustive state space
  is not feasible and is covered by seeded delays + replay.
- SB (0,0) TSO-only outcome not yet observed on RTL; the
  suite would classify it correctly if a delay vector hits
  it, but no vector currently does.
- Final RAM compare is the cleaned dump window, not whole
  RAM; dirty lines outside written/cleaned ranges are not
  compared. External write beats are replayed onto the
  initial image and must reproduce the dump.
- Rust emulator multi-hart diffing still not done (emulator
  is single-hart; see docs/MULTIHART-GOLDEN.md emulator
  slice). This slice is RTL-vs-golden.
