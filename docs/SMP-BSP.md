# F64 SMP — BSP software contract (quad readiness)

Status: **software ready, hardware not.** The SoC map shapes four
harts; only hart 0 is wired to a core in the golden model, the
emulator and the RTL today. This document is the contract the
coherence/quad RTL slice and LenaOS threading build against, and
an honest list of what still gates real SMP. Nothing here has run
on more than one hart, and nothing here is a hardware claim.

Basis: DECISIONS #17 (timer/PLIC map), #21 (atomics), #26 (boot),
#31/#34 (quad: four cores, ONE shared inference accelerator),
#35 (accel command rings), masterplan §7, COHERENCE-SLICE.md
(MESI/L2, LR/SC reservation on snoop, AMO at L2, IPI + mailbox
boot, SFENCE.VMA + IPI shootdown).

## What the map already shapes

| Resource | Address | Per hart | Wired today |
|---|---|---|---|
| `hartid` CSR | 0xF14 | core id | reads 0 |
| `msip[h]` | 0x1000_1010 + 8h | software/IPI line (SS) | h=0 only |
| `mtimecmp[h]` | 0x1000_1040 + 8h | timer compare (ST) | h=0 only |
| PLIC context c | 0x1000_4000 + 0x40c | enable/threshold/claim (SE) | c=0 only |
| `mtime` | 0x1000_1000 | shared | yes |

Golden model, emulator and assembler symbols (`msip0..3`,
`mtimecmp0..3`, `plic_claim0..3`, …) all carry the four slots;
their interrupt pins OR only slot/context 0. BSP accessors are
bounds-checked: an out-of-map hart/context touches no MMIO
(previously `timer::set_msip(9, …)` would have written into a
neighbouring register).

## BSP API (`bsp/src/smp.rs`, plus per-hart driver spellings)

- `smp::hartid()`, `MAX_HARTS = 4`, `WIRED_HARTS = 1`,
  `hart_layout(h)` — hart 0 keeps the legacy tp/trap/stack
  addresses; harts 1..3 get a 128 KiB stride each in the SMP
  arena at 0x30_0000 (tp, +64 KiB trap stack, +128 KiB stack),
  mailboxes at 0x36_0000. BSP gate layout, not a board ABI.
- Timer: `timer::arm_for/disarm_for/arm_current`, `msip(h)`.
  Trap dispatcher rearms the receiving hart's slot;
  `trap::set_tick_period_for(h, …)`, `TICKS_PER_HART`.
- PLIC: `plic::{enable,set_enable,set_threshold,claim,complete}_for(ctx)`
  and `_current` forms. Context = hart id by convention.
  **Affinity rule:** enable each source in exactly one context.
  Claim/complete stops two harts handling one source at the
  same instant, but the dispatcher's SPSC rings assume one
  producer hart per source.
- IPI: `smp::send_ipi(h)`, `send_ipi_kinds(h, kinds)`,
  `broadcast_ipi(mask, kinds)`, `clear_ipi_current()`. The
  `msip` line is one level bit, so messages are bits in a
  per-hart RAM inbox published (Release) before the `msip`
  store; sends coalesce. Kinds: `RESCHEDULE`, `TLB_SHOOTDOWN`,
  `ACCEL_COMPLETE`, `CALL` (counted placeholder, no function
  table yet). The trap dispatcher clears `msip` *before*
  draining the inbox, so a racing send re-rings and no message
  is lost.
- Locks: `smp::SpinLock<T>` / `SpinLockRaw` (test-and-set on
  core atomics, acquire/release; `lock_irqsave` when a handler
  can take the same lock) and a generation `smp::Barrier`.
  Not reentrant, not fair; a holder must never WFI or wait for
  an IPI from a hart spinning on its lock.
- `smp::init_current()` quiesces only the calling hart's
  sources. `bsp::init()` is hart-0 global init (devices +
  mailbox parking); secondaries must not call it.

## Secondary boot / release protocol

Expectation on RTL/boot ROM, either shape:

1. **Software mailbox (implemented):** secondary harts reach
   the image entry (`bsp/boot.s` `_boot_entry`) with interrupts
   masked — held in reset and released there, or parked by the
   boot ROM and jumped there. The shim branches on `hartid`
   before touching stack/BSS: hart 0 runs the legacy path;
   harts 1..3 set up their layout stack/tp/trap stack and park
   on their mailbox slot, waking on `msip` (sie.SS set, SIE
   clear, so WFI wakes without taking a trap). Out-of-map
   hartids park forever.
2. **Mailbox MMIO (not implemented, COHERENCE-SLICE shape):**
   if RTL prefers holding secondaries in reset, the MMIO must
   provide per-hart entry/arg/stack registers and a release
   bit whose write is ordered after the register writes, plus
   a running/ack readback. The software protocol below maps
   onto it field for field; only the transport changes.

Mailbox slot (64 bytes, fixed RAM at 0x36_0000 + 64h, outside
BSS so hart 0's BSS zero cannot erase a release; layout is ABI
between `boot.s` and `smp::MailboxSlot`):

| Offset | Field | Writer |
|---|---|---|
| +0 | state: 0 EMPTY, 1 PARKED, 2 RELEASED, 3 RUNNING, 4 STOPPED | both |
| +8 | entry PC (4-aligned, non-zero) | hart 0 |
| +16 | arg (passed in a1) | hart 0 |
| +24 | stack top override (0 = layout default, else 16-aligned) | hart 0 |
| +32 | generation (increments per release) | hart 0 |
| +40 | ack_generation (echo on claim) | secondary |
| +48 | magic `0x0031_504d_5334_3646` ("F64SMP1\0") | hart 0 |
| +56 | reserved | — |

Sequence: hart 0 `bsp::init()` parks all slots (magic+PARKED,
cache-cleaned) → `smp::release_secondary(h, entry, arg, stack)`
publishes fields, Release-stores RELEASED, cleans the slot,
fences, rings `msip[h]` → secondary flushes the slot, checks
magic+RELEASED+entry, writes ack_generation + RUNNING, cleans,
fences, clears its `msip`, jumps `entry(hartid, arg)` with
S mode, interrupts masked, gp = heap base, tp/sscratch from its
layout. Hart 0 polls `smp::wait_secondary_ack(h, generation, …)`.
Re-release is refused unless PARKED/STOPPED, and the generation
check means a stale ack cannot satisfy a later wait. RAM at
reset is not architecturally zero on real DDR, hence the magic:
a secondary that starts before hart 0 parks safely on garbage.
The park loop clears `msip`, re-checks the mailbox, then WFIs,
closing the release/clear race. Entry must not return; if it
does, the shim parks the hart (state stays RUNNING — a bug, not
a stop protocol; there is no stop/hot-unplug protocol yet).

Cache rule until coherence lands: writer cleans, reader
flushes. The helpers and the shim already do this, so the
protocol works on a non-coherent bring-up and stays correct
(just over-maintained) under MESI/L2.

## TLB shootdown (stub, labelled)

`smp::shootdown(mask, spins)`: local `SFENCE.VMA`, publish a
generation, IPI `TLB_SHOOTDOWN` to the mask, bounded-wait for
acks; the receiving handler flushes and acks. One initiator at
a time (internal spinlock). Limits, plainly: `SFENCE.VMA` is
flush-all (no VA/ASID operand in the ISA), the BSP sets up no
paging yet, and no second hart has ever acked. Deadlock
contract: targets must be able to take the software interrupt;
on timeout the stale translations are still live and the
caller must not reuse the pages. Pre-coherence the caller must
cache-clean changed PTE lines before calling — SFENCE does not
clean another hart's D-cache. LenaOS's single address space
makes shootdowns rare; it may replace the wait policy.

## Shared inference / blitter queues

One accelerator of each kind serves all harts (#31). Two paths:

- **Shared queue (the quad path):** `accel::SharedQueue` wraps
  one device command ring; any hart submits, a spinlock
  serialises tail allocation + doorbell, each job gets a
  sequence number echoed in its completion word (a reused slot
  cannot be mistaken for the previous job). Typed helpers
  `inference::submit_matmul/poll_matmul` and
  `blitter::submit_blit/poll_blit` do the cache maintenance.
  Initialise once on hart 0 before releasing submitters.
- **Direct registers:** `matmul_poll_locked` / `blit_poll_locked`
  serialise the legacy direct path across harts. Do not mix
  direct and ring use on one device.

Cache contract (DMA is not D-cache coherent, maintenance is
per-hart): the hart that produced input buffers cleans them
before submit — the typed helpers clean on the submitting
hart, sufficient only if it also produced the inputs or
coherence has landed. The consuming hart flushes outputs after
completion (typed `poll_*` does). Completion is by polling the
ticket, or PLIC IRQ 9/10 taken on exactly one hart (affinity),
whose handler counts/clears the sticky and may
`accel::SharedQueue::wake_waiters(mask)` to IPI submitters
parked in WFI; waiters re-poll — the IRQ never says which
ticket finished. Full ring returns `SubmitError::Full`
(size−1 jobs outstanding); backpressure policy is the caller's.

## Verification done (this slice)

- `cargo check` + `cargo test` in `bsp/` (host): 12 unit tests —
  layout separation/legacy preservation, spinlock exclusion and
  contended counter (host threads), barrier generations, IPI
  inbox coalescing, shootdown accounting, mailbox
  release/claim/ack validation, per-hart MMIO addresses,
  descriptor seq/completion decode. Host atomics are x86, not
  F64 LR/SC — logic proof, not ISA proof.
- `python3 bsp/tests/smp_boot_check.py`: assembles `boot.s`
  with the golden assembler, executes hart-0 and secondary
  paths on the golden model with `hartid` forced (park →
  release → entry args/stack/tp, ack, msip clear, bad-magic
  and out-of-map parking), and cross-checks asm literals
  against the Rust constants. 38 checks. Single-core model:
  proves shim logic, not concurrent harts; `msip[1..3]` do not
  raise SS in the model, so the park loop polls through WFI.
- Not done: toolchain gate image run (hello-bsp), RTL, FPGA,
  LenaOS. The shim change is two instructions on the hart-0
  path (`csrr hartid; bnez`) plus unreachable secondary code,
  but the gate should still be re-run before this is called
  verified on the usual basis. BSP consumers with their own
  shim must add the new symbols (`f64_fence`, `f64_fence_i`,
  `f64_sfence_vma`, `f64_cache_invalidate`) or linking fails.

## Remaining gates to real SMP

1. **Coherence RTL** (C1/C2): MESI L1s + shared L2 coherence
   point, LR/SC reservation lost on snoop invalidate, AMOs
   serialised at L2, DMA through L2 or documented per device.
   Locks/barrier/inbox correctness across harts depends on it.
2. **Quad SoC RTL**: replicate cores, wire `hartid`,
   `msip/mtimecmp[1..3]` and PLIC contexts 1..3 to real pins,
   secondary reset/release (software-mailbox entry above or
   mailbox MMIO), per-hart WFI clock gating.
3. **Golden model + emulator multi-hart**: today both are
   single-core with shaped registers; SMP litmus/commit-trace
   diffing needs a multi-hart reference (TSO outcomes, lock
   handover, shootdown, queue ping-pong).
4. **Boot ROM**: decide who parks/releases secondaries and
   what a0..a3 mean per hart; today it loads one image and
   jumps hart 0 only.
5. **LenaOS**: scheduler/affinity, per-hart stacks beyond the
   BSP arena, PLIC source affinity policy, shootdown caller,
   accel queue ownership/backpressure, stop protocol if wanted.
6. **Shape decision** (Jeff's, still open): 1 OOO + 3 little
   vs symmetric; shoot 8, fallback 6/4 — the map shapes 4, so
   8 widens msip/mtimecmp/PLIC contexts and `MAX_HARTS`.
