# F64 quad-core readiness (23 Dec 2026)

Goal: do as much as possible in simulation/RTL/software before
the Tang Mega 138K arrives (est. 31 Dec 2026 - 7 Jan 2027).
No LUT/Fmax/hardware claim is made anywhere in this slice:
Gowin place-and-route and board bring-up need Jeff + board.

## Already in main before this slice

- Single-core OOO Stage 6 SoC in simulation; LenaOS boots on
  the golden model.
- Inference accelerator `rtl/inference/` (int8 matmul),
  blitter `rtl/blitter/`, quad shared-accelerator arbiter
  `rtl/quad/f64_quad_arbiter.vhd` (6846011).
- SoC integration c5868ab: inference + blitter MMIO/PLIC/DMA/
  command rings, BSP drivers in `bsp/src/lib.rs`.
- Timer/PLIC map already shaped for 4 harts: msip[0..3],
  mtimecmp[0..3], 4 PLIC contexts. Only hart 0 drove pins.

## This slice

1. Core: `HART_ID` generic (default 0, single-core gate
   unchanged); hartid CSR returns it. Store-commit snoop hint
   output; snoop-invalidate input that drops I/D lines and the
   LR reservation, exporting a dirty-line flush for the fabric.
2. SoC: per-hart irq vectors `irq_*_harts(3 downto 0)` for
   msip/mtimecmp/PLIC contexts 0..3; legacy hart-0 pins kept.
3. `rtl/quad/f64_quad_top.vhd`: four cores sharing one SoC
   (hence one inference accelerator + one blitter behind their
   rings), boot-release reset gating per hart, snoop broadcast
   on peer store commit / RAM writeback / DMA write, round-
   robin MMIO arbitration with a conflict counter.
4. `rtl/quad/tb_quad_top.vhd` + `tools/run_quad_tb.py`
   (166-word image, same for all harts): four harts boot
   (hart 0 first, then secondaries), read distinct hartids,
   use private stacks/result slots, synchronise through RAM
   mailboxes + msip IPI (sip SS polled, cleared inside the
   turn section so MMIO stays serialised), turn-sequenced
   AMO counter (one amoadd per hart, each sees the previous
   value), done slots, then hart 0 runs one shared inference
   job (2x3x2, C = 29,0,0,77) and one blitter fill through
   SoC MMIO.  TB_QUAD_TOP PASS checks=20 cycles=648,
   MMIO conflicts = 0, all halted cause 3.
5. Golden model `F64(hart_id=0..3)`; hartid CSR mirrors RTL.
6. BSP SMP helpers (`feature/quad-bsp-smp`, 876ab43) and
   Tang Mega top prep (`feature/tang-mega-top`, 67f93e0) in
   companion worktrees; push blocked on GitHub auth, so all
   three branches are local-only until Jeff/parent auth.

## C2 coherence (23 Dec 2026, feature/coherence-c2)

MESI is wired into the L1s.  Each core (COHERENT generic,
default false so the single-core gate is unchanged) keeps
2-bit MESI state per D-cache line, acquires BusRd/BusRdX/
BusUpgr from the quad-top directory fabric before a fill,
store-commit upgrade or atomic modify, and stalls until
granted.  The fabric serialises one transaction to
completion: share/invalidate snoops to directory sharers/
owner, ack + dirty-flush-land before grant, directory
update, then ownership held until the requester installs
(fill/store/atomic ack) so a pending install cannot be
cancelled into livelock.  Pending speculative requests are
cancelled on pipeline flush with an install-ack release.
Halted harts still snoop-ack/flush.  LR reservation is
lost on invalidate; AMOs serialise through ownership.
DMA is a fifth directory requester: reads share-snoop the
dirty owner, writes invalidate sharers before the DMA
write is allowed to land.  MMIO requesters stall on a
round-robin grant lock instead of dropping;
`mmio_conflicts_o` counts dropped accesses and must stay
zero, `mmio_stalls_o` counts stall cycles.

Software no longer needs CACHE clean/invalidate or fence
for mailbox/turn/done/AMO/DMA handover: the quad TB
program has none in the handover path (one final CACHE
clean lands hart 0's readback copy line in TB RAM for
inspection only) and passes checks=20 cycles=1192 (was
648 pre-C2: coherence serialisation is the cost, measured
in simulation cycles only).  BSP `c2-coherent` is now the
default feature; TLB shootdown is generation-tagged with
bounded wait (docs/SMP-BSP.md).  SoC mtime is prescaled
to its reported 10 MHz from CLK_FREQ_HZ.

## Honest limits

- Directory is direct-mapped (8192 entries) in the quad
  top, not the C1 L2 model (which remains the contract/
  litmus reference, TB 1712 checks).  One transaction at
  a time, no MSHRs/pipelining, blocking grants: correct
  first, bandwidth later.  Clean evictions do not notify
  the directory, so sharer bits can be stale-conservative
  (extra snoops/acks, never stale data).
- External RAM is still multiport combinational in
  simulation; fills have no wait-state handshake for a
  real BRAM/DDR channel yet.
- External RAM is multiport combinational in simulation.
  FPGA needs an arbitrated DDR channel; 4x OOO fit on Tang
  Mega 138K is unproven and probably too big -- 1 OOO +
  3 little remains the fallback shape.
- LenaOS SMP threading/dispatch is not done; BSP helpers
  plus shootdown are the software foothold.
- Quad shape (4xOOO vs 2xOOO vs 1 OOO + 3 little) is
  analysed in docs/QUAD-SHAPE.md with labelled estimates;
  no decision imposed, Gowin PnR decides fit.
- GHDL simulation only.  No synthesis of the quad top was
  attempted (single core already produces a ~346 MB GHDL
  netlist); Tang fit is a Gowin question.

## Next

- Multi-hart golden/emulator diffing (core-level MP/SB/LB
  litmus done: tools/run_quad_litmus.py vs TSO checker).
- LenaOS SMP dispatch foothold on the BSP helpers.
- Memory-port wait states for BRAM/DDR; directory
  pipelining only if measured snoop traffic offends.
- Gowin PnR with Jeff when the board lands: fit, Fmax,
  DDR/HDMI/Ethernet PHY bring-up.
