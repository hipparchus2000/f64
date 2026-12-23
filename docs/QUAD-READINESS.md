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

## Software handover protocol (until C2)

A store commit broadcasts a snoop-invalidate, but the data
may still be dirty in the writer's D-cache: peers filling
from RAM would read stale.  Writer must CACHE clean the
line (and fence) before signalling through mailbox/turn/
done slots; the quad TB does exactly this and deadlocks
without it (mailbox never seen).  Readers polling a slot
rely on the snoop invalidate to drop their stale line.

## Honest limits

- This is not finished MESI coherence. The C1 L2 directory
  (`rtl/coherence/`, TB 1712 checks) is not yet wired into
  the L1s; the quad top broadcasts invalidates and exports
  dirty flushes, and software must still CACHE clean/
  invalidate + barrier around shared-data handover. Atomics
  across harts are not yet coherent; use MMIO mailbox/lock
  or single-hart atomics in this slice.
- MMIO: one SoC bus. Simultaneous MMIO from >1 hart drops
  the losers and increments `mmio_conflicts_o`; quad software
  serialises MMIO until a stalling memory port exists.
- External RAM is multiport combinational in simulation.
  FPGA needs an arbitrated DDR channel; 4x OOO fit on Tang
  Mega 138K is unproven and probably too big -- 1 OOO +
  3 little remains the fallback shape.
- LenaOS SMP threading/dispatch is not done; BSP helpers are
  the software foothold.
- GHDL simulation only.  No synthesis of the quad top was
  attempted (single core already produces a ~346 MB GHDL
  netlist); Tang fit is a Gowin question.

## Next

- C2: wire L1s to the coherence contract with a stalling
  memory port, MESI bits in D-tags, I-cache snoop, DMA
  coherence, TLB shootdown via IPI.
- Quad litmus tests (MP/SB/LB) at core level vs TSO.
- Gowin PnR with Jeff when the board lands: fit, Fmax,
  DDR/HDMI/Ethernet PHY bring-up.
