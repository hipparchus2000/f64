# rtl/little — in-order little core

`f64_little_core.vhd` is a small in-order hart for the
1 OOO + 3 little shape (`docs/QUAD-SHAPE.md`), simulation slice.
It is port/generic-identical to the OOO `f64_core`, so
`rtl/quad/f64_quad_top.vhd` selects it per hart with
`LITTLE_MASK` (bit h = hart h is little; `1110` = hart 0 OOO +
harts 1–3 little, `0000` default = original OOO quad).

## Design

- One instruction at a time: fetch → execute → translate / line
  access / MMIO / divide → retire. No speculation, prediction,
  rename, ROB, issue queues or LSQ. Precise traps/interrupts and
  TSO fall out of program order.
- Unified direct-mapped 64-line × 32 B MESI cache (2 KiB) for
  fetch and data; FENCE.I is a NOP, self-modifying code is
  coherent by construction.
- Full integer ISA, S/U modes, CSR file, PMP, Sv39-style paging
  (walked per access, no TLB; PTE reads through the coherent
  cache), LR/SC/AMO atomics, CACHE maintenance, SoC MMIO decode
  mirrored from `f64_core`.
- Same C2 coherence handshake as the OOO hart
  (request/grant/install-ack, snoop share/invalidate + dirty
  flush, acked even when halted), same MMIO request/grant stall,
  same wait-state `mem_ready`/`mem_req_*` beat protocol.
  Directory grant is acquired before victim writeback/fill; an
  S→M upgrade snooped away while queued cancels, releases the
  fabric, and retries as a miss.
- Divide/remainder iterate bit-by-bit (≤64 cycles); multiply is
  combinational.

## Honest scope / gated

- **No scalar FP, no 128-bit SIMD.** Opcodes 0x30–0x3D trap
  illegal (cause 2, `stval` = instruction) even with FS/VS
  enabled, so S-mode can migrate/emulate. `sarch` = `0x14`
  (atomics + paging, VLEN 0) vs OOO `0x1017`. Software must pin
  FP/vector work to the OOO hart until a little FP slice lands.
  Crypto traps illegal, as on the OOO core.
- LUT/Fmax **unknown**: cache arrays are process variables
  (registers + muxes if synthesised as-is), no BRAM inference,
  no Gowin place-and-route, no board claim. GHDL `--synth` on
  the little core alone timed out at 600 s with no netlist
  (same flattening failure as the OOO core, `rtl/SYNTHESIS.md`).
  Board-stage work: BRAM cache, pipelined multiplier, timing
  closure.
- MMIO beats held by `mem_ready` beyond the quad grant lock are
  not proven (the quad lock releases on the access cycle, as
  with the OOO hart); RAM fill/writeback wait-states are tested.
- PMP mode 2 follows the golden model (reserved = no match);
  the OOO RTL treats it as NA4 — pre-existing divergence.
- Trap with `stvec = 0` halts with `dbg_cause` set (EBREAK
  included), where the golden model raises to its caller.

## Tests

`python3 tools/run_little_tb.py` (all simulation, GHDL):

- Directed programs vs golden model — regs, full commit trace,
  UART and RAM window diffed: ALU/mul/div edges, load/store
  sizes, CACHE, AMO/LR/SC, CSR, trap/PMP/U-mode, paging,
  UART loop, software + timer interrupt/WFI, seeded-random
  straight-line program, wait-state (`MEM_WAIT_CYCLES=3`) rerun,
  plus TB-only `sarch`/FP-trap checks. RAM window is flushed
  through halted-core snoops before dumping.
- Mixed quad: the `tools/run_quad_tb.py` program (mailbox/IPI
  release, turn-sequenced AMO, shared inference + blitter MMIO,
  no cache clean/fence for handover) at `LITTLE_MASK=14`
  (1 OOO + 3 little), `15` (all little) and `14` with
  wait-states.
- MP/SB/LB litmus at `LITTLE_MASK=1` and `2` (little on each
  side) checked against the TSO allowed sets. One interleaving
  per run; forbidden outcomes fail, unseen ones are not claimed.
