# Synthesis status — f64 single-core baseline (19 Dec 2026, DECISIONS #33)

Measured with GHDL 4.1.0 (LLVM backend, `--synth --out=verilog`)
and Yosys 0.33 (`synth_ecp5`), via `tools/synth_check.py`.
ECP5-85 (ULX3S class, ~84k LUT4) is a measuring stick only —
**no board is chosen and nothing is bought**; the board decision
(ULX3S vs Arty A7-100T class vs a cheaper finished 85K-LUT-class
board with SDRAM/HDMI/SD routed) is flagged for Jeff, not made.

## What changed in this refactor (slices 1–3)

1. **Trace ports, no textio in the core.** The commit-trace file
   write was the last simulation construct in `f64_core.vhd`.
   Commits (2 slots/cycle: pc, signed rd, 128-bit value, wide
   flag) and the mispredict/rob_full markers now leave on
   registered trace ports; `tb_f64.vhd` renders them to
   `f64_commit_trace.txt` in the exact old format and intra-cycle
   order, so the golden-model trace-diff gate is unchanged.
2. **Bounded loops + shift-form dynamic reads.** All five `while`
   loops became bounded `for`+`exit`. Dynamic slice *reads*
   (`v((off+i)*8+7 downto (off+i)*8)`) crash GHDL 4.1 `--synth`
   (CONSTRAINT_ERROR, reproduced in isolation); the seven read
   sites (cache-line byte extracts, PTE/chunk/instr fetch,
   writeback chunk, FP sig mask) are now shift+resize/mask,
   semantics identical. Same fix in `bootrom_byte`
   (generator `tools/make_bootrom.py` updated, image unchanged).
3. **Sticky-narrowed FP alignment.** `fp_addsub`/`fp_fma` aligned
   exact 4096-bit mantissas; now align to the larger exponent
   with 160 bits below it (320-bit datapath), truncating the
   smaller operand into a sign-aware sticky. Exact for rounding
   (truncation only when exponents differ by >160, so no
   cancellation reaches the guard bit). Zero-operand shortcuts
   keep subnormal results exact.

Every slice is gated by the existing harness: directed +
randomised commit-trace diff against `golden/f64_model.py`
(93 directed + 8 randomised + 8 paging-randomised + 8
SoC-randomised at `--random 8`).

## Measured synthesis results

| Block | GHDL `--synth` | Yosys `synth_ecp5` |
|---|---|---|
| `f64_soc` | **PASS** — 9.96 MB Verilog netlist; boot ROM inferred as ROM (928×8, replicated per read port), SD/eth/audio buffers as RAM | **not completed** — `synth_ecp5` timed out at 900 s on this shared 1.5-CPU box (~1 GiB RSS, still running); no LUT count claimed |
| `f64_core` | **OOM** — GHDL killed at the 6 GiB cell limit after ~2 min, no netlist. Still OOM with `vec_exec` stubbed out in a scratch copy, so scalar FP/div/sqrt + the variable-array structures alone exceed it. | not reached |


## Honest limits — what "synthesisable" does not yet mean

- **No core netlist, no LUT/FF/BRAM count, no Fmax for the core.**
  The structure is still one clocked process with variable
  arrays: ROB (96 entries), IQ/LSQ (32 each), caches
  (128 sets × 2 ways × 32 B ×2) are registers + muxes, not
  inferred BRAM with synchronous read. Multiply/divide, scalar
  FP (incl. 256-bit FP divide, unrolled 384-bit sqrt) and
  16-lane vector FP are combinational in execute.
- **Next slices, in order:** (a) multi-cycle shared FP/div/sqrt
  unit + lane-serial vector execute (stall the IQ entry like a
  load miss; architectural trace unchanged, cycle counts move);
  (b) decompose caches/ROB/IQ into synchronous-read RAMs and
  registered pipeline stages — this changes hit latency and
  pipeline timing, gated by the same trace-diff; (c) only then
  Yosys+nextpnr place-and-route and a real Fmax on a named part.
- The SoC netlist alone does not make a board image: no DDR/
  SDRAM PHY, HDMI TMDS serialiser, SD/PS2/Ethernet pin-level
  hardware slice, constraints, or bitstream exists yet
  (release procedure steps 2–4).

## Update 20 Dec 2026 (DECISIONS #36, slices 4a-4f)

Multi-cycle slow unit (iterative int/FP div+sqrt, lane-serial
vector, scalar FP via vector lane), lane-B simple-only execute,
cache/BTB tag narrowing, 12-bit seq, dispatch-capture port
reduction, shift/mask store-to-load forwarding, and queued
result broadcast are in, each trace-diff gated (97 directed +
8 randomised + 4 paging + 4 SoC at the final slices).

GHDL `--synth` f64_core no longer OOMs: ~450 MiB peak RSS over
the first 100 s, versus killed at the 6 GiB cell limit after
~2 min before.  Stub profiling (100 s caps) attributed the
largest shares to store-to-load forwarding (956->643 MiB when
removed) and wakeup replication (649->313 MiB when removed);
both are restructured above.  Netlist completion on this shared
1.5-CPU box is slow (the flattened register/mux netlist is
tens of MB); the long-run result is appended here when it
lands.  Still no LUT/FF/BRAM count and no Fmax claimed: caches,
ROB, IQ and LSQ remain variable arrays, not synchronous BRAM.
Next slice is that decomposition (pipelined cache read ports),
then Yosys+nextpnr place-and-route on a named part.  Board
choice is Jeff's; nothing bought.

## Update 20 Dec 2026 (DECISIONS #37, slice 4h)

D-cache data array is now a synchronous-read RAM: `dc_ram`
256 entries x 256 bits, one arbitrated read port (walker /
serial / load / store-commit / dirty-victim, stall-and-retry,
last-write bypass) and one write port applied at a single
assignment site.  GHDL `--synth` notes: found RAM "dc_ram"
256x256 and RAM "core.ic_data_v" 256x256 (I-cache data already
inferred); tag arrays still register/mux ("uses different
widths").  First attempt with multiple call-site RAM writes
flattened dc_ram to a 64-Kibit register; the single-site write
fixed inference.  Synthesis ran 900 s to timeout writing a
346 MB flattened netlist at ~473 MiB RSS observed (no OOM;
shared 1.5-CPU box) — netlist completion and any LUT/FF/BRAM/
Fmax figures await Gowin PnR for the ordered Tang Mega 138K
(GW5AST-LV138PG484A), which needs Jeff.  ROB/IQ/LSQ and tag
arrays remain variable arrays.

## Update 24 Dec 2026 (Gowin OOM slice, feature/gowin-oom)

Gowin Education 1.9.11.03 on Jeff's 16 GiB PC OOMs (SP00019,
~16 s) compiling f64_core(rtl) for the single-OOO Tang top —
front-end elaboration, not fit; GHDL --synth does not OOM.
Full investigation, evidence-ranked suspects and the fix
ladder: docs/GOWIN-OOM.md.  Applied semantics-preserving
fixes: merge_line shift/mask for the three warned dynamic
slice writes, rob_wrap for mod-96, mod_pow2 masks in
vec_step, wrapper tops split one-per-file, minimal-file
build_single.tcl (no quad), and a two-file no-core bring-up
pack (tang_bringup_standalone + build_bringup.tcl).
Harness SELF-TEST PASS (101 directed + randomised) and
check_tang_mega.py PASS.  Gowin re-run is Jeff's/parent's.
