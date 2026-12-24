# Gowin synthesis OOM on f64_core — investigation (24 Dec 2026)

Symptom (Jeff's PC, Gowin Education 1.9.11.03, 16 GiB RAM):
synthesis of the single-OOO Tang Mega top fails 3x after ~16 s
with SP00019 out of memory compiling `f64_core(rtl)`, with
variable-slice warnings at f64_core.vhd lines 4007/4058/5539.
Other Gowin instances (~1.8 GiB each) were closed before the
runs.  VHDL only, per Jeff — no Verilog conversion.

## Root-cause hypothesis (evidence-ranked)

This is a Gowin **front-end elaboration** blow-up, not a fit
problem: it dies in ~16 s compiling the architecture, before
mapping/PnR.  The same core passes GHDL 4.1 `--synth` without
OOM (~473 MiB peak observed 20 Dec; netlist emission is the
slow part, 346 MB flattened at 900 s timeout — rtl/SYNTHESIS.md).
So the RTL is synthesisable in principle; Gowin's VHDL compiler
expands some construct(s) far less efficiently.  Ranked suspects:

1. **One giant clocked process, variable arrays of records.**
   `core : process(clk)` is ~3,900 lines holding all state in
   variables: ROB 96 entries (~64 Kibit), IQ 32 (~14 Kibit),
   LSQ 32 (~7.5 Kibit), I-cache data 128x2x256 (64 Kibit),
   tags/BTB/PHT/TLBs/regfiles — ~200 Kibit of state before the
   D-cache RAM.  There are ~100 indexed `rob_v(...)` references,
   ~83 `iq_v(...)`, ~36 `lsq_v(...)`, most with dynamic indices
   (head/tail/candidate), plus 45 procedures capturing that
   state, inlined at every call site.  Each dynamic access to a
   96-entry record array is a wide crossbar; a front end that
   materialises the full symbolic next-state function per
   variable before sharing/optimisation can blow up
   superlinearly.  This is the most likely main term and the
   hardest to fix cheaply (see ladder below).
2. **Project file list drags in the quad.**  `build.tcl` added
   `f64_quad_top.vhd` (instantiates four cores) and
   `tang_mega_top.vhd` itself contained the multi wrapper
   instantiating the quad — so even a single/bring-up project
   made Gowin compile quad-reachable code.  Gowin compiles
   every file in the project, reachable or not.
3. **The three warned variable slice writes** (SC, AMO, store
   commit): byte writes at a runtime offset into a 256-bit
   line, unrolled 8/8/16x.  Logically a 32-way byte mux each —
   not huge — but exactly the construct Gowin flagged, and
   dynamic part-selects are a known weak spot in VHDL front
   ends (GHDL crashed on the read form, DECISIONS #33).
4. **Non-power-of-two `mod`.**  `(head+i) mod ROB_N` (96) at 14
   sites, several inside 96-iteration unrolled loops
   (rebuild_rat, flush_younger, store-forward scan, TSO scan):
   each `mod 96` is a divider circuit unless the tool proves
   the bound.  Likewise `mod lanes` / `mod ebits` (variable
   modulus) and `lanes := 128 / ebits` in vec_step.
5. **I-cache data as a process variable** (`ic_data_v`,
   128x2x256, one write site, one read site).  GHDL infers RAM;
   if Gowin does not, that is 64 Kibit of registers plus muxes
   inside the giant process.  D-cache data already got the
   signal-RAM treatment (DECISIONS #36); I-cache did not.

Not suspects: generate unrolling (none in the core), huge
constant arrays (boot ROM is in the SoC/package, inferred ROM),
combinational FP/divide (already multi-cycle, #36).

## Fixes applied on feature/gowin-oom (semantics-preserving)

- `merge_line()` shift/mask helper replaces all three dynamic
  slice writes (same treatment dynamic reads got in #33).
  Bytes past the line end are dropped by the shift; the old
  form was out-of-range there and alignment rules already keep
  accesses inside the line.
- `rob_wrap()` conditional subtract replaces all 14
  `(x) mod ROB_N` (every site has x < 192, so exact).
- `mod_pow2()` mask replaces `mod lanes`/`mod ebits`;
  `lanes` set by the same case that sets `ebits` (no divider).
- Wrappers split one-per-file (`tang_mega_bringup_top.vhd`,
  `tang_mega_single_top.vhd`, `tang_mega_multi_top.vhd`) so a
  project only compiles the top it builds.
- `gowin/build_single.tcl`: minimal file list, no quad files.
- **Bring-up fallback pack**: `tang_bringup_standalone.vhd`
  (banner/echo/heartbeat/button LEDs, same ports/pins) +
  `gowin/build_bringup.tcl` whose project is exactly two VHDL
  files (tang_uart + standalone top) + minimal .cst/.sdc.
  No core/SoC/quad file is present, so it cannot OOM on them.

Verification (this box, GHDL): core harness SELF-TEST PASS
(101 directed + 4 randomised + 2 paging + 2 SoC, trace-diff vs
golden); `check_tang_mega.py` PASS including single/multi TBs,
new standalone TB (banner/echo/heartbeat/buttons) and GHDL
`--synth` of the standalone top from its exact 2-file list.
No Gowin run was done here (Jeff's PC, sequential).

## Next Gowin steps for Jeff / parent (in order)

Close all other Gowin windows first (16 GiB).  Then, from
`rtl/tang_mega/gowin/` on branch `feature/gowin-oom`:

1. Bring-up pack (proves board/clock/UART regardless of core):
   `DEVICE_VERSION=<B|C from chip marking> gw_sh build_bringup.tcl`
   Expect synthesis+PnR in well under a minute.  Program SRAM,
   expect `F64 TANG BRINGUP` banner, echo, LED[0] ~1 Hz.
2. Single core, minimal project:
   `DEVICE_VERSION=<B|C> gw_sh build_single.tcl`
   Watch: does it get past `f64_core(rtl)` compilation, how
   long, peak RAM, and are the 4007/4058/5539 warnings gone?
   Send the full synthesis log either way — the last entity
   compiled and any RAM-inference notes (dc_ram, ic_data)
   discriminate suspect 1 vs 5.

## If single still OOMs (ladder, cheapest first)

a. I-cache data to signal RAM with last-write bypass, mirroring
   dc_ram (suspect 5).  Fetch read timing must be preserved —
   fill-write/fetch-read same-cycle visibility is the trap.
b. Shrink-for-fit generics trial (ROB 96->48, IQ/LSQ 32->16,
   caches 128->64 sets) as a *diagnostic*: if OOM scales away,
   suspect 1 is confirmed and the decomposition below is the
   real fix; performance counters/trace gate must be re-run.
c. Decompose ROB/IQ/LSQ into synchronous-read RAMs / split the
   mega-process into pipeline-stage processes with registered
   interfaces.  This is the known next synthesis slice
   (rtl/SYNTHESIS.md) — a design change, not a tweak; needs
   Jeff's go-ahead and the full trace-diff gate.
d. Gowin options to try before (c), if the IDE exposes them:
   synthesis effort/memory options and FSM/RAM inference
   pragmas per the 1.9.11.03 docs — check the manual rather
   than guessing option names in Tcl.

## Run 24 Dec 2026 (SDC fix + IDE .gprj route)

SDC brace fix pushed to feature/gowin-oom (0a73d2a). The
build_*.tcl create_project route fails in the IDE Tcl console
with PJ0002 "No target device in this project" (device_version
applied, pn empty), so IDE project files were added:
f64_bringup_138b.gprj / f64_single_138b.gprj + options_*.tcl
(device B provisional, GW5AST-LV138PG484AC1/I0). Open .gprj,
source options, Run All. Gowin closed between runs.

Bring-up: synthesis + PnR + bitstream PASS. Logic 525/138240
(487 LUT, 38 ALU), registers 362, CLS 349, BSRAM/DSP 0,
clk_in Fmax 130.943 MHz vs 50 constraint, setup/hold TNS
0.000, 0 violated endpoints, .fs 34,690,867 bytes, PR1014
clock-routing warning only. SDC TA2000 gone. Not programmed.

Single-OOO: synthesis OOM again, SP00019 in f64_core(rtl)
after ~21 s of processing. Discriminators: dc_ram AND
ic_data_v both RAM-extracted (suspect 5 dead); the three
variable-slice warnings (4007/4058/5539) are gone; remaining
warnings 40x EX4149 to_integer overflow notes in f64_soc
plus 1x EX1998 undriven acc_stage_r bit. So suspect 1
(giant clocked process, variable record arrays) stands.
Next: ladder (b) shrink-for-fit diagnostic generics, then
(c) decomposition, per above. No LUT/Fmax/fit claim.
