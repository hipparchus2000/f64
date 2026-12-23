# F64 quad shape analysis (23 Dec 2026)

Estimates only, labelled.  No LUT/Fmax claim: Gowin
place-and-route on the Tang Mega 138K (138,240 LUT4,
6,120 Kbit BSRAM, 1GB DDR3) with Jeff decides fit.
Basis: earlier guess one OOO core 40-90k LUT, SoC +
accelerators order 10-30k LUT (rtl/tang_mega/README.md).
Little core (in-order, same coherence port; integer ISA,
FP/SIMD trap illegal) is a guess at 5-15k LUT.

| Shape | Est. LUT (guess) | vs 138k | Notes |
|---|---|---|---|
| 4x OOO | 170-390k | over | Simulation shape today; ASIC/gate-array shape, FPGA probably not |
| 2x OOO | 90-210k | borderline | Only if core lands at low end and SoC trimmed |
| 1 OOO + 3 little | 65-165k | plausible | Masterplan shape; little cores for OS/IO/background, OOO for latency |
| 1 OOO | 50-120k | fits likely | Board bring-up shape |

Performance notes (simulation cycles, not MHz):
- Quad TB 648 cycles pre-C2, 1192 with C2 serialising
  directory: coherence correctness first; pipelining/
  MSHRs are the measured-cost follow-on if needed.
- Shared inference/blitter already amortise across harts;
  DDR bandwidth, not core count, bounds batch-1 inference.
- Shoot 8 fallback 6/4 stands for silicon; FPGA shape is
  a fit question, not an architecture change: same
  coherence port, N instances.

Update 23 Dec pre-Gowin: tang_mega_single_top (1 OOO) and
tang_mega_multi_top (N_HARTS=1/2/4) exist with arbitrated
wait-state BRAM, boot-tested in GHDL.
Update 23 Dec little-core slice: rtl/little/f64_little_core.vhd
exists in simulation (in-order, unified 2 KiB MESI cache, full
integer/privileged/paging/atomics, FP/SIMD trap illegal,
sarch 0x14), selected per hart by f64_quad_top LITTLE_MASK.
Mixed quad TB (mask 1110) 1354 cycles vs 1192 all-OOO and
2137 all-little, same program; directed programs diffed vs
golden, MP/SB/LB litmus with little on each side. LUT/Fmax
still unknown (no PnR); fit decision unchanged.
Recommendation: bring the board up single-OOO, measure
real LUT/Fmax, then try 2xOOO, then little cores if needed.
Decision is Jeff's once PnR numbers exist.
