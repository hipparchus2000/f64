# f64 — 64-bit successor to the f00 CPU

Bespoke 64-bit out-of-order speculative processor, successor to Jeff
Davies' f00 16-bit CPU (1999): https://github.com/hipparchus2000/f00

Lineage: hand-assembled MK14 hex (1977–78) → f00 16-bit Harvard CPU
with supervisor/user modes (1999) → LenaOS, a complete Rust OS with
its own browser, desktop and local inference engine → f64, designed
so LenaOS can one day run on silicon of its own.

## Status — honest

**Stage 5 paging/TLB on the Stage 4b SIMD + Stage 3 single-core
out-of-order core, implemented and verified in simulation
(18 Dec 2026).** Sv39-style paging: `ptbr` mode/ASID/root,
39-bit canonical VA, 3-level page tables (4 KiB / 2 MiB /
1 GiB pages), split 16-entry I/D TLBs (round-robin, ASID/G
tagged, `SFENCE.VMA` flush-all, no install on a faulting
translation), U/SUM/MXR permission rules, A/D fault-to-OS,
PMP checked on the physical address after translation
(DECISIONS #16).
Masked 128-bit vector registers (lane arithmetic i8/i16/i32/i64
and f32/f64, VFMA, VDOT.S8/VDOT_U8S8 int8 dot product
accumulating into i32 lanes, saturating/widening/narrowing
second rank, shuffle, zip/unzip, broadcast/splat, compare-to-mask
with k0–k7 mask registers, masked VLD/VST, VS lazy-save gating;
DECISIONS #15) on top of Stage 4a scalar IEEE 754 binary32 +
binary64 FP (loads/stores, arithmetic, FMA,
sqrt, compare, min/max, sign-inject, saturating conversions, bit
moves, FCLASS; all five rounding modes plus dynamic, fcsr flags,
optional FTZ, f32 NaN-boxing, FS lazy-save gating), in the golden
model, assembler and RTL, on the 2-wide OOO speculative
VHDL core (integer ISA, supervisor/user, PMP, precise
traps/interrupts, UART MMIO) with split 8 KiB I/D caches: ROB-as-rename (RAT to ROB tag,
architectural file written at commit, WAW/WAR eliminated), 96-entry
ROB with in-order commit up to 2/cycle, unified 32-entry issue queue
with wakeup broadcast and oldest-ready select (full lane + simple-ALU
lane, no pairing restrictions), 32-entry LSQ (loads bypass older
stores to other addresses, store-to-load forwarding, stores write
only at commit, MMIO serialised at commit), and a 64-entry BTB +
512-entry gshare branch predictor with mispredict flush and RAT
rebuild; the v register file gets a second rename table and the
mask file a third, vector/FP ops issue on the full lane over a
128-bit ROB/IQ/LSQ datapath, and fcsr flags/FS/VS-Dirty update
only at commit, so traps are precise and wrong-path work is
invisible. Diffed against the Python golden model: model self-test
490 checks, assembler 87, instruction suite 255 checks, 51
directed GHDL programs (including 5 FP-specific, 6 SIMD-specific
and 10 paging-specific: basic alias, faults, user/SUM, TLB/ASID,
PMP+cache+vector, fetch alias, interrupt in alias space,
superpage + DTLB eviction, walker PMP, CACHE invalidate by VA),
randomised integer+FP+SIMD programs
compared register-exact **and commit-trace-exact** (PC/rd/value per
commit, v writes as rd = 32+vd with the 128-bit value, mask writes
as rd = 64+kd, fcsr read back): 24 programs /
6,933 commits in the standard suite, plus 8 randomised paging
programs / 4,604 commits commit-trace-exact.
hello/fib/hangman transcripts identical in model and RTL, cycle
counts unchanged by Stage 4b (testbench RAM is zero-latency;
indicative only): hello 239, fib 357, hangman 2,637-3,137. Atomics/crypto trap illegal,
multiply/divide, FP and SIMD combinational in execute
(exact-integer behavioural datapath; pipelined units are
FPGA-stage work),
cache-miss handling
blocking for the memory port (ALU/dispatch/commit continue during
fills), simulation-grade structure with no synthesis/timing/FPGA
run yet. ISA open questions and design choices are in
docs/DECISIONS.md, flagged for Jeff's review.

## Staged plan (summary; full proposal in docs/PROPOSAL.md)

0. Verify f00 + golden model — done for control unit, 18 Dec 2026.
1. f64 ISA + 5-stage in-order core — done in simulation.
   1.5. Split I/D caches — done in simulation, 18 Dec 2026.
2. 2-wide superscalar — done in simulation, 18 Dec 2026.
3. Out-of-order: rename, ROB, speculative load, branch prediction,
   precise in-order commit — done in simulation, 18 Dec 2026.
4a. Scalar IEEE FP (f32+f64) — done in simulation, 18 Dec 2026.
   4b. 128-bit SIMD with int8 dot product (local inference) — done
       in simulation, 18 Dec 2026.
5. Paging/MMU/TLB — done in simulation, 18 Dec 2026.
6. SoC: DDR, UART, framebuffer/HDMI, SD, Ethernet; boot LenaOS.
7. Rust via Cranelift backend first, LLVM later; LenaOS port.

FPGA first (Arty A7-100T class). ASIC — in Jeff's usage,
metallisation-only/gate-array — and custom silicon costed in the
proposal; speed ladder FPGA < ASIC < custom silicon.

## Layout

- `docs/PROPOSAL.md` — f00/64 proposal (architecture, costing, ladder)
- `docs/F64-ISA.md` — ISA definition draft
- `docs/ARCHITECTURE.md` — architecture diagram (Stage 5)
- `golden/` — Python golden model + assembler, self-tested
- `rtl/` — VHDL core (out-of-order + caches + FP + SIMD + paging) + GHDL testbench (see rtl/README.md)
- `programs/` — hello/fib/hangman assembly + .hex images
- `tools/` — GHDL harness (directed + randomised vs golden model)
- `tests/` — test harness pattern inherited from polished f00

## Licence

See `LICENSE` — pointer to the original OpenIP hardware licence
governing the f00 design; final licence choice is Jeff Davies'.
