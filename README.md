# f64 — 64-bit successor to the f00 CPU

Bespoke 64-bit out-of-order speculative processor, successor to Jeff
Davies' f00 16-bit CPU (1999): https://github.com/hipparchus2000/f00

Lineage: hand-assembled MK14 hex (1977–78) → f00 16-bit Harvard CPU
with supervisor/user modes (1999) → LenaOS, a complete Rust OS with
its own browser, desktop and local inference engine → f64, designed
so LenaOS can one day run on silicon of its own.

## Status — honest

**Stage 3 single-core out-of-order core implemented and verified in
simulation (18 Dec 2026).** A 2-wide OOO speculative VHDL core
(integer ISA, supervisor/user, PMP, precise traps/interrupts, UART
MMIO) with split 8 KiB I/D caches: ROB-as-rename (RAT to ROB tag,
architectural file written at commit, WAW/WAR eliminated), 96-entry
ROB with in-order commit up to 2/cycle, unified 32-entry issue queue
with wakeup broadcast and oldest-ready select (full lane + simple-ALU
lane, no pairing restrictions), 32-entry LSQ (loads bypass older
stores to other addresses, store-to-load forwarding, stores write
only at commit, MMIO serialised at commit), and a 64-entry BTB +
512-entry gshare branch predictor with mispredict flush and RAT
rebuild. Diffed against the Python golden model: instruction suite
94/94 implemented mnemonics, 30 directed GHDL programs (21 from
Stages 1-2 plus 9 OOO-specific), and randomised programs compared
register-exact **and commit-trace-exact** (PC/rd/value per commit vs
the model stepping): 24 programs / 5,347 commits in the standard
suite, 48 / 10,657 also run clean. hello/fib/hangman transcripts
identical in model and RTL. Simulation cycle counts vs Stage 2
(testbench RAM is zero-latency; indicative only): hello 448→239,
fib 636→357, hangman 4,946-6,106→2,637-3,137 (IPC 1.20-1.37). No
paging/TLB yet, FP/SIMD/atomics/crypto trap illegal (Stage 4),
multiply/divide combinational in execute, cache-miss handling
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
4. IEEE FP + 128-bit SIMD with int8 dot product (local inference).
5. Supervisor/user, MMU/TLB, interrupts.
6. SoC: DDR, UART, framebuffer/HDMI, SD, Ethernet; boot LenaOS.
7. Rust via Cranelift backend first, LLVM later; LenaOS port.

FPGA first (Arty A7-100T class). ASIC — in Jeff's usage,
metallisation-only/gate-array — and custom silicon costed in the
proposal; speed ladder FPGA < ASIC < custom silicon.

## Layout

- `docs/PROPOSAL.md` — f00/64 proposal (architecture, costing, ladder)
- `docs/F64-ISA.md` — ISA definition draft
- `golden/` — Python golden model + assembler skeleton, self-tested
- `rtl/` — Stage 3 VHDL core (out-of-order + caches) + GHDL testbench (see rtl/README.md)
- `programs/` — hello/fib/hangman assembly + .hex images
- `tools/` — GHDL harness (directed + randomised vs golden model)
- `tests/` — test harness pattern inherited from polished f00

## Licence

See `LICENSE` — pointer to the original OpenIP hardware licence
governing the f00 design; final licence choice is Jeff Davies'.
