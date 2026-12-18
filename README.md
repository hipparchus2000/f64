# f64 — 64-bit successor to the f00 CPU

Bespoke 64-bit out-of-order speculative processor, successor to Jeff
Davies' f00 16-bit CPU (1999): https://github.com/hipparchus2000/f00

Lineage: hand-assembled MK14 hex (1977–78) → f00 16-bit Harvard CPU
with supervisor/user modes (1999) → LenaOS, a complete Rust OS with
its own browser, desktop and local inference engine → f64, designed
so LenaOS can one day run on silicon of its own.

## Status — honest

**Stage 2 2-wide superscalar core implemented and verified in
simulation (18 Dec 2026).** A 5-stage in-order VHDL pipeline
(integer ISA, supervisor/user, PMP, traps/interrupts, UART MMIO) with
split 8 KiB I/D caches (Stage 1.5) and dual issue: slot 0 is the
full datapath, slot 1 a simple-ALU lane; conservative pairing (no
RAW/WAW in a pair, control/SYSTEM/CSR/CACHE issue alone, at most one
memory op per cycle), precise traps/interrupts flush the pair.
Diffed against the Python golden model: instruction suite 94/94
implemented mnemonics, 21 directed GHDL programs (incl. dual-issue
pairing and trap-flushes-partner), 24 randomised programs x 200
instructions register-exact in the standard suite (48 x 200 also run
clean), hello/fib/hangman transcripts identical in model and RTL.
Simulation cycle counts vs Stage 1.5 single-issue (testbench RAM is
zero-latency; indicative only): hello 482→448, fib 717→636,
hangman 5,322–6,586→4,946–6,106. No paging/TLB yet, FP/SIMD/
atomics/crypto trap illegal (Stage 4), multiply/divide combinational
in EX, cache miss handling blocking/whole-pipeline, no branch
prediction. Nothing here has run on FPGA hardware yet. ISA open
questions and design choices are in docs/DECISIONS.md, flagged for
Jeff's review.

## Staged plan (summary; full proposal in docs/PROPOSAL.md)

0. Verify f00 + golden model — done for control unit, 18 Dec 2026.
1. f64 ISA + 5-stage in-order core — done in simulation.
   1.5. Split I/D caches — done in simulation, 18 Dec 2026.
2. 2-wide superscalar — done in simulation, 18 Dec 2026.
3. Out-of-order: rename, ROB, speculative load, branch prediction,
   precise in-order commit.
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
- `rtl/` — Stage 2 VHDL core (dual issue + caches) + GHDL testbench (see rtl/README.md)
- `programs/` — hello/fib/hangman assembly + .hex images
- `tools/` — GHDL harness (directed + randomised vs golden model)
- `tests/` — test harness pattern inherited from polished f00

## Licence

See `LICENSE` — pointer to the original OpenIP hardware licence
governing the f00 design; final licence choice is Jeff Davies'.
