# f64 — 64-bit successor to the f00 CPU

Bespoke 64-bit out-of-order speculative processor, successor to Jeff
Davies' f00 16-bit CPU (1999): https://github.com/hipparchus2000/f00

Lineage: hand-assembled MK14 hex (1977–78) → f00 16-bit Harvard CPU
with supervisor/user modes (1999) → LenaOS, a complete Rust OS with
its own browser, desktop and local inference engine → f64, designed
so LenaOS can one day run on silicon of its own.

## Status — honest

**Stage 1 in-order core implemented and verified in simulation
(18 Dec 2026).** A 5-stage in-order VHDL pipeline (integer ISA,
supervisor/user, PMP, traps/interrupts, UART MMIO) diffed against the
Python golden model: instruction suite 94/94 implemented mnemonics,
11 directed GHDL programs, 24 randomised programs x 200 instructions
register-exact, hello/fib/hangman transcripts identical in model and
RTL. No caches, no paging/TLB, FP/SIMD/atomics/crypto trap illegal
(Stage 4), multiply/divide combinational in EX. Nothing here has run
on FPGA hardware yet, and no performance claim is made. ISA open
questions are resolved/deferred in docs/DECISIONS.md, flagged for
Jeff's review.

## Staged plan (summary; full proposal in docs/PROPOSAL.md)

0. Verify f00 + golden model — done for control unit, 18 Dec 2026.
1. f64 ISA + 5-stage in-order core — done in simulation; caches next.
2. 2-wide superscalar.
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
- `rtl/` — Stage 1 VHDL core + GHDL testbench (see rtl/README.md)
- `programs/` — hello/fib/hangman assembly + .hex images
- `tools/` — GHDL harness (directed + randomised vs golden model)
- `tests/` — test harness pattern inherited from polished f00

## Licence

See `LICENSE` — pointer to the original OpenIP hardware licence
governing the f00 design; final licence choice is Jeff Davies'.
