# f64 architecture diagram

![f64 architecture](f64-architecture.svg)

Single-core out-of-order processor at Stage 5 (paging/TLB),
18 Dec 2026, plus the Stage 6a/6b SoC simulation slices
(19 Dec 2026: timer/RTC, GPIO, PLIC-like interrupt controller,
boot ROM and SD-over-SPI controller with a
512-byte sector buffer window behind the committed-MMIO bus,
`rtl/f64_soc.vhd`, DECISIONS #17/#19, PS/2 #20, DDR #24,
display #25, boot ROM image/reset vector #26) and LR/SC/AMO
atomics serialised at commit (DECISIONS #21; diagram still shows
the Stage 5 core).
Simulation-verified against the Python golden model; no
synthesis, timing closure or FPGA run yet.

How to read it: instructions flow left to right across the top —
2-wide fetch with BTB/gshare prediction, decode and rename through
three rename tables (GPR, vector/FP, mask) into a 96-entry reorder
buffer (ROB-as-rename; architectural register file written only at
in-order commit, 2 per cycle, which makes traps precise). The
unified 32-entry issue queue wakes on result broadcast and selects
oldest-ready into a full lane (integer, branch, scalar FP, 128-bit
SIMD with VDOT) and a simple-ALU lane. Memory goes through the
32-entry load/store queue (loads bypass older stores, store-to-load
forwarding, stores and MMIO side effects only at commit), then
Sv39-style translation (split 16-entry I/D TLBs) and PMP checked on
the physical address, into split 8 KiB I/D caches.

Honest limits: multiply/divide, FP and SIMD combinational in
execute; one blocking cache fill/writeback FSM, no miss-under-miss;
serialising instructions (incl. atomics) drain at the commit
head; crypto traps illegal. Dashed boxes are the masterplan spine, not built:
P2 inference accelerator, P3 blitter (order swapped by Jeff,
19 Dec 2026), P4 four cores later,
Stage 6 SoC. See `F64-ISA.md`, `DECISIONS.md`, `F64-MASTERPLAN.md`.
