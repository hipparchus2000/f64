# f64 — 64-bit successor to the f00 CPU

**[LenaOS Team showcase — everything playable in the browser](https://hipparchus2000.github.io/)**

**Support LenaOS Team:** [Ko-fi — one-off £1](https://ko-fi.com/lenaosteam) · [Patreon — £5, £15 or £100 a month](https://www.patreon.com/c/LenaOSTeam)

Bespoke 64-bit out-of-order speculative processor, successor to Jeff
Davies' f00 16-bit CPU (1999): https://github.com/hipparchus2000/f00

Lineage: hand-assembled MK14 hex (1977–78) → f00 16-bit Harvard CPU
with supervisor/user modes (1999) → LenaOS, a complete Rust OS with
its own browser, desktop and local inference engine → f64, designed
so LenaOS can one day run on silicon of its own.

## Status — honest

**LR/SC/AMO atomics + Stage 6c PS/2 keyboard/mouse + 6b SD-over-SPI
on the Stage 6a SoC + Stage 5 paging/TLB + Stage 4b SIMD + Stage 3
single-core out-of-order core, implemented and verified in
simulation (19 Dec 2026).** Atomics (DECISIONS #21, flagged for
Jeff): LR/SC/AMO .W/.D with acquire/release bits, 32-byte
physical reservation granule with deterministic invalidation
(same-line store/AMO, SC attempt, CACHE invalidate/flush,
trap/interrupt entry, ERET; no spurious SC failure), TSO with
plain AMOs sequentially consistent, RAM-only (MMIO
access-faults), serialised at the commit head in the RTL (full
barrier), `sarch` = 0x1017 — the gate before Cranelift `alloc`
in Jeff's sequence (atomics → alloc → BSP → Stage 6 → LenaOS
compiling, pause before the inference accelerator). PS/2
keyboard/mouse at `0x10006000` (16-byte RX FIFOs,
PLIC sources 4/5, DECISIONS #20) and SD controller at `0x10005000`
(control/status/LBA/IRQ-enable/capacity/clock-divider plus a
512-byte sector buffer window; INIT = CMD0/8/55/41/58/16,
READ = CMD17, WRITE = CMD24 on real SPI pins against a
behavioural card model in the testbench, asynchronous
BUSY/DONE/ERROR completion, PLIC source 3) alongside the
Stage 6a timer/RTC (`mtime`/`mtimecmp`/`msip` per hart, hart 0
wired), GPIO (out/oe/in/IRQ/set/clear), multicore-shaped
PLIC-like external interrupt controller (priorities,
per-context enable/threshold, claim/complete; four contexts
shaped, context 0 wired; sources UART RX + GPIO + SD ready + PS/2 kbd/mouse),
the existing UART and the boot ROM — MMIO
map in DECISIONS #17/#19/#20/#26, flagged for Jeff, simulation only.
Stage 6d (DECISIONS #24): RAM sized 256 MiB DDR-class at 0 with a
read-only DDR discovery stub at `0x10007000` (status/size/base),
sparse simulation storage in model and testbench, `RAM_SIZE_BYTES`
RTL generic (legacy 256 KiB default for directed fault tests);
Stage 6e (DECISIONS
#25): HDMI framebuffer display at `0x10008000` — shadow-latched
mode registers (default 1280x720 XRGB8888, FB 16 MiB; RGB565
also), scanout from physical RAM (not D-cache coherent, software
cache-cleans), vsync sticky + PLIC source 6, frame counter and
FNV-1a frame hash; no TMDS encoding yet (FPGA stage).
Stage 6f (DECISIONS #26): boot ROM image (928 bytes, generated
from `boot/boot.s`) at `0x20000000` — reset vector at its base,
header v2 (magic/version/RAM size/entry/SD image-load info),
loads a checksummed kernel image from SD at fixed LBA 64 into
RAM, cache-cleans + `fence.i`, jumps with boot args in a0–a3;
fallback prints a reason code and parks in WFI.
Stage 6g (DECISIONS #27): Ethernet MAC at `0x10009000` (span
0x1800) — PIO packet windows (TX +0x800, RX +0x1000 read-only,
2048 B each, one frame each way; no descriptor DMA), MAC/link
(100 Mb/s full duplex in simulation)/counters, FCS appended/
verified in hardware, PLIC source 7.
Stage 6h (DECISIONS #28): standalone audio I2S/PCM controller at
`0x1000B000` — circular 2048-byte PIO buffer window, commit/total/
start, 48 kHz S16 stereo default (S16/U8 mono/stereo), silence +
underrun counter on empty, low-watermark/done/underrun/error IRQ,
PLIC source 8; not HDMI audio (FPGA-stage TMDS, Jeff's call).
Stage 6 remainder is complete in simulation.
Stage 8a/8b (DECISIONS #34/#35): inference accelerator (int8
matmul, `0x1000C000`, PLIC 9) and blitter (XRGB8888
fill/copy/alpha, `0x1000D000`, PLIC 10) SoC-integrated —
direct registers + 64-byte command-ring descriptors with
completion writeback, shared round-robin DMA word port to
physical RAM, whole-job validation, golden/emulator parity,
BSP drivers; 1 MAC / 1 pixel per cycle, widening and LenaOS
dispatch next. Sv39-style paging: `ptbr` mode/ASID/root,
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
665 checks, assembler 112, instruction suite 301 checks, 87
directed GHDL programs (including 5 FP-specific, 6 SIMD-specific,
10 paging-specific, 6 atomic-specific and 30 SoC-specific: the 9 Stage 6a programs
plus 10 SD programs plus 4 PS/2 programs (kbd/mouse pop+TX,
overflow/W1C/reset, PLIC sources 4/5, MMIO faults) — INIT/CMD17 pattern read, CMD24
write/readback, error paths, empty slot, PLIC source-3
interrupt, poll/BUSY, wrong-path MMIO, paging-mapped MMIO,
MMIO faults, buffer widths),
randomised integer+FP+SIMD+atomic programs
compared register-exact **and commit-trace-exact** (PC/rd/value per
commit, v writes as rd = 32+vd with the 128-bit value, mask writes
as rd = 64+kd, fcsr read back): 24 programs /
7,131 commits in the standard suite, plus 8 randomised paging
programs / 4,396 commits and 8 randomised SoC programs / 4,371
commits commit-trace-exact (SoC random subset is deterministic:
no `mtime` reads, interrupts masked, SD commands followed by a
timer/WFI settle so BUSY duration is never observed).
hello/fib/hangman transcripts identical in model and RTL, cycle
counts (testbench RAM is zero-latency; indicative only; +1/+4 vs
Stage 5 from the MMIO-completion commit rule, DECISIONS #17):
hello 240, fib 357, hangman 2,641-3,137. Crypto traps illegal,
multiply/divide, FP and SIMD combinational in execute
(exact-integer behavioural datapath; pipelined units are
FPGA-stage work),
cache-miss handling
blocking for the memory port (ALU/dispatch/commit continue during
fills), simulation-grade structure; synthesisable-core refactor
slices 1-3 landed 19 Dec (trace ports/no textio in core, bounded
loops, shift-form dynamic reads, sticky-narrowed FP alignment;
SoC synthesises under GHDL --synth, core still OOMs GHDL synth
at 6 GiB -- rtl/SYNTHESIS.md, DECISIONS #33), no timing/FPGA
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
   6a. Timer/GPIO/PLIC/boot-ROM header in simulation — done
       19 Dec 2026 (DECISIONS #17).
   6b. SD-over-SPI (INIT/CMD17/CMD24, buffer window, PLIC
       source 3) in simulation — done 19 Dec 2026
       (DECISIONS #19).
   6c. PS/2 keyboard + mouse (16-byte FIFOs, PLIC sources
       4/5) in simulation — done 19 Dec 2026
       (DECISIONS #20).
   6d. DDR/RAM sizing (256 MiB, discovery stub) — done
       19 Dec 2026 (DECISIONS #24).
   6e. HDMI framebuffer display — done 19 Dec 2026
       (DECISIONS #25).
   6f. Boot ROM (reset vector, SD kernel load) — done
       19 Dec 2026 (DECISIONS #26).
   6g. Ethernet MAC (PIO packet windows, PLIC source 7) — done
       19 Dec 2026 (DECISIONS #27).
   6h. Audio I2S/PCM (circular PIO buffer, PLIC source 8) —
       done 19 Dec 2026 (DECISIONS #28). Stage 6 remainder
       complete; LenaOS compiling is next in Jeff's sequence.
7. Rust via Cranelift backend first, LLVM later; LenaOS port.
   Atomics (LR/SC/AMO) done 19 Dec 2026 (DECISIONS #21),
   ahead of `alloc` in Jeff's sequence.
8a. Inference accelerator (int8 matmul) — standalone engine
    done 19 Dec 2026 (DECISIONS #34), SoC-integrated with
    command ring (DECISIONS #35); 32-MAC widening next.
8b. Blitter (fill/copy/alpha) — standalone done 19 Dec 2026
    (DECISIONS #34), SoC-integrated (DECISIONS #35).
    Quad core replication + coherence after LenaOS dispatch.

FPGA first (Arty A7-100T class). ASIC — in Jeff's usage,
metallisation-only/gate-array — and custom silicon costed in the
proposal; speed ladder FPGA < ASIC < custom silicon.

## Layout

- `docs/PROPOSAL.md` — f00/64 proposal (architecture, costing, ladder)
- `docs/F64-ISA.md` — ISA definition draft
- `docs/ARCHITECTURE.md` — architecture diagram (Stage 5)
- `golden/` — Python golden model + assembler, self-tested
- `rtl/` — VHDL core (out-of-order + caches + FP + SIMD + paging) + SoC slice (`f64_soc.vhd`: timer/GPIO/PLIC/boot ROM/SD-over-SPI/PS/2/DDR/display/Ethernet/audio/inference/blitter) + generated boot-ROM package + GHDL testbench with behavioural SD card (see rtl/README.md)
- `boot/` — boot-ROM assembly source (generated image in golden/ + rtl/)
- `programs/` — hello/fib/hangman assembly + .hex images
- `tools/` — GHDL harness (directed + randomised vs golden model) + boot-ROM image generator
- `tests/` — test harness pattern inherited from polished f00

## Licence

See `LICENSE` — pointer to the original OpenIP hardware licence
governing the f00 design; final licence choice is Jeff Davies'.
