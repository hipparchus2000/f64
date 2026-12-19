# f64 masterplan — from dual-issue core to LenaOS on Jeff's own silicon

*18 December 2026, updated 19 December 2026 (Jeff: inference
accelerator before blitter — see DECISIONS #18). Written at Jeff's request: "in the roadmap for F64
maybe we think multicore and GPU bits and bobs what do you think?
put together a masterplan". This document supersedes the staging in
`docs/PROPOSAL.md` where they differ, and extends it with multicore
(Stage 7), graphics/compute acceleration (Stage 8) and the honest
ordering of everything else. The proposal remains the record for
costing, the bespoke-vs-ARM/RISC-V argument and the implementation
ladder; this is the plan of record for what gets built in what order.*

*Numbers are labelled **measured** (observed in simulation or on
hardware), **specified** (in the ISA) or **estimate** (engineering
judgement from comparable cores). Nothing here has run on FPGA
hardware yet. British English, Jeff's terminology: ASIC means
metallisation-only/gate-array; speed ladder FPGA < ASIC < custom
silicon.*

---

## 1. The opinion, up front

Jeff asked what I think. Here it is, before the detail:

1. **Multicore: yes, but last, and asymmetric.** Jeff's spine
   (§1.1) ends with four cores later; the honest shape is
   1×OOO + 3×little in-order on FPGA (proving coherence first at
   1+1), because four OOO cores will not fit the boards we can
   afford and LenaOS does not need them. UI/browser on the big
   core, inference/network/background on the little ones. Symmetric
   4×OOO is an ASIC-era question, not an FPGA one.
2. **GPU: an inference compute array first, a blitter second, a
   shader GPU never** (on this project, at this scale; order swapped
   by Jeff, 19 Dec 2026 — inference is more important). LenaOS does
   not need programmable shaders; it needs int8 matrix
   multiplication for inference, and cheap compositing, fast
   rectangle fills and blits for the desktop and browser. A
   tile-based matmul accelerator built from the same VDOT lanes as
   the SIMD unit is the honest "GPU bits and bobs" — it doubles as
   the inference engine. A 2D blitter/compositor is a few thousand
   LUTs, still wanted, and follows it. A real shader GPU means a second compiler,
   a second ISA, a driver stack and a verification mountain, to
   accelerate workloads LenaOS barely has. Deliberately not built.
3. **Memory, not core width, is the bottleneck.** At FPGA clocks
   with DDR3/SDRAM behind a simple controller, LenaOS's browser and
   inference will be starved by bandwidth and latency long before
   they are starved by issue width. Every stage decision below is
   subordinate to that fact: caches, prefetch, framebuffer scanout
   cost and weight-streaming dominate. A wider core behind a narrow
   memory system is a sports car in a traffic jam.
4. **The compiler backend is the long pole**, not the RTL. We can
   simulate a core we cannot yet compile LenaOS for, and that is
   where projects like this quietly die. Cranelift work should start
   *in parallel* with Stage 3, not after Stage 6.
5. **Sequence is sacred:** LenaOS 1.0 beta and f00 Tang bring-up
   first (both are Jeff-gated and nearly there), f64 stages in the
   2-hourly background stream, then Jeff's spine (§1.1): single-core
   OOO proven → inference accelerator → blitter → four cores later
   (inference/blitter order swapped by Jeff, 19 Dec 2026).
   A multicore GPU SoC that never boots an OS is a sculpture. One
   core booting LenaOS is a computer.

### 1.1 The spine (Jeff's sequence, adopted)

Jeff, 18 Dec 2026: *"so we do single core OOO first, try that
maybe. Add in blitter etc. Try the Inference accelerator. Then four
core later? something like that?"* Jeff, 19 Dec 2026: *"inference
probably more important than blitter so switch them around in the
list please"* — so P2/P3 below are swapped from the original spine:
inference accelerator first, blitter after, both still behind the
P1 boot gate, four cores still later.

Yes — something exactly like that, with that one swap. This is adopted as the
masterplan's recommended spine, with the supporting stages slotted
between the four headline phases:

| Phase | Headline | What slots in around it | "Try that" exit criterion (measurable proof) |
|---|---|---|---|
| **P1** | **Single-core OOO, prove it** (Stage 3) | Cranelift backend in parallel; FP/SIMD/VDOT + atomics (Stage 4); paging/TLB + SMP-shaped interrupt controller (Stage 5); SoC/DDR/UART/SD/HDMI/Ethernet/PS2 + boot ROM (Stage 6); LenaOS milestones 1–5 | Constrained-random commit-trace identical to golden model over millions of instructions; IPC×Fmax measured vs Stage 2 on same memory system; LenaOS desktop/browser booting on FPGA single-core. No blitter, no accelerator, no second core until this is true |
| **P2** | **Inference accelerator** (Stage 8a int8 matmul block; design may start earlier per §8.3.1) | LenaOS inference dispatch, descriptor validation, VDOT fallback | Measured time-to-first-token and tokens/second vs in-core VDOT and vs Pi 5, published honestly; fallback path still passes tolerance tests with accelerator absent/disabled |
| **P3** | **Blitter / 2D acceleration** (Stage 8b) | LenaOS compositor driver, bit-exact software fallback | Desktop/browser scrolling measurably smoother and CPU utilisation measurably lower at same resolution, bit-exact pixels vs software path, scanout+blitter bandwidth accounted |
| **P4** | **Four-core multicore, later** (Stage 7 grown up) | Coherence (snooping MESI), IPIs, TLB shootdown, LenaOS threading/affinity | TSO litmus tests pass; lock/queue stress on FPGA; inference/background off UI core with measured UI latency improvement; deterministic boot of all cores |

**Rust emulator (Jeff, 19 Dec 2026).** After LenaOS compiles for
f64, port the Python golden model to Rust as a fast functional
emulator — a QEMU-like machine definition with the DECISIONS-map
devices and a framebuffer window once HDMI lands — so LenaOS-on-f64
boots in a window on a PC before FPGA hardware exists. Sequence:
BSP → Stage 6 remainder → LenaOS compiling → **Rust emulator** →
pause before the inference accelerator (unchanged).

**Release targets (Jeff, 19 Dec 2026, DECISIONS #31).** Three
release bundles, separated **by folder in one branch** like the
LenaOS arch arms — shared golden model/assembler/BSP/emulator,
targets diverging only where they must, fixes landing once:
(1) single-core OOO system, current `rtl/`, the always-releasable
baseline; (2) inference target, `rtl/inference/` when built, LLM
accelerator bundle; (3) quad target, `rtl/quad/` when built, four
cores with **one shared inference accelerator** behind a work
queue any core submits to — not 4x, since inference is
weight-bandwidth-bound. No inference/quad implementation until
Jeff says go; pause stands. Packaging is a
LenaOS release variant shipping its own emulator; project home is
Jeff's to settle when built ("i don't mind which project it is
in") — suggested split: emulator core in this repo, packaging in
the LenaOS release. See DECISIONS #23.

**Testing Jeff's sequence honestly — where it holds, where it
needs help:**

- **It holds on ordering.** OOO first is right: it is the core
  everything else attaches to, and proving it single-core keeps the
  bug space one-dimensional. Inference accelerator before blitter
  is Jeff's call (19 Dec 2026): inference is the more important
  LenaOS workload, so the tensor block goes first and teaches the
  DMA/command-ring/completion-interrupt pattern the blitter then
  reuses; the blitter is still wanted, immediately after, for the
  desktop. Multicore last is right:
  coherence bugs on top of an unproven core/SoC would be
  undebuggable, and by P4 the DMA discipline, interrupt controller
  and LenaOS dispatch patterns already exist.
- **Four cores needs a shape decision Jeff has not yet made.**
  Four OOO cores do not fit Arty 100T/ULX3S alongside a SoC (§9,
  estimate). "Four-core later" realistically means **1×OOO +
  3×little in-order** on FPGA (tight, per-demonstration
  configuration, blitter/tensor block possibly shrunk), or
  **4×in-order/superscalar** as a symmetric configuration without
  the big core, or four symmetric cores on a bigger FPGA/ASIC.
  Recommendation: 1+3 asymmetric — UI/browser big, inference,
  network/media and house/background on the three little cores —
  flagged as a decision point (§12). The intermediate step
  1×OOO + 1×little (§7) remains the de-risking move inside P4:
  prove coherence with two cores, then replicate the little core.
  Jumping straight to four makes coherence verification
  four-dimensional on day one.
- **Dependencies that must be designed early even though they land
  late** (the spine fails without these):
  - *Paging before LenaOS sandbox granularity* (Stage 5 in P1):
    LenaOS can boot on PMP, but app sandboxing wants page tables;
    `SFENCE.VMA` semantics frozen in P1 because P4 shootdown
    depends on them.
  - *Interrupt controller SMP-shaped from P1* (§5): per-core timer,
    IPI routing, external interrupt affinity — retrofitting IPIs
    in P4 would mean redesigning P1 infrastructure.
  - *Cache/bus architecture that does not paint multicore into a
    corner:* private L1s + shared L2 as coherence point from the
    first SoC build, even with one core attached; DMA masters
    (inference P2, blitter P3) arbitrated through L2 with the same
    descriptor-validation discipline P4 coherence will assume;
    cache line size, `CACHE` ops and TSO semantics frozen before
    P2, because P2/P3 DMA and P4 coherence both build on them.
  - *Atomics in P1* (Stage 4, single-core verified): LR/SC/AMO
    semantics and forward-progress guarantee proven before
    contention exists.
  - *Accelerator interface designed in P1* (§8.3.1 Option C):
    command ring, descriptor format, capability register and
    permission model specified while VDOT is fresh, even if P2
    RTL lands after the P1 gate — Jeff's "part of it earlier" absorbed into
    the spine without breaking it.
  - *Cranelift in parallel with P1* (§6.3): the spine's headline
    phases are RTL; the compiler is the long pole running beside
    P1, not a phase after it.
- **One reordering I would recommend, small:** within P1, bring
  the SoC/DDR/UART milestone forward using the existing Stage 2
  core (hello UART on FPGA, bandwidth/latency measured) *while*
  OOO is still in simulation. Jeff's spine says OOO first, and it
  stays first as the headline — but de-risking DDR and measuring
  the memory system early costs few sessions, informs OOO cache/
  MSHR sizing with real numbers, and means P1's exit criterion
  (LenaOS on FPGA) is not hostage to first-silicon DDR surprises.
  Flagged, not assumed (§12).
- **Resource budget per phase (estimates, §9):** P1 OOO+FP/SIMD+SoC
  is already most of an Arty 100T — parameterise (ROB 96, L2
  256 KiB) and accept per-demonstration configurations. P2 tensor
  block DSP-bound, 32 MAC/cycle first, sized to leftovers. P3
  blitter +2–5k LUTs, line-buffer BRAM. P4 three little cores
  +24–45k LUTs (estimate) — the phase most likely to force a
  bigger board, a shrunk configuration, or the ASIC conversation.
  Each phase gate includes a fit/timing report; a phase that does
  not fit does not silently eat the next phase's budget.

The rest of this document is the working-out.

---

## 2. Where f64 stands today (18 Dec 2026)

All **measured** in GHDL simulation against the Python golden model;
nothing on FPGA hardware yet.

| Piece | State | Evidence |
|---|---|---|
| ISA | Specified, draft v0.1, 674 lines (`docs/F64-ISA.md`) | Fixed 32-bit parcels, 32 GPRs (r0 zero), no flags, imm15, S/U modes, PMP then Sv39-style paging, TSO, FP64 + 128-bit SIMD + VDOT.S8 specified, JS/TLS helpers |
| Decisions | 12 recorded (`docs/DECISIONS.md`) | Vector ABI provisional; no compressed instructions (escape reserved); misaligned trap-and-emulate; IEEE FP with trap-and-emulate allowed, FTZ opt-in; 128-bit vectors committed; no gather/strided; A/D fault-to-OS; crypto CRC32C+CLMUL first; CFREEZE; boot map; name; cache geometry + CACHE PMP-checked (Jeff's call) |
| Golden model + assembler | Implemented, self-tested | ~1,238 + ~691 lines Python |
| Stage 1 core | Done, pushed `7d63188` | 5-stage in-order, forwarding, precise traps/interrupts, CSRs, PMP, UART MMIO |
| Stage 1.5 caches | Done, pushed `3d61cc5` | Split 8 KiB I/D, 128 sets × 2 ways × 32 B lines, LRU, D write-back/write-allocate, blocking miss handling, `CACHE`/`FENCE.I` semantics |
| CACHE PMP fix | Done, pushed `f86bfcc` | `CACHE` PMP-checked like a store, cause 7, directed tests both ways |
| Stage 2 superscalar | Done, pushed `623b081` (current main) | 2-wide fetch/issue/retire; slot 0 full datapath, slot 1 simple-ALU lane; conservative pairing (no RAW/WAW in pair, control/SYSTEM/CSR/CACHE alone, ≤1 memory op/cycle); precise traps flush the pair |
| Verification | Green | Instruction suite 94/94 implemented mnemonics (94/173 defined, 54.3% — FP/SIMD/atomics/crypto unimplemented by design); 21 directed GHDL programs; randomised 24×200 and 48×200 register-exact vs golden model; hello/fib/hangman transcripts identical model vs RTL |
| Cycle counts (indicative) | Measured, zero-latency testbench RAM | Stage 2 vs 1.5: hello 482→448, fib 717→636, hangman 5,322–6,586→4,946–6,106 cycles — roughly 7–11% fewer. Real DDR latency will change this picture completely |
| Not yet | — | No paging/TLB, no FP/SIMD/atomics/crypto (trap illegal), no branch prediction, multiply/divide combinational in EX, blocking cache misses, no FPGA synthesis/timing, no compiler backend |

That is a respectable in-order core and, importantly, a *verified*
one with a golden model, an assembler and a test harness that diffs
RTL against model. Every later stage inherits that machinery. The
single most valuable asset in this project is not the pipeline; it
is the diffing harness.

### What the current core is for, in the masterplan

Stage 1/2 is not throwaway. In the multicore plan (§7) it becomes
the little core. In the SoC plan (§6) it is the core that first boots
on FPGA while the OOO core is still being verified, because a known-
good simple core de-risks DDR, UART, SD and HDMI bring-up separately
from OOO bugs. Keep it maintained, keep it passing, do not gold-plate
it.

---

## 3. Principles that govern every stage

1. **Golden model first.** No RTL feature lands before the model
   specifies it and the instruction suite covers it. The model is
   the spec, executable.
2. **Commit trace from Stage 3 day one.** PC, destination, value at
   commit, diffed against the model on constrained-random programs.
   This is the single most valuable debug feature in an OOO core and
   it is nearly free if designed in, miserable if retrofitted.
3. **Precise everything.** Precise traps, precise interrupts,
   nothing architectural before commit, stores never visible before
   commit, MMIO never speculative. LenaOS is single-address-space
   and debuggability is worth more than the last few percent of IPC.
4. **TSO stays.** LenaOS was written against x86_64 TSO and ARM64;
   TSO is easier to verify in an LSQ and in a coherence protocol,
   and the performance cost at FPGA scale is noise (specified,
   ISA §12).
5. **Determinism is a feature.** CFREEZE, no data-dependent timing
   in crypto, reproducible runs. It is also a debugging superpower.
6. **Fit the board we can afford.** Every stage is sized against
   Arty A7-100T / ULX3S ECP5-85 resource budgets (§9). A design that
   needs a £2,000 FPGA is a design that does not get built.
7. **LenaOS is the customer.** Features are justified by what
   LenaOS's browser, desktop and inference engine actually do, not
   by what a textbook core has. No gather/scatter, no 256-bit
   vectors, no shader GPU — because the customer does not need them.
8. **Each stage ends demonstrable.** A stage is done when there is
   a program, a transcript or a screen Jeff can look at, not when
   the RTL compiles.

---

## 4. Stage 3 — Out-of-order core (the big one)

As proposed, with sizing firmed up against the board budgets in §9.

- **Rename:** 32 architectural → 96–128 physical registers
  (estimate), free list, checkpointed RAT for branch recovery
  (checkpoints over ROB-head walk-back: cleaner, and the checkpoint
  count doubles as a speculation-depth knob).
- **ROB:** 96–128 entries, commit 2/cycle in order. Precise
  exceptions fall out of in-order commit; this is what makes
  OOO + paging + interrupts tractable at all.
- **Issue:** split queues (ALU/branch, AGU, FP/SIMD later) rather
  than one unified queue — wakeup/select is the timing-critical
  loop and the usual Fmax limiter on FPGA, and split queues keep
  each select network small. 24–32 entries total to start.
- **Execution:** 2× ALU/branch, 1–2× AGU, pipelined multiplier,
  iterative divider. FP/SIMD unit slots in at Stage 4 — decide
  *now* whether FP/SIMD has its own physical register file and
  rename (recommended: yes, separate; unified rename is elegant
  and a timing/area trap at this scale).
- **LSQ:** 24–32 entries, store-to-load forwarding, conservative
  memory disambiguation first (loads stall behind unknown-address
  stores), speculative loads past stores only once the conservative
  version is verified. Replay machinery is where OOO bugs breed;
  earn it in two steps.
- **Branch prediction:** BTB 512–1k entries + gshare (8–10-bit
  history) + 16-deep return-address stack. TAGE-lite only if
  measured mispredict rate on LenaOS-like code offends. Mispredict
  penalty will be ~12–16 cycles (estimate), so prediction quality
  *is* performance — instrument it from the first run.
- **Cache interface:** Stage 1.5 blocking misses must go.
  Non-blocking D-cache with 4–8 MSHRs, miss-under-miss, and a store
  buffer are part of Stage 3, not an afterthought, because an OOO
  core behind a blocking cache is an in-order core with extra steps.
  Synchronous BRAM read (hit latency 2 cycles) replaces the current
  combinational-read arrays — plan the pipeline around it now.
- **Size/clock (estimate):** 35–60k LUTs, 40–60 MHz on Artix-7
  100T; IPC 1.2–1.8 on integer code vs ~0.8 in-order. The honest
  scoreboard is IPC × Fmax against the Stage 2 core on the same
  programs with the same memory system.
- **Effort (estimate):** 20–40 Jeff+Muse sessions. This is the
  largest single stage and the one most likely to sprawl; the
  commit-trace harness and constrained-random diffing are not
  optional extras, they are the stage.

**Gate to Stage 4:** constrained-random programs (millions of
instructions) commit-trace-identical to the golden model, directed
tests for rename recovery, LSQ forwarding/replay, mispredict flush
and precise traps at every ROB position, and a measured IPC/Fmax
comparison against Stage 2.

---

## 5. Stage 4 — FP + SIMD, and Stage 5 — paging/TLB

These two can swap order if LenaOS boot needs paging sooner; the
masterplan keeps the proposal's order because FP/SIMD is on the
inference critical path and LenaOS can boot on PMP alone.

### Stage 4: FP + 128-bit SIMD

- Pipelined FMA (4–5 cycles), iterative or Newton divide/sqrt,
  IEEE 754 binary32/64 including subnormals architecturally, with
  trap-and-emulate permitted for the expensive corners (DECISIONS
  #4) and FTZ only as explicit opt-in. NaN payloads, signed zero
  and rounding modes are where the test budget goes: Berkeley
  TestFloat vectors, millions of them, diffed against the model.
- 128-bit vector unit sharing the FP pipeline where sensible,
  separate physical register file (32 × 128-bit) and mask registers,
  own rename. No gather/strided (DECISIONS #6). 256-bit is a new
  ISA revision if ever (DECISIONS #5) — not designed in.
- **VDOT.S8 is the point.** 16 int8 MACs/cycle at 50 MHz is
  ~800 MMAC/s (estimate) — enough for a small quantised model
  demonstration, and the same lanes are reused by the Stage 8
  compute array. Saturating adds and shuffle/permute for
  WebM/Opus media code.
- Atomics land here too, single-core first: LR/SC + AMOs as
  specified (ISA §12), reservation granule = cache line, forward-
  progress guarantee. Needed for interrupt-safe locks and LenaOS
  lock-free queues even before multicore; essential the day a
  second core appears. Implementing them single-core, verified
  against the model, de-risks Stage 7 enormously.
- Crypto (XCRYPTO) if LUTs allow: CRC32C + CLMUL first
  (DECISIONS #8), constant-time as an architectural requirement.
  TLS is LenaOS's hot path after the browser; this is cheap
  insurance, but it is first against the wall if the board fills up.
- **Size (estimate):** +15–30k LUTs over Stage 3, DSP blocks for
  multipliers (Artix-7 DSP48E1 / ECP5 sysDSP are free real estate —
  use them, do not build multipliers from LUTs).
- **Effort (estimate):** 10–20 sessions, half of it TestFloat
  corner cases.

### Stage 5: paging, TLB, interrupt controller

- Sv39-style 3-level page tables (4 KiB + 2 MiB pages; 1 GiB
  optional), split I/D TLBs 16–32 entries, A/D fault-to-OS
  (DECISIONS #7). Hardware page-table walker vs software refill:
  **software refill first** — a TLB-miss exception to a tiny handler
  is simpler, verifiable, and fast enough at FPGA scale; hardware
  walker only if measured miss rates hurt. `SFENCE.VMA` semantics
  specified now, because Stage 7 will need TLB shootdown and the
  encoding must not change under it.
- VIPT vs PIPT caches revisited here: with 32 B lines and 4 KiB
  pages, virtually-indexed/physically-tagged works if way size
  stays ≤ page size; the Stage 1.5 geometry (128 sets × 2 ways)
  already satisfies this. Do not grow way size past 4 KiB without
  re-opening this decision.
- **Interrupt controller:** this is SoC infrastructure, not core
  RTL, and it must be designed for multicore from the start even
  though Stage 5 is single-core: per-core timer compare (already
  `stimecmp`), external interrupt routing with per-core enables,
  and software interrupts / IPIs between cores. A PLIC/CLINT-shaped
  design (RISC-V-shaped, our encoding) is the obvious template.
  Retrofitting IPI routing into a single-core interrupt controller
  is exactly the kind of pain this masterplan exists to avoid.
- LenaOS use: not classic process isolation — app sandboxing
  (HTML apps confined to their folder, permission prompts) and
  guard pages. PMP alone can boot LenaOS; paging makes the sandbox
  granular. Do not let the MMU block first boot.
- **Effort (estimate):** 5–10 sessions.

---

## 6. Stage 6 — SoC, memory system, compiler, LenaOS boot

This stage is four projects wearing one coat. They parallelise, and
should: RTL SoC work, compiler work and BSP work block each other
only at the milestones.

### 6.1 The memory system is the product

Honest numbers first (estimates, to be replaced by measurements at
bring-up):

- **Arty A7-100T:** 256 MB DDR3 behind Xilinx MIG. Usable bandwidth
  through a simple controller/bridge: order **1–2 GB/s**, latency
  order 50–100 ns plus queueing. Comfortable capacity for LenaOS
  (browser + inference), modest bandwidth.
- **ULX3S:** 32 MB SDRAM. Capacity is the squeeze (browser +
  inference model + framebuffer in 32 MB is a diet, not a fit),
  bandwidth lower still. Open toolchain is the attraction; memory
  is the price.
- **Framebuffer scanout is a bandwidth tax nobody budgets for.**
  1920×1080×4 B at 60 Hz is ~500 MB/s of pure scanout — a quarter
  to a half of everything the DDR can deliver, spent before the CPU
  reads a single instruction. 1280×720×4 at 60 Hz is ~220 MB/s.
  Consequences: (a) default LenaOS-on-f64 resolution is 720p unless
  measurements say otherwise; (b) a dedicated scanout buffer in
  BRAM is impossible at these sizes (a 720p frame is 3.7 MB; the
  whole 100T has ~0.6 MB of BRAM), so scanout *will* contend with
  the CPU; (c) the Stage 8b blitter must be bandwidth-aware, because
  compositing reads and writes the same memory scanout is draining.
- **Inference is weight-streaming.** A 0.5B-parameter Q4 model is
  ~300 MB of weights; generating one token reads essentially all of
  them. At 1 GB/s that is ~0.3 s/token *memory-bound*, however many
  MACs the SIMD unit or compute array provides. VDOT at
  800 MMAC/s is not the limit; DDR is. Smaller models, weight
  caching in L2, and int8 (half the bytes of int16) are the levers.
  Anyone promising fast inference on this SoC is selling something.
- **Browser is latency-bound.** Pointer-chasing JS and layout code
  misses L1 constantly; with ~100 ns DDR latency and limited MSHRs,
  effective IPC will be set by miss parallelism, not issue width.
  Prefetch (the currently-NOP `PREFETCH` hint earns its keep here),
  a shared L2 (256 KiB–1 MiB, BRAM permitting), and cache-line
  sized data structures in LenaOS matter more than a third issue
  slot ever will.

**Design consequences, in order:** non-blocking caches + MSHRs
(Stage 3), shared L2 with the framebuffer and DMA arbitrated
fairly (Stage 6), hardware prefetch into L2, and only then wider
issue. If a stage review ever proposes widening the core while the
memory system is still blocking, the answer is no.

### 6.2 SoC peripherals, in bring-up order

1. **UART** — debug, loader, console. Day one, already specified
   in the boot map. Nothing else matters until this works on
   hardware.
2. **Boot ROM** — small, in BRAM, immutable: initialise DDR (or
   jump to a loader that does), load second stage from SD, verify
   hash, jump. The f00 Tang boot ROM (DOS.SYS from FAT16, verified
   in VHDL against a modelled SD card, 18 Dec 2026) is the template
   and the proof we know how to do this. Signed-image checking
   belongs here, because LenaOS's OTA story starts at reset.
3. **Timer/RTC + interrupt controller** — as §5, multicore-shaped
   from the start.
4. **SD (SPI mode first, SDIO later if ever)** — LenaOS filesystem,
   model weights, OTA images. SPI mode is slow and sufficient;
   the f00 SD SPI controller experience transfers directly.
5. **HDMI framebuffer** — scanout + the Stage 8b blitter interface.
   Text console first, LenaOS desktop second. (Tang f00 HDMI text
   work proves the TMDS path; f64 needs a real framebuffer.)
6. **Ethernet** — RMII PHY on Arty; MAC is a known quantity, DMA
   rings + software-managed cache coherence (`CACHE clean/
   invalidate` around descriptors, as specified) is the work.
   LenaOS TLS/browser over real Ethernet is milestone 4 below.
7. **PS/2 keyboard/mouse first, USB HID later.** USB host is a
   project in itself (enumeration, HID class, hubs); PS/2 is a
   weekend. LenaOS on f64 with a PS/2 keyboard is a computer;
   LenaOS delayed a month for USB is a schedule. USB mass storage
   and UAC audio are later still, and only if the appliance story
   demands them.
8. **GPIO, LEDs, buttons** — trivial, useful for bring-up, do them
   early and stop.
9. **Audio** — I2S DAC out before microphone in; LenaOS speech
   output is a demo, wake-word input is a product feature. Park
   until the desktop runs.

**DDR controller reality:** on Arty, Xilinx MIG is free, generated,
and the single strongest argument for that board — DDR PHY
calibration is not a thing one person plus an AI should hand-roll
for fun. On ULX3S, LiteDRAM (open) does the equivalent for SDRAM/
DDR3. Either way: use the vendor/open controller, write a simple
AXI-ish/Wishbone bridge, and spend our novelty budget on the core.
Hand-rolling a DDR PHY is on the deliberately-not-built list (§11).

### 6.3 Compiler: Cranelift first, starting early

The proposal's analysis stands: no rustc fork, no home-grown Rust
front-end, Cranelift backend for first boot, LLVM later only if
code quality or the C ecosystem matters. What this masterplan
changes is *when*: **Cranelift backend work starts in parallel with
Stage 3**, because:

- It needs only the ISA (frozen enough now) and the golden model
  to test against — not finished RTL.
- It is the long pole: register allocation, calling convention
  (vector ABI decision #1 freezes here), stack frames, relocations,
  object format, linker script, `core`/`alloc` bring-up. Weeks of
  sessions to correct code (estimate), and correct-code bugs look
  exactly like RTL bugs until proven otherwise. Having the backend
  emit test programs that the golden model runs, months before
  LenaOS boots, separates those bug classes while it is still cheap.
- A small C-like/Rust-subset compiler of our own (proposal Level 1)
  remains useful for bootloaders and test programs, and the
  assembler already exists. It is not a substitute for the backend.

**Gate:** Cranelift-compiled bare-metal Rust (`core` + `alloc`)
running on the golden model, then on RTL simulation, then on FPGA,
before LenaOS BSP work begins in earnest.

### 6.4 LenaOS BSP and port milestones

LenaOS is architecture-independent Rust above the BSP; the port is
boot code, trap/interrupt entry, timer, cache maintenance, context
switch (if/when preemption is wanted — see §7.4), and drivers for
§6.2. Milestones, each demonstrable:

1. **Hello UART** — Stage 2 core (not OOO) + UART bootloader on
   FPGA; golden-model test suite running on hardware via UART
   loader; discrepancies = timing/CDC bugs, the final boss.
2. **Bare-metal Rust** — Cranelift `core`/`alloc` programs, timer
   interrupt, SD read, framebuffer text console.
3. **LenaOS kernel boot** — BSP, filesystem on SD, desktop up at
   720p, PS/2 input. Single core, PMP sandboxing.
4. **Desktop/browser** — Ethernet, TLS, browser rendering real
   pages, office apps, paging-backed app sandbox.
5. **Inference demo** — VDOT path, small quantised model answering
   on Jeff's own silicon-in-FPGA, with honest tokens/second and the
   memory-bound explanation attached.
6. **Only then** multicore (§7) and acceleration (§8), each as an
   upgrade to a running system, measured against the single-core
   baseline.

**Effort (estimate):** SoC + DDR + peripherals 10–20 sessions;
Cranelift backend 10–20 sessions (parallel track); BSP + milestones
1–5, 10–20 sessions. These overlap in calendar time if the 2-hourly
stream runs them as separate slices.

---

## 7. Stage 7 — Multicore

### 7.1 When it makes sense, and when it does not

Multicore makes sense **after**: single-core OOO verified (Stage 3),
atomics implemented and verified single-core (Stage 4), paging +
`SFENCE.VMA` semantics settled (Stage 5), interrupt controller
already multicore-shaped (Stage 5/6), and LenaOS booting single-core
on FPGA (milestone 3). Before that, a second core multiplies the
bug space of a system that does not yet run an OS. After that, it is
the highest-value performance step available, because LenaOS has
genuinely parallel work (§7.4) and single-core IPC gains get
expensive fast.

It does **not** make sense as a substitute for finishing the memory
system. Two cores behind blocking caches and a saturated DDR
controller are slower than one core with MSHRs and an L2, and much
harder to debug. Memory first (§6.1), then cores.

### 7.2 Shape: asymmetric first, 2 cores, maybe 3–4 little ones

The arithmetic that decides this is in §9, but the headline: an OOO
core at 35–60k LUTs (estimate) plus FP/SIMD, caches, L2, DDR
controller, framebuffer and peripherals is already most of an
Arty 100T (~63k LUTs usable) or ULX3S ECP5-85 (~84k LUT4). **Two
OOO cores do not fit** alongside a SoC on either board. Options:

| Shape | Fits 100T/ECP5-85? | LenaOS value | Verdict |
|---|---|---|---|
| 1× OOO + 1× Stage 2 in-order | Yes, comfortably (estimate) | UI/browser big; inference/background little | **Recommended first step** |
| 1× OOO + 2–3× in-order | Probably, tight with GPU/blitter (estimate) | Inference + network + UI split | Stage 7b, if measurements justify |
| 2× superscalar in-order (no OOO) | Yes | Symmetric, simpler coherence timing | Fallback if OOO slips; loses single-thread browser speed |
| 2× OOO | No (estimate) | — | Bigger FPGA or ASIC only |
| 4× anything | No, with SoC + blitter | — | ASIC-era; revisit at tape-out costing |

Asymmetry has a second virtue: the little core already exists,
verified. Stage 7 becomes "instantiate a known core, add coherence
and IPIs" rather than "verify two new cores and coherence". The
little core can also run at a lower clock or be clock-gated when
idle — the always-on appliance story (building control, wake-word)
wants exactly that: little core awake, big core asleep.

Heterogeneity cost, honestly: two core types means two timing
closures, scheduler awareness in LenaOS (pin inference to little,
UI to big — simple affinity, not a general load balancer), and
asymmetric performance debugging. All manageable; all cheaper than
the symmetric alternative that does not fit.

### 7.3 Coherence: snooping MESI, shared L2, TSO doing us favours

- **Protocol: MESI, snooping, over a shared L2.** At 2–4 cores
  snooping is simple, verifiable and fast enough; a directory
  protocol is for core counts we will not reach on FPGA and adds a
  whole verification surface. MOESI's Owned state saves writebacks
  on shared dirty lines — LenaOS sharing patterns (producer/consumer
  queues, framebuffer, model weights read-mostly) do not obviously
  need it. Start MESI; add Owned only if measured writeback traffic
  offends. Write-invalidate (not write-update): bandwidth is the
  scarce resource (§6.1), updates spend it.
- **Where coherence lives:** private L1 I/D per core (existing
  geometry), shared L2 as the coherence point and snoop filter.
  DMA (Ethernet, SD, blitter, scanout) goes through L2 or is
  software-managed with `CACHE` ops as today — decide per device,
  document in the BSP, never assume.
- **TSO helps.** The memory model LenaOS already assumes (ISA §12)
  is the easiest model to implement coherence for correctly:
  store buffers drain in order, loads may pass stores to other
  addresses, `FENCE` is a full barrier, plain AMOs sequentially
  consistent, acquire/release bits on LR/SC/AMO as specified.
  A weak model would buy a few percent and cost a verification
  programme. No.
- **Atomics:** already implemented single-core at Stage 4 (§5);
  Stage 7 makes LR/SC reservations coherence-aware (reservation
  lost on snoop invalidate of the line) and AMOs execute at L2.
  Forward-progress guarantee must survive contention — test it
  under deliberate hammering, because lock code depends on it.
- **IPIs and TLB shootdown:** software interrupts via the Stage 5
  interrupt controller; `SFENCE.VMA` on one core + IPI handler
  flushing on the others. LenaOS single-address-space means
  shootdowns are rare (sandbox changes, app load/unload), which is
  a genuine simplification versus a process OS — take the win.
- **Boot:** little core(s) held in reset/WFI, released by big core
  via a mailbox CSR/MMIO, each with own stack and `hartid`
  (already in the ISA: "0 until SMP" — that day arrives).
  Deterministic boot order, CFREEZE still meaningful per core.

### 7.4 What LenaOS gains — and the scheduling question it forces

LenaOS today: single-address-space, no preemption, no user mode in
the classic sense, curated apps, permission sandbox. Multicore
gains, concretely:

- **Inference off the UI core.** Token generation is seconds-long
  compute; on one core it fights the desktop for every cycle. On a
  little core (or the Stage 8 compute array) the UI stays alive
  while the model thinks. This alone justifies Stage 7.
- **Browser parallelism.** Layout, JS, image decode (VP8/WebM),
  TLS and network stack are separable; even coarse offload (decode
  and crypto to little core) smooths the desktop.
- **Background appliance work.** Building-control learning loop,
  Drive mirror sync, backup, OTA download — all currently steal
  foreground cycles; all are natural little-core tenants.
- **Always-on split.** Little core runs the house; big core sleeps
  until a human arrives. Power story for the hardware plan.

The forced question: **threads and preemption.** Multicore without
a threading model is two computers sharing RAM. LenaOS needs, at
minimum: kernel threads pinned by affinity, lock-free queues
(atomics already specified for this), and a decision on preemption.
Recommendation: **cooperative kernel threads + timer-driven
preemption only on the big core** (UI responsiveness), little cores
run-to-completion work queues. Full preemptive multitasking with
per-thread stacks in a single address space is doable — the MMU is
for sandboxing, not isolation — but it is a LenaOS design decision
for Jeff, flagged in §12, not an RTL detail. The RTL must provide:
timer interrupts per core, IPIs, atomics, and precise trap state
per core. It does not decide LenaOS's scheduler.

### 7.5 Verification: coherence is where bugs live

- **Litmus tests** for the TSO model: message passing, store
  buffering, load buffering, IRIW, lock handover — run on RTL
  simulation with both cores, checked against allowed TSO outcomes.
  If we cannot enumerate allowed outcomes, we do not understand our
  protocol yet.
- **Constrained-random multicore diffing** is harder than
  single-core: interleavings are nondeterministic, so diff
  *invariants* (no lost updates under locks, queue integrity,
  reservation progress) rather than exact traces. Deterministic
  mode (CFREEZE + fixed arbitration seed) for reproducible failures.
- **Formal properties for the coherence controller** specifically:
  single-writer/multiple-reader invariant, no stale read after
  invalidate ack, reservation semantics. Small state machine,
  SymbiYosys territory — this is the block formal methods are for.
- **Stress on FPGA:** lock hammering, queue ping-pong, TLB
  shootdown storms, DMA + CPU sharing a buffer. Coherence bugs
  that simulation forgives, hardware finds.
- **Effort (estimate):** coherence + second core + IPI/boot
  10–20 sessions; verification at least half of it. Anyone
  estimating less has not done coherence before.

---

## 8. Stage 8 — Graphics and compute acceleration ("GPU bits and bobs")

### 8.1 What LenaOS actually needs

Start from the customer, not the acronym. LenaOS's graphical and
compute loads are:

- **Desktop compositing:** windows, dock, folders, shadows,
  rounded corners, alpha blending, scaling icons/images. Rectangle
  fills, blits, alpha-over, nearest/bilinear scale. No shaders, no
  3D, no geometry pipeline.
- **Browser rendering:** layout and paint are CPU work (JS, CSS);
  the paint output is again fills, blits, text glyphs, image
  scaling. Canvas 2D in apps/games is the same operations with a
  different API.
- **Media:** VP8/WebM decode (motion compensation, IDCT, colour
  conversion), image decode (PNG/JPEG/WebP), Opus/Vorbis audio.
  Fixed-function assist could help; none of it needs programmable
  shaders.
- **Inference:** int8/Q4 matrix multiplication, overwhelmingly
  matrix-vector during token decode, matrix-matrix during prefill.
  This is a compute load, not a graphics load, and §8.3 treats it
  separately at Jeff's direction.

Nothing on that list needs a vertex shader, a fragment shader, a
texture unit with mipmapping, or a graphics API driver stack. A
"GPU" for LenaOS means two different accelerators that share a
memory system: a **2D blitter/compositor** and an **inference
compute array**. Building either as a general shader GPU would be
paying the full GPU tax — second ISA, second compiler, driver,
verification — for workloads we do not have.

### 8.2 The options ladder, honestly

| Option | What it is | LUT/DSP cost (estimate) | Effort (estimate) | LenaOS value | Verdict |
|---|---|---|---|---|---|
| (a) 2D blitter/compositor | DMA engine: fill, copy, alpha-blend, scale, glyph blit, dirty-rectangle lists, command ring in RAM | 2–5k LUTs, line buffers in BRAM, no DSP to speak of | 5–10 sessions incl. LenaOS driver | Desktop + browser paint offloaded; CPU freed; smooth scrolling | **Build second (Stage 8b)** |
| (b) Tile-based rasteriser | (a) plus per-tile binning, deferred blending, bandwidth saving on overdraw | 5–12k LUTs, tile BRAM | 10–20 sessions | Saves DDR bandwidth on complex scenes; LenaOS scenes are simple | Only if measured overdraw/bandwidth demands it; probably skip |
| (c) Compute array / tensor block | Grid of int8 MAC lanes (VDOT-style), tile SRAM, DMA weight/activation streaming, matmul + activation epilogue | DSP-bound: see §8.3 | 10–25 sessions incl. LenaOS dispatch | Inference prefill + batched decode; media kernels secondarily | **Build first (Stage 8a); sequencing §8.3.1** |
| (d) Shader GPU | Programmable vertex/fragment/compute, texture units, graphics API | 30k+ LUTs, large BRAM/DSP, second compiler + driver | 40+ sessions, open-ended | Accelerates workloads LenaOS does not have | **Deliberately not built** (§11) |
| (e) Fixed-function video | VP8 motion-comp/IDCT assist, colour conversion | 3–8k LUTs | 5–15 sessions | Smooth WebM on little core | Optional Stage 8c, only if media on f64 matters to Jeff |

### 8.3 Stage 8a: GPU-style acceleration for the inference engine

*Jeff, 18 Dec 2026: "Long term though, lets add some GPU style
acceleration for the Inference Engine in LenaOS" — followed
immediately by "or It could be part of it earlier". So this is not
parked as purely long-term: §8.3.1 presents sequencing options,
including an earlier path alongside Stage 4 SIMD, costed in
sessions, with a recommendation flagged as Jeff's decision point
(§12). Near-term software GPU acceleration for LenaOS on x86/Pi via
existing GPU APIs is out of scope unless Jeff says otherwise — this
section is f64/LenaOS-hardware roadmap only.*

#### The workload

LenaOS local inference today: Qwen2.5-class models, 0.5B and 1.5B
parameters, Q4_K_M-style quantised weights, in-tree inference engine,
no external libraries. Two phases with opposite characters:

- **Prefill** (processing the prompt): matrix-matrix, compute-bound,
  parallelises beautifully, batching helps. This is where an
  accelerator shines.
- **Decode** (generating tokens one at a time): matrix-vector,
  **memory-bound**. Every token streams essentially the whole weight
  set from DDR. Arithmetic intensity is ~1 MAC per weight byte
  (Q4: ~2 MACs/byte); no array of multipliers fixes a bandwidth
  wall.

#### The three candidate engines

| Engine | Peak int8 throughput (estimate) | Where it wins | Costs/risks |
|---|---|---|---|
| **In-core VDOT.S8** (Stage 4 SIMD) | 16 MAC/cycle × 50 MHz ≈ 800 MMAC/s per core | Zero extra hardware; already specified; little core can run it while big core does UI | Shares core issue slots and L1 bandwidth; decode still DDR-bound |
| **Dedicated tensor/NPU block** | 64–256 MAC/cycle ≈ 3–13 GMAC/s at 50 MHz, DSP-bound (see below) | Prefill, batched decode, freeing both cores; weight-stationary tiling hides DDR latency | Tile SRAM, DMA, quantisation/dequant epilogue, LenaOS dispatch + fallback, verification |
| **GPU compute array** (shader-style, programmable) | Similar MAC ceiling to NPU at same DSP count | Flexibility: media, browser compute, future models | Second ISA + compiler + driver; flexibility LenaOS does not need; verification mountain |

DSP reality check (approximate, board datasheets): Artix-7 100T has
240 DSP48E1 slices; ECP5-85 has ~156 sysDSP blocks. An int8 MAC
packs several-per-DSP with care, but the FP/SIMD unit, blitter and
media already want DSPs. A 128-MAC/cycle array is a serious claim
on the DSP budget; 256 is most of it. **The array size is set by
DSPs and DDR, not by ambition.**

#### The bandwidth wall, in numbers (estimates)

- 0.5B Q4 weights ≈ 300 MB. Decode at 1–2 GB/s usable DDR
  (§6.1): **~0.15–0.3 s/token floor**, i.e. roughly 3–7 tokens/s,
  *regardless of MAC count*, unless weights are cached (they do not
  fit: L2 is ≤1 MiB, BRAM total ~0.6 MB) or the model shrinks.
- 1.5B Q4 weights ≈ 900 MB: ~0.5–0.9 s/token floor. A
  demonstration, not a daily tool — as the proposal already said.
- Prefill is the opposite: a 512-token prompt is ~512× the decode
  compute for the same weight traffic, so the accelerator can
  plausibly give **5–20× prefill speedup** (estimate) over in-core
  VDOT, turning prompt ingestion from tens of seconds into seconds.
  That is the user-visible win: time-to-first-token.
- **Batching** (multiple sequences, or speculative decoding with a
  draft model) raises decode arithmetic intensity and is the only
  software lever that moves the decode wall. LenaOS is single-user;
  speculative decoding is the relevant form. Noted as a LenaOS
  inference-engine research item, not hardware.
- **Versus Pi 5:** a Pi 5 (quad Cortex-A76, LPDDR4X, NEON int8 dot
  product) will beat f64-on-FPGA inference comfortably — several
  times the bandwidth, several times the clock. Honest positioning:
  f64 inference is a *demonstration that the whole stack is Jeff's*,
  and a design study for the ASIC/appliance version where the same
  array at 500 MHz–1 GHz with on-chip SRAM for a small model stops
  being a demo. Do not sell FPGA tokens/second against a Pi.

#### How LenaOS would dispatch to it

- **Capability discovery:** SoC capability register (array size,
  tile SRAM, supported quantisation formats) read at boot;
  inference engine selects NPU path, VDOT path or scalar path.
  Bit-exactness: quantised inference is not bit-exact across
  summation orders, so the contract is *bounded divergence* with a
  golden-model reference and tolerance tests, stated plainly —
  unlike the blitter, where bit-exact is required.
- **Permission model:** the accelerator is a DMA master and
  therefore a sandbox concern. Only the LenaOS inference service
  (first-party, capability-granted) may submit command rings;
  HTML apps reach inference through the existing allowlisted tool
  API, never by programming the array. Command descriptors are
  validated by the service (address ranges checked against the
  model's registered buffers) before the doorbell — a buggy or
  malicious descriptor must not become arbitrary DMA. This is the
  Stage 7 coherence/DMA discipline applied to compute.
- **Fallback is permanent:** CPU VDOT path stays, tested, and is
  the reference. Hardware absent, busy, or faulted → inference
  still answers, slower. An accelerator that is load-bearing for
  correctness is a liability.
- **Scheduling:** prefill on the array, decode wherever bandwidth
  allows, UI never blocked: completion interrupts, preemptible at
  tile boundaries, little core supervises. If Stage 7 has not
  landed, the single core submits and sleeps on WFI.

#### 8.3.1 Sequencing options — earlier vs later (Jeff's decision)

Jeff's instinct deserves a fair costing, because there is a real
argument for earlier: the tensor block reuses Stage 4's VDOT lanes,
quantisation formats and test vectors, so building a first version
*while those are fresh* is cheaper than returning cold a year later.
And an inference accelerator that exists early shapes LenaOS's
inference engine dispatch design from the start, rather than being
retrofitted. Against that: every session on acceleration is a
session not on the OOO core, the compiler backend or LenaOS boot —
the critical path to a computer at all — and an accelerator with no
OS to dispatch to it is a benchmark, not a feature.

**Option A — Early, alongside Stage 4 (Stage 4.5).** A simple int8
matmul/vector accelerator block built as part of the SIMD work:
fixed-function tile engine, 32–64 MAC/cycle (estimate), DMA
weight/activation streaming from DDR/BRAM, dequant epilogue,
command ring + completion interrupt, *before* multicore and before
any blitter. Verified in simulation against the golden model and
LenaOS inference kernels running bare-metal; LenaOS dispatch added
when the BSP exists.

- *Cost (estimate):* RTL + DMA + epilogue 8–15 sessions (cheaper
  than late because VDOT lanes/formats/vectors are in hand);
  bare-metal test harness 2–3 sessions; LenaOS dispatch later
  3–5 sessions. Total ~13–23 sessions, of which ~10–18 land early.
- *Resource contention:* claims DSPs and BRAM tile SRAM before the
  OOO core + FP/SIMD budgets are proven on the board.
  Risk: the accelerator fits, then Stage 3 does not, and
  something gets ripped out. Mitigation: size it at 32 MAC/cycle
  first (modest DSP claim), parameterise lane count, shrink if the
  board demands.
- *Verification burden:* quantisation tolerance testing and DMA
  descriptor validation arrive early, competing with TestFloat and
  OOO commit-trace work for the same attention. The failure mode is
  three half-verified things instead of one verified thing.
- *What LenaOS gains, and when:* nothing user-visible until LenaOS
  boots on f64 (milestone 3–5) — but then inference arrives *with*
  acceleration from day one, prefill already fast, and the
  time-to-first-token story is there for the first demo. Also a
  standalone demonstrator: bare-metal inference on FPGA before the
  full OS, which is a genuinely good story and a de-risking step
  for DDR bandwidth measurements.
- *Critical-path impact:* delays Stage 5/6/compiler by roughly the
  early sessions unless run as a parallel 2-hourly slice — which it
  can be, since it needs only the ISA, golden model and Stage 4
  lanes, not the OOO core. Parallelism is the honest way to afford
  Option A.

**Option B — At P2, as Stage 8a after the P1 boot gate.** Jeff's
19 Dec 2026 ordering: VDOT in-core first through P1, LenaOS
booting, measure real prefill/decode split on FPGA, then the
tensor block before the blitter (P3) and before multicore, sized
to the DSP budget *actually left* after FP/SIMD and the SoC.

- *Cost (estimate):* RTL + DMA + epilogue 10–20 sessions (cold
  restart premium); LenaOS dispatch/validation/fallback 5–10.
  Total ~15–30 sessions, all late.
- *Resource contention:* none speculative — sized against measured
  utilisation. The risk flips: by then the board may be full, and
  the array shrinks to whatever DSPs remain, or waits for a bigger
  board/ASIC.
- *Verification burden:* arrives when the harness, coherence/DMA
  discipline and LenaOS dispatch patterns already exist; cheapest
  verification per MAC of any option.
- *What LenaOS gains, and when:* inference demo at milestone 5 is
  VDOT-only (honest, slower prefill); acceleration is a later
  upgrade with before/after measurements — which, for the book and
  the story, is arguably better evidence than arriving accelerated.
- *Critical-path impact:* none. OOO, compiler and boot proceed at
  full speed.

**Option C — Split: design early, build late.** Specify the
accelerator interface (command ring, descriptor format, capability
register, quantisation contract) during Stage 4, reserve the DSP/
BRAM budget in the SoC floorplan, stub it in the golden model and
LenaOS dispatch (fallback path exercised from day one), but build
the RTL at Stage 8a (P2).

- *Cost (estimate):* specification + model stub + dispatch skeleton
  2–4 sessions early; RTL later as Option B minus the cold-restart
  premium (~8–15 + 3–5). Total ~13–24 sessions.
- *Gains:* LenaOS dispatch and permission model designed once,
  correctly; no early resource gamble; interface frozen while VDOT
  design is fresh. Loses the early bare-metal inference demo.

**Recommendation:** Option C, with Option A as a respectable
alternative *if* run as a genuinely parallel slice that does not
starve Stage 3/compiler work — Jeff's "part of it earlier" is right
about the design and the dispatch, and the bare-metal inference
demo is tempting, but the RTL is the part that can wait without
loss. If Jeff wants the early demo for its own sake (a legitimate
reason — it is his cathedral), Option A at 32 MAC/cycle,
parameterised, is the way to buy it without mortgaging the board.
Either way: GPU compute array only if a workload appears that the
tensor block cannot express, which I do not expect. The tensor
block reuses VDOT lane design, quantisation formats and test
vectors; the shader array reuses nothing but the DSPs.

**Gate, whichever option:** measured time-to-first-token and
tokens/second, array vs VDOT vs Pi 5, published honestly in the
book whether flattering or not.

### 8.4 Stage 8b: the blitter/compositor

- **Command ring** in RAM, doorbell MMIO, completion interrupt.
  Commands: fill rect, copy rect, alpha-blend rect, scaled copy,
  glyph run from a font atlas in RAM/BRAM, sync/fence. Source/
  destination surfaces are just framebuffer-format buffers in DDR;
  LenaOS's compositor already thinks in dirty rectangles — the
  blitter is that model with a DMA engine attached.
- **Bandwidth discipline is the design.** Scanout already drains
  ~220 MB/s at 720p60 (estimate, §6.1); the blitter arbitrates
  through L2 with scanout priority, reads each source pixel once,
  writes each destination pixel once, and never does
  read-modify-write except alpha blending where it must. A blitter
  that doubles memory traffic to save CPU cycles is a net loss on
  this SoC and will be measured as such.
- **Coherence:** blitter is a DMA master; CPU writes to a surface
  are `CACHE clean`ed before the doorbell, blitter writes are
  invalidated before CPU reads, or surfaces live in L2-coherent
  space if Stage 7 has landed. Documented in the BSP, tested with
  deliberate stale-cache traps.
- **Fallback:** LenaOS keeps the software compositor; `sarch`-style
  discovery (a SoC capability register) tells it whether the
  blitter exists. Same pixels either way — bit-exact blit semantics
  specified so screenshots do not depend on which path ran.
- **Gate:** desktop + browser scrolling measurably smoother and CPU
  utilisation measurably lower than software compositing at the
  same resolution, or it does not ship. Numbers, not vibes.

### 8.5 What "GPU" will not mean here

No OpenGL/Vulkan, no shader compiler, no texture pipeline, no
display-list graphics API, no attempt to run other people's GPU
workloads. If LenaOS ever needs real 3D, it will be on bought ARM
silicon (the Pi-class hardware plan), and f64 will be doing what it
is for: being Jeff's computer, end to end.

---

## 9. FPGA resource reality

Approximate board budgets (datasheet figures, rounded; usable
fractions are estimates — timing closure, not raw count, is the
real limit):

| Resource | Arty A7-100T (XC7A100T) | ULX3S (ECP5-85F) |
|---|---|---|
| LUTs | ~63k LUT6 (101k logic cells) | ~84k LUT4 |
| Flip-flops | ~127k | ~84k |
| Block RAM | ~4.9 Mbit (~0.6 MB) | ~3.7 Mbit (~0.47 MB) |
| DSP | 240 DSP48E1 | ~156 sysDSP |
| External RAM | 256 MB DDR3 (MIG) | 32 MB SDRAM (LiteDRAM) |
| Ethernet | RMII PHY on board | via ESP32 / add-on |
| Toolchain | Vivado WebPACK (free, heavy) | Fully open Yosys+nextpnr |
| Price | £247.55 DigiKey / £308 ex-VAT Farnell, ~£300–370 all-in (checked 17 Dec 2026) | $275 + shipping, ~£275–300 landed (estimate) |

Estimated LUT claims by stage (estimates, Artix-7 LUT6 terms;
ECP5 LUT4 counts run higher for the same logic):

| Block | LUTs (estimate) | BRAM | DSP |
|---|---|---|---|
| Stage 2 in-order core + 8+8 KiB caches | 8–15k | caches + TLB-less | mul/div |
| Stage 3 OOO core (excl. FP/SIMD) | 35–60k | ROB/queues/RAT in FF/LUTRAM, caches | mul |
| Stage 4 FP + 128-bit SIMD | +15–30k | vector regfile | FMA/VDOT lanes |
| Shared L2 256 KiB–1 MiB | 2–5k | 2–8 Mbit — **exceeds BRAM at 1 MiB; 256 KiB is the realistic BRAM L2** | — |
| DDR controller + bridge | 3–8k (MIG/LiteDRAM) | FIFOs | — |
| HDMI scanout + blitter (8b) | 2–5k | line buffers | scale |
| Tensor block 32–128 MAC/cycle (8a) | 3–10k | tile SRAM 64–256 KiB | 32–128 MAC lanes — the DSP claimant |
| Second (little) core (Stage 7) | +8–15k | own L1s | mul/div |
| Peripherals (UART/SD/Eth/PS2/timers) | 3–8k | FIFOs | — |

Read the table as a warning: **OOO + FP/SIMD alone can plausibly
fill an Arty 100T**, before L2, DDR, blitter, tensor block or a
second core. The proposal's "50–90k LUTs" for OOO+FP+MMU was
honest, and it means the full Stage 8 SoC does not fit either board
at maximum everything. The levers, in order of preference:

1. **Parameterise and shrink:** ROB 96 not 128, issue queues
   smaller, L1 8 KiB, L2 256 KiB, tensor block 32 MAC/cycle.
   Performance loss is gradual; not fitting is binary.
2. **Choose the configuration per demonstration:** inference build
   (tensor block, little core, no blitter), desktop build (blitter,
   big core, small tensor block), multicore build (two cores, no
   tensor block). Bitstreams are free; pretending one configuration
   does everything is how schedules die.
3. **Bigger FPGA later** (Kintex/Versal dev boards, £1k+) only if
   Jeff decides the cathedral needs a bigger nave — a decision
   point (§12), not an assumption.
4. **ASIC** removes the LUT ceiling and replaces it with a money
   ceiling (§10).

This is also why §7 recommends asymmetric multicore and §8.3.1
recommends designing the tensor block early but building it sized
to measured leftovers: resource contention is the project's real
budget, and sessions are the other one.

---

## 10. Costs and the implementation ladder

Refresher from the proposal (prices checked 17–18 Dec 2026 where
stated; ASIC figures are estimates from published MPW/mask ranges,
not quotes):

- **Tang Nano 9K** (~£22): already ordered by Jeff for f00, with
  32 GB microSD and an AR9271 Wi-Fi adapter. f00 bring-up only;
  cannot host f64. Its job in this masterplan is proving the
  VHDL→bitstream→hardware loop, SD boot and HDMI on real silicon
  while f64 is still simulation.
- **f64 FPGA demonstrator:** Arty A7-100T route ~£330–450 all-in
  (board + SD/PSU/cables/PMODs); ULX3S similar landed, open
  toolchain, tighter RAM. Recommendation stands: **Arty for
  headroom/DDR/Ethernet, ULX3S if open toolchain matters more** —
  Jeff's decision (§12), and note Muse can script the open flow
  end-to-end on Linux, which is worth real sessions.
- **Custom FPGA board:** ~£500–2,000 first batch (estimate), only
  if an appliance board is wanted after the demonstrator works.
- **Gate array (Jeff's "ASIC", metallisation-only):** historical
  rung, largely unavailable commercially now; 200–500 MHz class
  (estimate) if it were. Fondly remembered, not purchasable.
- **Standard-cell ASIC (custom silicon):** MPW at 65/28 nm,
  ~£140–350k all-in (estimate) for a LenaOS-capable die, SRAM-
  dominated, DDR PHY licence avoided via PSRAM/SRAM route, respin
  budgeted. Clock 500 MHz–1 GHz at 65 nm, 1–2 GHz at 28 nm
  (estimates). Multicore and a serious tensor array become
  comfortable here; on-chip SRAM for a small model changes the
  inference story entirely. Only with a sponsor, grant, partner or
  product reason — the LenaOS hardware/partnership conversation,
  not a hobby purchase.
- **Full-custom:** academic cost, not a rung for us.

Speed ladder, Jeff's ordering: FPGA (40–60 MHz OOO, estimate) <
ASIC/gate-array (200–500 MHz, estimate, unavailable) < custom
silicon (0.5–2 GHz standard-cell; 3–5 GHz full-custom). Each rung
removes generality we were paying for, and multiplies the cost of a
mistake. Simulate, prototype on FPGA, tape out only when proven and
justified.

---

## 11. Risks, honest limits, and what not to build

**Risks, ranked by how projects like this actually die:**

1. **Compiler backend never quite lands.** Mitigation: start
   Cranelift in parallel with Stage 3 (§6.3), golden-model testing
   of compiled code, assembler fallback for boot/test programs.
2. **Verification debt.** OOO + coherence + FP corners + DMA is
   four verification programmes. Mitigation: commit trace,
   constrained-random diffing, TestFloat, litmus tests, formal for
   small state machines — budgeted inside each stage, not after.
3. **FPGA does not fit / does not close timing.** Mitigation:
   parameterise everything, per-demonstration configurations,
   shrink levers agreed in advance (§9).
4. **Memory system disappoints.** DDR latency/bandwidth makes the
   OOO core look ordinary and inference slow. Mitigation: measure
   early (bare-metal bandwidth/latency benchmarks at milestone 1),
   publish honestly, optimise LenaOS data structures, do not
   widen the core to compensate.
5. **Single-person-plus-AI bandwidth.** Jeff+Muse sessions are the
   real currency; the stage estimates total roughly 100–200
   sessions to Stage 8 (estimate). Mitigation: sequencing (§13),
   2-hourly background slices, each stage demonstrable so stopping
   anywhere leaves a computer, not a fragment.
6. **Scope creep from enthusiasm** — multicore *and* GPU *and*
   USB *and* Wi-Fi, all at once. This document is partly a defence
   against its own author. The deliberately-not-built list:
   - Shader GPU / graphics API (§8.5).
   - Hand-rolled DDR PHY (§6.2).
   - USB host before PS/2 works; USB 3 ever.
   - 256-bit vectors, gather/scatter, compressed instructions
     (DECISIONS #2/#5/#6) unless LenaOS profiling demands.
   - Directory coherence, >4 cores, weak memory model.
   - Whole-disk encryption, X, Microsoft formats — LenaOS-level
     decisions already made, not reopened by f64.
   - Linux port. LenaOS is the OS; a Linux port is a different
     project that eats this one.
   - Taping out anything before FPGA LenaOS boots and Jeff has
     daily-driven the Pi version (the announcement gate applies
     a fortiori to silicon).

**Honest performance expectation, restated:** LenaOS on f64/FPGA
will feel like an early-2000s desktop in the browser, fine in
office/games, inference a demonstration (seconds-scale prefill,
single-digit tokens/second decode for 0.5B, estimates §8.3). The
Pi 5 remains the practical appliance. f64 is the cathedral: the
one machine where ISA, CPU, compiler backend and OS are all Jeff's.
That is the value; tokens/second against bought silicon is not.

---

## 12. Decision points for Jeff

Flagged clearly, none pre-decided by this document:

1. **Board:** Arty A7-100T (headroom, DDR, Ethernet, Vivado) vs
   ULX3S (open toolchain Muse can script, 32 MB RAM squeeze).
   Needed before Stage 6 hardware work; simulation stages are
   board-agnostic. *Recommendation: Arty, unless open flow wins
   on principle — it is a legitimate principle.*
2. **Inference acceleration sequencing (§8.3.1):** Option A early
   (Stage 4.5, ~10–18 sessions early, parallel slice), Option B
   at P2 (Stage 8a, before the blitter per Jeff 19 Dec 2026),
   Option C design-early/build-at-P2.
   *Recommendation: C; A if Jeff wants the early bare-metal
   inference demo and accepts parallel-slice discipline.*
3. **Multicore shape (§7.2):** 1×OOO + 1×little (recommended) vs
   symmetric in-order pair vs deferring multicore entirely if
   single-core LenaOS feels sufficient. Core count beyond 2 is an
   ASIC/bigger-FPGA question.
4. **LenaOS threading/preemption model (§7.4):** cooperative
   kernel threads + big-core preemption (recommended) vs full
   preemptive multitasking. A LenaOS design call, needed before
   Stage 7 software work.
5. **Resolution target:** 720p default (bandwidth) vs 1080p with
   measured cost. *Recommendation: 720p until measurements argue.*
6. **Vector ABI freeze** (DECISIONS #1) at Cranelift backend time,
   and the other DECISIONS flags Jeff has not yet confirmed.
7. **Bigger FPGA vs shrink-to-fit** if Stage 3+4+SoC exceeds the
   board (§9): parameterise down (recommended first) vs £1k+
   board.
8. **When multicore vs wider single core:** if Stage 3 IPC
   disappoints, is the next session spent on issue width/prediction
   or on the second core? *Recommendation: second core — LenaOS
   parallelism is real, single-thread gains are not — but measure
   first.*
9. **Four-core shape (§1.1, §7.2):** 1×OOO + 3×little
   (recommended), 4×in-order symmetric configuration, or four
   symmetric cores deferred to bigger FPGA/ASIC. Includes whether
   P4 proves coherence at 1+1 first (recommended) or goes straight
   to four.
10. **Early SoC de-risking within P1 (§1.1):** Stage 2 core on FPGA
    for DDR/UART/bandwidth measurement while OOO is in simulation
    (recommended), vs strict OOO-first with hardware after.
11. **ASIC/partner horizon:** whether f64 ever aims at tape-out via
   partnership/sponsor, which would change core-count, tensor-array
   and SRAM decisions now. *Recommendation: design so it could,
   spend as if it won't.*

---

## 13. Sequencing with everything else

f64 does not exist in a vacuum, and this masterplan must not
cannibalise the work Jeff has already sequenced:

- **Now:** LenaOS screenshots → book → 1.0 beta → Jeff daily-drives
  LenaOS on his Pi → announcement only on Jeff's go-ahead. f00 Tang
  bring-up when the board arrives. Neither waits for f64, and f64
  stages do not jump either queue.
- **2-hourly check scope:** LenaOS, BuildingManager, f00, f64 —
  f64 slices drawn from this masterplan in stage order (Stage 3
  design + Cranelift backend first, in parallel), each slice
  verified and pushed, none starting multicore/GPU RTL before its
  gate. Inference-acceleration design work (Option C) fits the
  2-hourly stream; Option A RTL only on Jeff's explicit decision.
- **Stage order summary:**

Jeff's spine (§1.1) as phases, stages slotted between:

| Phase | Deliverable | Effort (sessions, estimate) | Exit criterion ("try that") |
|---|---|---|---|
| done | Stages 1–2: in-order + caches + dual issue | — | — |
| **P1** | Stage 3 OOO + non-blocking caches + predictor; Cranelift in parallel; Stage 4 FP/SIMD/VDOT + atomics; Stage 5 paging/TLB + SMP-shaped interrupt controller; Stage 6 SoC/DDR/peripherals/boot ROM; LenaOS milestones 1–5 | 65–130 across tracks (OOO 20–40, Cranelift 10–20, FP/SIMD 10–20, paging 5–10, SoC/BSP 20–40) | Random commit-trace vs model; IPC×Fmax vs Stage 2; TestFloat; LenaOS desktop/browser on FPGA single-core |
| **P2** | Stage 8a tensor/NPU inference block (design/interface may start in P1, §8.3.1; early RTL Option A = Stage 4.5, 10–18 early) | 13–30 by option | Time-to-first-token + tokens/s vs VDOT vs Pi 5; fallback verified |
| **P3** | Stage 8b 2D blitter/compositor + LenaOS driver | 5–10 | Smoother desktop, lower CPU, bit-exact, bandwidth accounted |
| **P4** | Four cores later: prove coherence 1×OOO + 1×little (MESI snooping, IPI, shootdown), then replicate to 1+3 | 15–30 (1+1: 10–20; replication + threading 5–10) | Litmus tests; FPGA lock/queue stress; measured UI latency with inference/background offloaded |
| 8c? | Fixed-function video assist | 5–15 | Only if Jeff wants media on f64 |

- **Stopping points are respectable:** after P1, Jeff has a
  computer of his own design booting his own OS. After P2 it
  infers with dedicated hardware, after P3 it composites in
  hardware, after P4 it multitasks across four cores. Every phase
  gate is a place the project can pause with a working machine,
  and the plan is written so gravy never blocks dinner.

---

*End of masterplan. Companion documents: `docs/PROPOSAL.md`
(costing, ladder, bespoke-vs-ARM/RISC-V), `docs/F64-ISA.md`
(architecture), `docs/DECISIONS.md` (flagged decisions). Update this
document at each stage gate with measured numbers replacing
estimates — especially the first DDR bandwidth/latency measurements,
the first IPC×Fmax comparison, and the first tokens/second.*
