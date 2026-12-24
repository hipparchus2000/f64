# rtl/tang_mega — Tang Mega 138K board-top skeleton / readiness prep

Board: Tang Mega 138K, GW5AST-LV138PG484A (ordered, DECISIONS
#37; Gowin place-and-route and board steps need Jeff). This
directory is **prep only**: a board top-level skeleton, a real
UART and PS/2 receiver, labelled stubs for everything that
needs board facts or IP, constraint templates with no invented
pins, and the checklist for when the board arrives. **No LUT,
Fmax or hardware claim is made anywhere in this directory**
without Gowin PnR on the named part and a board test.

## Files

| File | What |
|---|---|
| `tang_mega_top.vhd` | Full skeleton top (wrappers split one-per-file 24 Dec 2026: `tang_mega_bringup_top.vhd`, `tang_mega_single_top.vhd`, `tang_mega_multi_top.vhd`; no-core fallback `tang_bringup_standalone.vhd` + `gowin/build_bringup.tcl`, minimal single `gowin/build_single.tcl` — see `docs/GOWIN-OOM.md`). Clock/reset, heartbeat LED, GPIO map, SD SPI pass-through, PS/2 RX, HDMI/Ethernet/DDR/audio stubs, optional `f64_core`+`f64_soc` wiring mirroring `tb_f64.vhd`. |
| `tang_uart.vhd` | 8N1 UART + 16-byte TX/RX FIFOs reproducing the 0x10000000/8 MMIO semantics (simulation keeps the queue in the TB). |
| `tang_ps2_rx.vhd` | PS/2 device→host byte receiver (odd-parity check, stall timeout) feeding the SoC's byte-pulse inputs. Host TX is a stub. |
| `tb_tang_mega.vhd` | TB: reset, heartbeat, UART banner/echo, PS/2 good/bad-parity. |
| `check_tang_mega.py` | Analyse everything, run TB, GHDL `--synth` the bring-up top. |
| `tang_mega_138k.cst.template` | Gowin pin constraints template — **all pins TODO, none verified**. |
| `tang_mega.sdc.template` | Timing constraints template — clock period TODO. |

## Configurations

Generics on `tang_mega_top`:

- `INCLUDE_CORE=false, INCLUDE_SOC=false` (default): bring-up
  only. UART sends `F64 TANG BRINGUP\r\n` once after reset,
  then echoes RX→TX. LED[0] heartbeat. This is the first
  bitstream: it proves oscillator, reset, UART routing/baud
  and LED polarity without depending on core fit.
  `tang_mega_bringup_top` exposes only clk/reset/UART/LED/
  buttons/switches so PnR cannot auto-assign a stub pin.
- `INCLUDE_CORE=true, INCLUDE_SOC=true`: core+SoC wired as in
  `tb_f64.vhd`, RAM = small on-chip byte array (`RAM_BYTES`,
  default 64 KiB) with combinational read. **Fit experiment
  only** — see the memory-interface gate below. `RAM_BYTES`
  is reported to software (DDR stub/boot ROM), so it must be
  changed to the real RAM size when DDR lands (target
  256 MiB, DECISIONS #24).

Verified here (23 Dec 2026, this branch):
`python3 rtl/tang_mega/check_tang_mega.py` PASS — GHDL
analysis of core+SoC+tang RTL+TB (checks the full-config port
maps), TB PASS (banner/heartbeat/echo/PS2), GHDL `--synth
--out=verilog` of `tang_mega_bringup_top` PASS (~92 kB
netlist including source-path comments). The core configuration is deliberately **not**
GHDL-synthesised here: `f64_core` alone produced a 346 MB
flattened netlist and timed out at 900 s on the build box
(`rtl/SYNTHESIS.md`); fit/timing is a Gowin question.

## Interface status

| Interface | Status in skeleton | Missing |
|---|---|---|
| Clock/reset | Reset synchroniser + hold counter; `clk_sys = clk_in` | **PLL stub** — Gowin rPLL IP once oscillator/target clocks verified |
| UART | Real 8N1 + FIFOs, banner/echo or core MMIO | Pin/voltage verification; TX-ready now deasserts when FIFO full (golden/TB: always 1 — polling software is fine, non-polling may drop bytes; no backpressure exists on the MMIO bus) |
| GPIO/LED/buttons | LED[0] heartbeat, LED[7:1]=GPIO out masked by OE; buttons/switches/card-detect mapped into `gpio_in[12:0]` | Counts/polarity/pins unverified; ext GPIO tristate buffers at pin layer |
| SD SPI | SoC controller pins passed through (`sd_cs_n/sck/mosi/miso`) | Socket wiring/voltage/pull-ups, card-detect polarity; real-card test (TB card model ≠ card) |
| PS/2 | RX decoder real, feeds SoC PLIC sources 4/5 | Whether board routes PS/2 at all; host→device TX (open-drain, inhibit, ACK) stubbed, SoC TX bytes dropped |
| HDMI/DVI | **Stub**: TMDS tied inactive, DDC `Z`, SoC `fb_data=0` | TMDS encoder+serialiser, pixel clock/PLL, mode timings, framebuffer DMA path (below), pins/IO standard |
| Ethernet | **Stub**: RMII-shaped pins inactive, PHY held in reset, SoC link-down | PHY part/interface verification (RMII assumed in port names only), RMII/MII shim to the SoC 1-byte/clock peer stream, MDIO init |
| DDR | **Stub**: template-width pins inactive, dq/dqs `Z` | Everything: part/width verification, Gowin DDR IP/PHY, controller, calibration, arbitration. Pin constraints will come from the IP, not hand-written |
| Audio | **Stub**: I2S pins 0, SoC `aud_*` dropped | Codec presence/part, I2S (+MCLK?) implementation |
| Debug | `dbg_halted` out; trace ports unconnected | Route to LED/header if wanted; no JTAG/debug module exists |

## Clock domains

Only one real domain today; the rest are future domains that
must not be hand-waved as false paths when they land.

| Domain | Source | Notes |
|---|---|---|
| `clk_sys` | `clk_in` direct (PLL stub) | Core, SoC, UART baud divider, SD SPI generation, PS/2 sampling. SoC `mtime` prescaled to reported `MTIME_FREQ_HZ`=10 MHz from `CLK_FREQ_HZ` (Bresenham, C2 fix). |
| Async inputs | UART RX, PS/2 clk/data, reset button, buttons/switches, SD MISO | 2-flop synchronisers in UART/PS2/reset; GPIO levels and MISO sampled in `clk_sys` (SPI mode timing is SoC-generated). |
| Pixel + TMDS serial (future) | PLL | 720p60 pixel clock and 5×/10× serialiser clock; framebuffer crossing needs a FIFO/line buffer, not a false path. |
| Ethernet ref/RX (future) | PHY | RMII ref (direction TBD) or RGMII RX clock; byte-stream shim crosses into `clk_sys`. |
| DDR ck/DQS (future) | DDR IP | IP owns this domain; user-side port crosses into `clk_sys` inside the IP/controller. |
| Audio BCLK/LRCK (future) | Codec or FPGA-generated | TBD with codec facts. |

## Resource estimates — ESTIMATE ONLY, PnR decides

Basis: `rtl/SYNTHESIS.md` (SoC GHDL netlist 9.96 MB; core
346 MB flattened at timeout, ROB/IQ/LSQ/tag arrays still
register+mux), core structure (96-entry ROB, 32-entry IQ/LSQ,
128-bit vector datapath, split 8 KiB caches), and one measured
point below. Ranges are planning guesses, low confidence.

| Block | Estimate | Basis |
|---|---|---|
| Bring-up top | ~2,254 generic Yosys cells, ~365 FF (**measured**, GHDL netlist → Yosys 0.33 `synth -flatten`; generic cells ≠ Gowin LUTs) | Negligible vs a 138K-LUT-class part either way |
| `f64_soc` + accelerators | Order 10–30k LUT (guess) | Buffers infer RAM; PLIC/timer/GPIO small; inference/blitter datapaths and SD/eth/display FSMs dominate |
| One OOO core | Order 40–90k LUT, tens of k FF (guess) | Register-array ROB/IQ/LSQ/tags + wakeup/select/forwarding muxes; cache data arrays infer RAM (256×256 each) |
| Quad = 4× OOO + SoC + coherence/L2 + DDR/HDMI/eth | **Likely does not fit** 138K LUT class, and routing/timing would be the next wall even if LUT count squeaked in | 4× even the optimistic 30k/core = 120k before SoC/interconnect; at mid-range estimates it is 1.5–2.5× the device |

Quad fit risks and fallbacks, in order of preference to
evaluate **after** a single-core Gowin PnR number exists:

1. **1 OOO + 3 little cores** (shape decision is Jeff's,
   `rtl/quad/README.md`). No little core exists yet — an
   in-order scalar core without FP/vector, small caches, is a
   new design (estimate 5–15k LUT each, guess), plus the same
   coherence/L2/SMP work. Total still tight; PnR decides.
2. **2× OOO** symmetric — halves the core area, keeps one
   core design, still needs coherence/SMP.
3. **Shrink the OOO core** via generics that do not exist yet
   (ROB/IQ/LSQ depth, cache size, vector width/lanes, FP
   sharing) — each shrink reopens the trace-diff gate and
   performance counters work.
4. Single OOO on this board; quad on a bigger part / ASIC
   path. The board still proves DDR/HDMI/eth/SD and LenaOS.

Other quad gates regardless of fit: SoC PLIC/msip/mtimecmp
are shaped for 4 harts but only hart 0 drives interrupt pins;
coherence/L2 and SMP/IPI/TLB-shootdown are separate streams;
one shared inference accelerator behind the quad arbiter
(DECISIONS #31) already exists as a block.

## Hardware gates (ordered)

1. **Board facts**: exact revision, schematic/pinout,
   oscillator frequency, bank voltages, LED/button/switch
   counts and polarity, UART routing, SD/PS2/HDMI/eth/DDR/
   codec parts. Nothing in the `.cst` template is usable
   before this.
2. **Bring-up bitstream** (steps below): banner/echo/
   heartbeat on the real board; record Gowin version,
   utilisation, timing slack.
3. **Clocking**: rPLL for `clk_sys` target; fix the
   `mtime` frequency mismatch (above).
4. **Core memory interface** — the main gate. `f64_core`
   `imem`/`dmem` are combinational-read with **no wait-state
   handshake**; BRAM (synchronous read) and DDR (latency,
   refresh, arbitration between core fills, scanout, accel
   DMA) cannot attach without an adapter/stall protocol in
   the core, gated by the golden trace-diff harness like
   every other core change. The skeleton's register RAM only
   proves wiring.
5. **Single-core fit/timing** in Gowin; iterate clock target
   (start low, e.g. 10–25 MHz, raise only on slack) and, if
   needed, core-shrink generics (fallback 3 above).
6. **SD real card** boot path (boot ROM loads kernel at
   LBA 64); PS/2 TX if routed; GPIO header tristates.
7. **HDMI**: TMDS + pixel clock + widened framebuffer read
   path. Note the SoC scanout port is 1 byte/clock; 720p
   XRGB8888 at 60 Hz is 1280×720×4×60 ≈ 221 MB/s, so the
   fb port must widen (32/64-bit) or clock far above pixel
   rate — a SoC change, not just a serialiser.
8. **Ethernet** PHY shim + MDIO; **audio** I2S/codec.
9. **Quad**: coherence/L2, PLIC contexts for harts 1–3,
   SMP, then the fit decision above with real PnR numbers.

## Exact steps for Jeff / Gowin when the board arrives

Bring-up first; do not start with the core configuration.

1. Verify board revision against the schematic/Sipeed docs.
   Note oscillator frequency, reset/UART/LED/button/switch
   pins and polarities, bank voltages. Send those facts back
   so `CLK_FREQ_HZ` and the constraints stop being TODOs.
2. Install Gowin EDA; confirm the edition/licence supports
   GW5AST-LV138PG484A. Record version.
3. New project, device GW5AST-LV138PG484A. Add VHDL-2008
   sources in this order: `rtl/f64_bootrom_pkg.vhd`,
   `rtl/inference/f64_inference.vhd`,
   `rtl/blitter/f64_blitter.vhd`, `rtl/f64_soc.vhd`,
   `rtl/f64_core.vhd`, `rtl/tang_mega/tang_uart.vhd`,
   `rtl/tang_mega/tang_ps2_rx.vhd`,
   `rtl/tang_mega/tang_mega_top.vhd`. (Core/SoC files must be
   in the project for analysis even though bring-up excludes
   them by generate.) Do not add any `tb_*.vhd`.
4. Set top entity `tang_mega_bringup_top`. Check generics:
   `CLK_FREQ_HZ` = verified oscillator, `BAUD`=115200,
   `HEARTBEAT_CYCLES` ≈ half the clock frequency for a ~1 Hz
   blink.
5. Copy `tang_mega_138k.cst.template` to a `.cst`, fill in
   **only** the bring-up block (clk/reset/UART/LED/buttons/
   switches) from the verified pinout, set `IO_TYPE` per
   bank voltage, uncomment those lines. Copy
   `tang_mega.sdc.template` to `.sdc`, set the real clock
   period, uncomment `create_clock` + false paths. In the
   pin planner, confirm every port is constrained and none
   auto-assigned; set unused pins tri-state/pull-down in
   bitstream options.
6. Synthesise + place-and-route. Record utilisation and
   worst slack; send the reports back. Any unconstrained
   clock/port warning = stop and fix constraints first.
7. Program **SRAM first** (not flash). Expected: LED[0]
   blinks ~1 Hz; serial terminal 115200 8N1 shows
   `F64 TANG BRINGUP` once after reset/programming; typed
   characters echo. Garbled banner at a consistent ratio ⇒
   oscillator generic wrong. No banner but heartbeat ⇒ UART
   pins/direction/voltage. No heartbeat ⇒ clock/reset pins
   or polarity.
8. Only after bring-up passes: repeat with top
   `tang_mega_top`, `INCLUDE_SOC=true, INCLUDE_CORE=true`
   (generic override in synthesis options if supported, else
   edit generic defaults locally and say so), constraints
   extended pin-by-pin for SD/PS2/GPIO only — still no
   HDMI/eth/DDR pins. Expect fit/timing to be the question,
   not a formality; start at a low clock target. Record
   utilisation/slack/critical path and send back before any
   core-shrink or quad decision.
9. Flash programming only after SRAM runs and pinout is
   verified; keep the bring-up bitstream as the known-good
   fallback.

## Decisions needed from Jeff

- Board facts in gate 1 (or the schematic/docs to extract
  them from).
- Target `clk_sys` for first core PnR, and whether to fix
  `mtime` prescaler (done, C2).
- Quad shape after single-core PnR numbers: 4× OOO attempt,
  1 OOO + 3 little (new core design), 2× OOO, or single-core
  board + quad elsewhere.
