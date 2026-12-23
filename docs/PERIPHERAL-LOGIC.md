# Peripheral driver logic — simulation slice (pre-board)

Date: 2026-12-23. Branch `feature/peripheral-logic`, based on
`feature/coherence-c2`. Scope: everything about DDR/SD/
Ethernet/HDMI that is *logic* and can be proved in GHDL with
no board, no Gowin tool and no invented pins. Board facts and
unknowns are from `docs/TANG-MEGA-BOARD-RESEARCH.md`; register
contracts from DECISIONS #19 (SD) and #27 (Ethernet).

## What was built

New `rtl/peripherals/` (runner `run_tests.sh`, GHDL 4.1.0
`--std=08`, plus generic `ghdl --synth` shape checks):

- **DDR3 controller logic vs a device model.**
  `f64_ddr3_model.vhd` is a simulation-only behavioural device:
  init-sequence discipline (MRS2/3/1/0, ZQCL), per-bank open
  rows, tRCD/tRAS/tWR/tRRD protocol checks, DM-masked storage,
  read-latency pipe, refresh-deadline check, sticky violation
  counter. `rtl/interfaces/f64_ddr3_ctrl.vhd` was completed
  from one-open-row to **per-bank open rows** (single-bank PRE
  with A10=0, precharge-all only before refresh, per-bank
  tRAS/tWR ages, tRRD between ACTs). `tb_ddr3_system` runs 600
  seeded-random beats (partial sizes/lanes, 16 rows × 8 banks)
  against a reference array with refresh firing throughout:
  zero model violations. Existing `tb_ddr3_ctrl` still passes.
  **No PHY or calibration claim**: no DQS, write levelling,
  read training, DLL/ODT control; timings/MRS remain
  placeholder cycle counts.
- **SD SPI host** (`f64_sd_spi_host.vhd`): the DECISIONS #19
  contract as a standalone block — CTRL/STATUS(W1C)/LBA/
  IRQ_EN/CAPACITY/CLK_DIV + 512-byte buffer, INIT
  (80 clocks, CMD0/8/55/ACMD41/58/16, CCS required),
  CMD17/CMD24, CRC7/CRC16, error codes 1–9, level IRQ.
  `tb_sd_spi_host` drives it against a behavioural SPI card:
  init/read/write/readback, NOT_INIT, BAD_CMD, BAD_LBA, CRC
  error, no-card TIMEOUT, IRQ+W1C.
- **Ethernet MAC/RMII logic** (`f64_eth_mac.vhd`): DECISIONS
  #27 contract standalone — PIO windows, CTRL/STATUS/IRQ_EN/
  MAC/TX_LEN/TX_GO/RX_LEN/RX_ACK/LINK/CAPS/counters, TX
  zero-pad+FCS, RX FCS verify/strip, destination filter +
  promiscuous, DECISIONS drop order. Wire side is a
  PHY-agnostic byte stream; `tb_eth_mac` loops it through the
  existing RMII shim (TX pins into RX pins): pad+FCS
  byte-exact, delivery, filter/promiscuous, bad-length,
  injected bad-FCS/runt/broadcast.
- **HDMI TMDS/video timing** (`f64_hdmi_tx.vhd`):
  programmable raster (720p60 reset values), shadow registers
  latched at frame boundary, vsync sticky/IRQ/frame count,
  three TMDS encoders (blue carries sync control tokens) +
  clock symbol, 10:1 LSB-first serialiser. `tb_hdmi_tx`:
  exact DE/HSYNC/VSYNC counts for a 16×8/23×12 raster, TMDS
  symbols decoded back to the RGB pattern on all channels by
  an independent inverse in the TB, control tokens in
  blanking, serial clock pattern.
- **MMIO/DMA/interrupts**: every block above has the SoC-style
  8-byte-slot MMIO shape, W1C stickies and a level IRQ output
  ready for PLIC sources. `f64_dma.vhd` adds a one-channel
  memcpy DMA over the held-beat backend (head/tail partial
  beats, BAD_ALIGN, progress, IRQ); `tb_dma` copies DDR→DDR
  through the DDR3 controller+model across rows/banks with
  refresh firing.

Not wired into `f64_soc`/quad/Tang top in this slice: the SoC
simulation keeps its internal SD/Ethernet/display versions and
its golden-model contracts are untouched. Integration is a
separate slice (replace SoC-internal logic or wire alongside,
then re-run the directed-program suite).

## Gated on the board / schematic / Gowin (not done, not claimed)

- **DDR3 PHY + calibration**: fitted chip part number unknown
  (1 GB = 2×512 MB, 32 DQ proved, 800 Mb/s class). Real path
  is the Gowin DDR3 Memory Interface IP regenerated for the
  exact part/device version, with a VHDL wrapper boundary and
  an adapter from its user interface to the held-beat backend;
  datasheet timings/MRS/CL, burst/width mapping to 64-bit
  beats, ODT policy. The logic controller here is the
  fallback/reference, not a claim a real device would train.
- **SD pins**: slot proved only as 1-bit SDIO (sdclk V15,
  sdcmd Y16, sddat0 AA15). SPI-mode mapping (CS/MOSI/MISO),
  DAT1–3 routing, card-detect and pull-ups unknown. If SPI is
  not routable, a 1-bit SDIO host variant is needed; the
  register contract and card protocol logic carry over.
  Real-card timeouts (ms scale), ≤400 kHz init clock handling
  and CSD capacity parse are also board/BSP-stage.
- **Ethernet PHY**: NEO dock PHY part, interface, pins, reset,
  MDC/MDIO, clock source all unknown; wiki says 1000 Mb/s and
  the only Sipeed example is RGMII on the Pro dock, so RMII
  is almost certainly the wrong wire shape for this board.
  The MAC is reusable behind an RGMII shim; MDIO/
  autonegotiation/PHY reset wait for the part number.
- **HDMI electrical/clocking**: TX TMDS pairs proved, but
  DDC (SCL/SDA) and CEC unknown (no EDID), HPD K13 direction/
  polarity unknown, IO standard conflicting between Sipeed
  examples (LVCMOS33D vs default), pixel/serial PLL and
  OSERDES mapping are Gowin-stage. No data islands/audio.
- **Integration**: PLIC source wiring, framebuffer scanout
  source for `rgb_i`, SD/Ethernet DMA descriptor rings,
  cache-coherence handling around DMA (software clean/
  invalidate, as elsewhere), and any fit/timing numbers.
