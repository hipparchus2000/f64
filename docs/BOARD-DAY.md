# F64 Tang Mega board-day checklist

Goal (Jeff, 23 Dec 2026): when the board arrives, only the
Gowin trial with the board remains. Everything below that can
be done without Gowin/board has been done and tested in GHDL.
No LUT/Fmax/fit/board claim exists until these steps run.

## On arrival, record first
- SOM + dock version numbers (back of board, below DIP switch),
  FPGA laser marking (device version B/C: 3rd line 5th char;
  speed grade C1/I0 vs C2/I1), DDR3 chip markings (both),
  flash size, PHY marking, parcel contents (PMOD_LED module?
  12V supply?), photograph DIP switch positions before touching.
- Board identity check: non-Pro = 35x45mm SOM + NEO dock,
  GW5AST-LV138PG484A. SFP+ cages / 70mm SOM = Pro, wrong board.
  Detail: docs/TANG-MEGA-BOARD-RESEARCH.md.

## Gowin builds, in order (SRAM program first, never flash first)
Scripts: rtl/tang_mega/gowin/build.tcl, proved minimal
constraints tang_mega_minimal.cst/.sdc (clk V22 50MHz, rst
AA13, UART U15/V14, PMOD LEDs, KEY.1 AB13, S2 F4).
  F64_TOP=<top> DEVICE_VERSION=<B|C> gw_sh build.tcl
1. tang_mega_bringup_top. Expect LED0 ~1Hz heartbeat (PMOD
   module, left connector), UART 115200 8N1 on BL616 VCP
   (higher COM number): "F64 TANG BRINGUP" once, echo typed
   chars. Garbled at consistent ratio = clock generic wrong;
   heartbeat no banner = UART pins/VCP; nothing = power
   (hold power button 2s; dual USB or 12V if indicators cycle).
2. tang_mega_single_top (1 OOO, accel off, 256KiB BRAM).
   Expect UART exactly: "f64 boot" then "no valid image (1)"
   (SD pins not yet wired: SPI mapping unproved, MISO tied
   high in top). LED0 heartbeat. This is the first real
   LUT/Fmax number: record utilisation, worst slack, clock.
3. tang_mega_single_top INCLUDE_ACCEL=true. Same UART.
4. tang_mega_multi_top N_HARTS=2 (default), then 4 if fit.
   Same UART (hart0 boots, others held by BOOT_RELEASE).
   LED1-4 = halted per hart.
Record every utilisation/timing report; send back before any
core-shrink/shape decision. Unconstrained port/clock warning
= stop, fix constraints, do not program.

## Then, in order
- Download Sipeed schematic + All PIN Constraints (URLs in
  board research doc): settles Ethernet PHY/pins (NEO unknown;
  Pro is RGMII RTL8211F, do not copy), SD DAT1-3/SPI mapping,
  HDMI DDC/RX, PA_EN polarity, DIP encodings, bank voltages.
- SD: wire proved 1-bit pins V15/Y16/AA15 or SPI mapping from
  schematic; card image via tools/make_sd_image.py (header
  LBA64, payload LBA65; load 0x10000 for BRAM top), dd to
  card, expect "f64 boot" + payload output.
- DDR3: Gowin DDR3 IP (regenerate for device version; proved
  pin set in research doc), VHDL wrapper boundary, replace
  BRAM backend behind f64_mem_arbiter held-beat protocol.
- HDMI: TMDS encoder exists (rtl/interfaces), proved TX pairs;
  serialiser + pixel PLL + framebuffer widening still needed.
- Audio I2S pins proved; PA_EN polarity test at low volume.
- Ethernet only after schematic: RMII shim exists but NEO
  interface is unproved and Pro is RGMII — shim may be wrong
  shape; async FIFO/MAC side reusable either way.
- Flash programming only after SRAM runs + DIP positions
  confirmed. Keep bring-up bitstream as known-good fallback.
