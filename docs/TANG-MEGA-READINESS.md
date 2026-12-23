# Tang Mega 138K readiness — summary

Detail, interface status, clock domains, estimates and the
exact Gowin steps live in `rtl/tang_mega/README.md`. This page
is the short version. Board GW5AST-LV138PG484A ordered
(DECISIONS #37); PnR/board steps need Jeff. No LUT/Fmax/
hardware claim exists yet.

## What exists (rtl/tang_mega/)

- `tang_mega_bringup_top`: safe first bitstream — clock/reset
  synchroniser, heartbeat LED, UART banner
  `F64 TANG BRINGUP` + echo. Only clk/reset/UART/LED/buttons/
  switches leave the chip.
- `tang_mega_top`: full skeleton — GPIO/LED map, SD SPI
  pass-through to the SoC controller, real PS/2 RX decoder,
  labelled inactive stubs for HDMI TMDS, Ethernet RMII, DDR
  (template widths), audio I2S, PS/2 TX, PLL.
- `tang_mega_single_top`: single OOO + SoC, wait-state
  arbitrated memory (rtl/memory/: round-robin arbiter +
  BRAM backend, held-beat protocol), accel gated by
  INCLUDE_ACCEL, 256KiB BRAM. Boot ROM prints banner +
  SD fallback in simulation (byte-exact TB).
- `tang_mega_multi_top`: N_HARTS=1/2/4 OOO fallback shapes,
  same arbiter (hart clients + DMA), snoop-flush landing
  through backend wide port. Hart0 boots, BOOT_RELEASE mask.
- Board research (docs/TANG-MEGA-BOARD-RESEARCH.md): clk
  V22 50MHz, rst AA13, UART U15/V14, PMOD LEDs, SD 1-bit,
  HDMI TX, audio I2S, DDR3 pins proved from Sipeed sources;
  Ethernet NEO pins unknown (Pro is RGMII, not RMII).
  Minimal proved .cst/.sdc + Gowin build.tcl in
  rtl/tang_mega/gowin/. Checklist: docs/BOARD-DAY.md.
- Interface blocks rtl/interfaces/: TMDS encoder, I2S TX,
  RMII shim + async FIFO, DDR3 controller skeleton (no PHY/
  calibration claim), all TB + GHDL generic synth PASS.
- Verified: check_tang_mega.py PASS (bring-up, single and
  multi boot TBs byte-exact UART, GHDL synth bring-up/
  arbiter/BRAM); arbiter TB 320 checks; quad coherence
  under wait states PASS. Core config not GHDL-synthesised
  (346 MB netlist/timeout, rtl/SYNTHESIS.md).

## The gates that matter

1. Board facts/pinout/oscillator/voltages from the actual
   board revision — blocks all constraints.
2. Bring-up bitstream on hardware (SRAM first).
3. PLL if clk_sys target differs from 50MHz oscillator.
   SoC mtime prescaled to 10MHz (done, C2).
4. Single-core Gowin fit/timing — first real LUT/Fmax.
   Wait-state memory adapter is done and trace-diffed
   (mem_ready handshake, arbiter, BRAM backend).
5. SD real card (SPI mapping/schematic), DDR3 Gowin IP
   behind arbiter, HDMI serialiser, Ethernet after
   schematic, audio PA_EN polarity.
6. Multi fit: 2xOOO then 4xOOO tops exist; 1+3 little
   needs a little core (not designed, fallback only).
