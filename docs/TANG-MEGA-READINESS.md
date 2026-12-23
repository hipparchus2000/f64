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
- Optional core+SoC configuration wired as `tb_f64.vhd` wires
  them, with small combinational-read on-chip RAM — a fit
  experiment, not a bootable board image.
- `.cst`/`.sdc` templates: **every pin TODO, none verified**;
  no pin numbers were invented.
- Verified: `python3 rtl/tang_mega/check_tang_mega.py` PASS
  (GHDL analysis incl. core/SoC port maps, TB banner/
  heartbeat/echo/PS2, GHDL `--synth` of bring-up top).
  Core config not GHDL-synthesised (346 MB netlist/timeout
  history in `rtl/SYNTHESIS.md`).

## The gates that matter

1. Board facts/pinout/oscillator/voltages from the actual
   board revision — blocks all constraints.
2. Bring-up bitstream on hardware (SRAM first).
3. PLL + SoC `mtime` frequency fix (ticks per clk, reports
   10 MHz).
4. **Core memory interface**: combinational imem/dmem, no
   wait-state handshake — BRAM/DDR need a core adapter gated
   by trace-diff. This is the main hardware gate.
5. Single-core Gowin fit/timing — the first real LUT/Fmax
   numbers; everything before is estimate only.
6. SD real card, HDMI (incl. widening the 1-byte/clock
   scanout port; 720p60 XRGB ≈ 221 MB/s), Ethernet PHY shim,
   audio.
7. Quad: coherence/L2, PLIC contexts harts 1–3, SMP, then
   fit. Estimate only: 4× OOO likely exceeds the 138K-LUT
   class before SoC/interconnect; fallbacks are 1 OOO + 3
   little (little core not yet designed), 2× OOO, core-shrink
   generics (not yet present), or single-core on this board.
