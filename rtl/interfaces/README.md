# rtl/interfaces/ — pre-board interface blocks (VHDL-2008)

Synthesisable-shaped interface RTL written ahead of the board, so
the SoC/main stream can wire them in when pins and parts exist.
Nothing here is connected to the core/SoC/quad/Tang top, and
nothing here makes a board, timing, LUT or Fmax claim: generic
GHDL synthesis (`ghdl --synth`, no target) is used only as a
"this is real RTL, not a behavioural model" check.

Run everything:

```
GHDL=/path/to/ghdl ./run_tests.sh
```

## Blocks

| File | What | Testbench |
|---|---|---|
| `f64_tmds_encoder.vhd` | One DVI/HDMI TMDS channel: 8b/10b encoder, XOR/XNOR stage, running-disparity inversion, four control tokens when `de_i=0` (disparity reset). 1 symbol/clk, registered out. | `tb_tmds_encoder.vhd` |
| `f64_i2s_tx.vhd` | Philips I2S transmitter. 32-bit frame stream (`{left,right}` 16-bit halves, `frame_len_i` valid bits/channel left-justified, valid/ready, one holding register), BCLK = clk/(2·`HALF_DIV`), 32 BCLK/frame, WS changes one BCLK before MSB, silence + `underrun_o` pulse on starvation. | `tb_i2s_tx.vhd` |
| `f64_async_fifo.vhd` | Gray-pointer dual-clock FIFO, FWFT read side. Used by the RMII shim for CDC. | via RMII TB |
| `f64_rmii_shim.vhd` | Byte-stream frames (sys_clk, no preamble/FCS) ↔ RMII dibits (ref_clk). TX store-and-forward (preamble/SFD added, IFG), RX SFD hunt + strip, `rx_last_o`/`rx_err_o`, sticky overflow flags. | `tb_rmii_shim.vhd` |
| `f64_ddr3_ctrl.vhd` | DDR3 controller **skeleton** behind the held-beat backend protocol of `rtl/memory/f64_bram_backend.vhd` (valid held → ready pulse → valid drops). Init sequence shape, one open row per bank (single-bank PRE, tRRD), tRCD/tRP/tRAS/tWR waits, periodic refresh stalling the backend, command outputs, DM from size/lane. | `tb_ddr3_ctrl.vhd` |

## Verified (GHDL 4.1.0, `--std=08`)

- TMDS: 12 known vectors from an independent implementation of
  the DVI spec flowchart (incl. disparity counter values), all
  four control tokens, 4096 LFSR bytes decoded back in the TB
  with |disparity| ≤ 8 throughout.
- I2S: 96 BCLK samples checked bit-by-bit (framing, WS phase,
  previous-LSB cycle), len=8 masking, underrun silence, len
  clamp, outputs park low when disabled.
- RMII: TX wire bytes = 7×0x55, 0xD5, data (LSB dibit first);
  RX from mid-preamble CRS_DV, last/err flags, truncated frame
  with RX_ER; oversize TX frame truncated at FIFO depth with
  overflow flag; back-to-back queued frames; RX FIFO overflow.
  TB uses a 16-byte FIFO generic so truncation is reachable;
  default is 2048 bytes.
- DDR3: beat stalls through init, MRS order BA 2/3/1/0 then ZQ,
  ACT+WRITE, row-hit READ only, row-miss PRE+ACT+READ, read
  capture at `READ_LATENCY`, DM mask for size/lane, beat stalls
  through refresh. Also verified against the behavioural device
  model in `rtl/peripherals/` (per-bank rows, 600 random beats,
  zero protocol violations; see docs/PERIPHERAL-LOGIC.md).
- `ghdl --synth` succeeds for all four RTL tops (async FIFO RAMs
  inferred as RAM by GHDL's generic synth).

## Limits / not done

- **TMDS**: encoder only. No 10× serialiser, no differential
  driver, no HDMI data islands/TERC4, no audio, no scrambling,
  no pixel-clock generation. Three channels + clock channel
  still to assemble at integration.
- **I2S**: TX only, 16-bit slots only, no MCLK, no codec
  control bus (I2C/SPI), no RX. Clock master/slave undecided.
- **RMII**: 100 Mb/s only (CRS_DV held whole frame; 10 Mb/s
  toggling not handled), no FCS generation/check (MAC owns it),
  no MDIO/autonegotiation. TX max frame = FIFO depth
  (default 2048 B); longer frames truncate + flag. TXD/TX_EN
  registered on ref_clk rising edge — launch phase vs the PHY
  is a board timing decision.
- **DDR3**: skeleton, explicitly **no PHY and no calibration**:
  no DQS generation/capture, write levelling, read training,
  DLL or impedance control beyond issuing ZQCL. Per-bank open
  rows but no command reordering, no auto-precharge, ODT tied
  low. `READ_LATENCY` folds CAS + PHY capture into one number;
  `dq_o/dm_o` held over the write window. All timing generics
  and MRS values are placeholders in clk cycles, **not**
  datasheet values. Assumes one column access covers a 64-bit
  beat (burst/device-width undecided).
- **Async FIFO**: FWFT combinational read; large FIFOs may map
  to distributed RAM rather than block RAM on a real target.

## Pin / board unknowns (none invented here)

- Board research since: HDMI TX pairs, I2S and DDR3 pins
  proved (docs/TANG-MEGA-BOARD-RESEARCH.md). Ethernet on the
  NEO dock is unknown and the Pro board is RGMII, so the
  RMII shim may be the wrong shape for this board; its async
  FIFO and MAC-side stream remain reusable.
- Clock sources/rates: pixel clock and 10× serial clock, audio
  clock tree, RMII ref_clk source (PHY vs FPGA), DDR3 clock
  frequency (hence every real timing in cycles).
- Part choices: codec, Ethernet PHY, DDR3 device (width, speed
  grade, row/col/bank geometry, MRS/CL values).
- Electrical: TMDS termination/common-mode, RMII launch phase,
  DDR3 topology/termination/ODT policy.
