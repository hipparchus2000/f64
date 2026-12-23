# rtl/peripherals/ — driver-logic blocks (VHDL-2008, simulation-verified)

Standalone peripheral logic that can be completed and proved in
GHDL before the Tang Mega board arrives. Nothing here is wired
into the core/SoC/quad/Tang top yet, no pins are invented, and
no board/timing/LUT/Fmax claim is made: generic GHDL synthesis
(`ghdl --synth`, no target) is only a "real RTL, not a
behavioural model" check. Register maps deliberately match the
SoC simulation contracts (DECISIONS #19 SD, #27 Ethernet) so
the BSP/LenaOS driver shape does not change when these blocks
replace the SoC-internal versions. Full status and the
board-gated remainder: `docs/PERIPHERAL-LOGIC.md`.

Run everything (plus `rtl/interfaces/run_tests.sh` for the
TMDS/I2S/RMII/DDR3-controller blocks these build on):

```
GHDL=/path/to/ghdl ./run_tests.sh
```

## Blocks

| File | What | Testbench |
|---|---|---|
| `f64_ddr3_model.vhd` | **Simulation-only** DDR3 device model: init-sequence discipline, per-bank open rows, tRCD/tRAS/tWR/tRRD checks, DM-masked storage, read-latency pipe, refresh deadline, sticky violation count. Not a PHY, not a datasheet. | via system/DMA TBs |
| `f64_sd_spi_host.vhd` | SD-over-SPI host, DECISIONS #19 registers/buffer/IRQ. INIT (CMD0/8/55/41/58/16), CMD17/CMD24 single block, CRC7/CRC16, error codes 1–9. | `tb_sd_spi_host.vhd` (behavioural card) |
| `f64_eth_mac.vhd` | Ethernet MAC, DECISIONS #27 registers/windows/counters/IRQ. TX pad+FCS, RX FCS check/strip, dest filter/promiscuous, drop-order counters. PHY-agnostic byte stream. | `tb_eth_mac.vhd` (RMII loopback + injection) |
| `f64_hdmi_tx.vhd` | Programmable raster timing (720p60 reset), shadow-latched mode change, vsync IRQ/frame count, 3× TMDS encoders + clock symbol, 10:1 LSB-first serialiser. | `tb_hdmi_tx.vhd` |
| `f64_dma.vhd` | One-channel MMIO memcpy DMA over the held-beat backend, head/tail partial beats, BAD_ALIGN error, progress + IRQ. | `tb_dma.vhd` (DDR→DDR via ctrl+model) |

`tb_ddr3_system.vhd` wires `rtl/interfaces/f64_ddr3_ctrl`
(now per-bank open rows, single-bank PRE, tRRD) to the device
model: 600 seeded-random beats vs a reference array, refresh
throughout, zero protocol violations.

## Board-gated (not done here, see docs/PERIPHERAL-LOGIC.md)

- **DDR3**: no PHY/calibration — Gowin DDR3 IP + fitted-part
  datasheet timings on the real SOM; controller is logic-only.
- **SD**: NEO slot proved as 1-bit SDIO only; SPI pin mapping,
  DAT1–3 and card-detect unknown (schematic needed).
- **Ethernet**: NEO PHY/interface/pins unknown; GbE implies
  RGMII, so the RMII shim is a logic stand-in, MAC is reusable.
- **HDMI**: DDC/EDID pins unknown, HPD direction unknown,
  PLL/OSERDES/output-standard are Gowin-stage items.
