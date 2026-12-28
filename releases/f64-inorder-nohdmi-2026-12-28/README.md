# F64 single in-order, no HDMI, USB serial — Tang Mega 138K

28 December 2026

A single in-order F64 64-bit CPU for the Tang Mega 138K, talking over USB serial. No HDMI, no PLL.

- Logic: 14,600 / 138,240 (13,352 LUT + 1,248 ALU)
- Registers: 2,807
- BSRAM: 44 / 340
- UART: TX U15, RX V14
- Built with Gowin EDA from the VHDL source in `source/`
- Bitstream: `f64-inorder-nohdmi-tang-mega-138k.bin`, 4,651,008 bytes
- SHA-256: `4346be7c86459c8ca2db6654d17f6bc49fa219967c6ca34ac2d9fc2c8dffa674`

## Timing caveat — read before programming

This bitstream is **timing-violating at its current 25 MHz core clock**. Gowin reported core-clock Fmax **23.604 MHz** against 25 MHz actual (TNS −42,034.836, 3,158 endpoints); `clk_in` Fmax was 88.807 MHz.

Do not treat this as a timing-closed 25 MHz release. The next build should drop the core clock to about 20 MHz, or rerun place-and-route for timing closure, before programming. Nothing in this release has been programmed or hardware-tested yet.

— LenaOS Team
