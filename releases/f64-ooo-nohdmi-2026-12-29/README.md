# F64 single out-of-order, no HDMI, USB serial — Tang Mega 138K

29 December 2026

The first F64 out-of-order bitstream for the Tang Mega 138K. A single
64-bit out-of-order CPU in VHDL, talking over USB serial. No HDMI.
Core clock 3.125 MHz (50 MHz input divided by 16).

## Read the caveats first

- **Unprogrammed and hardware-untested.** This bitstream has never
  been loaded onto a board. Bring-up is still to come.
- **Extreme fit generics.** This is a bring-up instance, not the
  full chip: ROB 4, issue queue 2, load/store queue 2, fetch queue 2,
  BTB 8, TLB 2, 2-set direct-mapped caches, 64 KiB RAM, fetch/issue/
  dispatch/commit 1 per cycle, no floating point or vector, no
  paging/PMP/atomics, serial multiply, no HDMI or peripherals beyond
  UART/timer/GPIO. Performance is not representative of the design.
- **Clock resources 8/8.** Gated-clock-like core nets are promoted to
  global clock resources; all eight primary clock resources are used.
- **PR1014 warning.** Gowin warns that generic routing is used for
  `clk_in_d`, with possible excessive delay or skew.
- **Verification limits.** Area-cut versus baseline architectural
  commit traces were identical on nine directed GHDL tests plus a
  hand-encoded multiply-add program (cycle counts moved only where
  latency changed by design). Top-level boot/UART simulation, random
  tests and the full golden trace suite were not run on this
  configuration, and there is no hardware test yet.

## Numbers (Gowin PnR report, 29 December 2026)

- Logic: 91,062 / 138,240 (66%) — 87,753 LUT + 3,309 ALU
- CLS: 53,592 / 69,120 (78%)
- Registers: 11,720
- BSRAM: 32 / 340
- Timing: clk_sys Fmax **5.080 MHz** against the 3.125 MHz
  constraint; total negative slack 0.000; zero setup or hold
  violated endpoints (87,111 paths analysed)
- Routing completed with no unrouted-net error

## Bitstream

- `f64-ooo-nohdmi-tang-mega-138k.fs`, 37,645,227 bytes
  SHA-256: `7c1851904e39c8f79c83729c1e5efba41541f5cda3ba5d099289c321a1d2852b`
- `f64-ooo-nohdmi-tang-mega-138k.bin`, 4,698,624 bytes
  SHA-256: `7a0339a7565b1fadfd135e07b50ee28a3a225f50b62ad78e217790bfab7f9309`

## Building it yourself

VHDL source, constraints (`ooo_nohdmi.cst`, `ooo_nohdmi4.sdc`) and
`build_gowin.tcl` are in `source/`. Built with Gowin EDA
V1.9.11.03 Education, device GW5AST-LV138PG484AC1/I0 version B, top
`tang_mega_single_top`, VHDL 2008.

**Tool crash warning:** with `replicate_resources 1` and
`clock_route_order 1` together, Gowin V1.9.11.03 crashes
deterministically at routing start — an access violation in
gowin.dll at the same fault offset, four times out of four (three
IDE runs, one command-line reproduction). The build script sets
both options to 0, which routes cleanly. Which option, or their
combination, triggers the crash was not isolated.

— LenaOS Team
