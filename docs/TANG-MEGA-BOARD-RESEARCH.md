# Tang Mega 138K board research — exact board, pins, unknowns

Date of research: 2026-12-23. Scope: authoritative sources only —
Sipeed wiki, Sipeed GitHub example/wikis, Gowin documents. No
third-party pin lists were used as evidence; where a pin is not in
an authoritative source I could read, it is labelled **unknown**,
not filled in from community projects. No RTL was changed for this
note. No F64 fit/timing claim is made anywhere in it.

Labels used throughout:

- **Proved** — stated in a cited Sipeed/Gowin source for this
  (non-Pro) board, or in a Sipeed example constraint file whose
  part number is the PG484A package.
- **Conflicting** — authoritative sources disagree, or an example
  in the non-Pro repo turns out to target the Pro board.
- **Unknown** — not established from an authoritative source read
  for this note. The Sipeed schematic / "All PIN Constraints"
  downloads exist (URLs below) but are directory listings whose
  contents could not be extracted as text in this session; several
  unknowns below are expected to be settled by downloading those
  files manually and reading the schematic PDF / constraint file
  directly. Do not treat any **unknown** pin as usable until then.

Order context (provided by Jeff, not independently verified here):
Tang Mega 138K Basic Package, listing GW5AST-LV138PG484A, 1GB DDR3,
NEO dock, DVI/microSD/GbE/USB3, £144.19+shipping, est.
31 Dec–7 Jan. What "Basic Package" includes (cables, PMOD_LED
module, acrylic, power supply) is **unknown** from authoritative
sources read here — check the parcel contents against the listing
on arrival, in particular whether a PMOD_LED module is included,
because several Sipeed examples indicate status on that module,
not on dock LEDs (see LEDs).

## 1. Which board this is — and is not

**Proved.** The non-Pro Tang Mega 138K is a system-on-module (SOM,
35mm x 45mm) plus a dock board Sipeed calls **TANG MEGA NEO**; the
same NEO dock is shared with the Tang Mega 60K. The SOM FPGA is
GW5AST-LV138PG484A (overview gives the fuller
GW5AST-LV138PG484AC1/I0). Dock features per Sipeed: 1x DVI(HDMI)
supporting RX and TX, 1x 1000Mbps Ethernet, 1x SD slot
(1-bit SDIO/MMC or SPI), USB3 via CH569 (16bit HSPI, SuperSpeed
5Gbps), PCIe 1-lane @ 5Gbps on the dock table (board-features
list says "PCIe 2.0 x 4" — see conflicts), 2x PMOD multiplexed
with DVP and the top 2x20P headers, RGB888 LCD interface, mic
array interface, speaker connectors (2x 3W stereo), 3.5mm
headphone (stereo, no mic), MS5351 clock generator for SerDes
reference (controlled via onboard UART), USB JTAG & UART, power
button (hold 2 seconds), 12V DC5521, 3.7V Li-ion charge
management. SOM: 1GB DDR3 (512MB x 2), 128/64Mbit flash x1,
JTAG+UART on a JST SH1.0 8-pin connector, hard RISC-V AE350 SoC.
Sources: [S1], [S3] (60K page states the shared NEO dock).

**Proved — the Pro is a different board.** Tang Mega 138K Pro:
GW5AST-LV138FPG676A / GW5AST-LV138FPG676AC1/I0, SOM 50mm x 70mm,
2x SFP+, PCIe 3.0 x4, 2x DVI RX and 2x DVI TX (mutually
occupied), 3x PMOD, M.2 socket, 2x MS5351, 128Mbit flash x2,
6 LEDs, 4 buttons. If the parcel contains SFP+ cages or a
70mm SOM, it is not the board Jeff ordered. Source: [S2].

**Conflicting — Sipeed's own non-Pro page mislabels the chip.**
The non-Pro wiki "Precautions" table says "The specific model of
the FPGA chip used by Tang Mega 138K is GW5AST-LV138FPG676A.
Please select the package model PBG484A & Device Version: B/C in
the IDE" [S1]. FPG676A is the Pro package [S2]; PBG484A is also
not the Gowin package name (PG484A / PBGA484A in example files).
The same page's overview, SOM table and FAQ device-selection text
say GW5AST-LV138PG484AC1/I0 (FAQ prints "C1/10" with a digit
zero). Treat the Precautions line as a copy-paste error from the
Pro page; the PG484A reading is corroborated by every PG484A
example constraint header in [S5] and by Gowin's package table
(PG484A = PBGA, wire bond, 1.0mm, 23x23mm, 297 I/O (143 true
LVDS pairs), 4 transceivers, no MIPI D-PHY hardcore) [G1].
Note the wiki SOM table says "Total I/O Bank < 10" and
"Transceivers 4, 270Mbps-8.0Gbps" while its overview says
"eight high-speed transceivers"; Gowin DS1239 says GW5AST-138
has six GPIO banks (Bank2–7) plus configuration Bank 10, and
the PG484A package exposes 4 transceivers [G1]. Use Gowin's
numbers for the device; the wiki overview sentence appears to
describe the die/Pro package, not this SOM.

**Conflicting — PCIe width.** Wiki board-features: "PCIe 2.0 x 4";
wiki dock table: "PCIe 1, 1-lane @ 5Gbps" [S1]. The Sipeed PCIe
example readme says the demo supports x1/x2/x4 Gen2/Gen3 on the
board's PCIe AIC interface and was tested on the non-Pro board
(mainchip printed there as "GW5AST-LV138PGG484AC1/10" — another
typo — or GW5AST-LV138PG484AES) [S5: pcie_dma_demo/readme.md].
Which lanes are actually routed on the NEO dock gold finger is
**unknown** from text sources read here; schematic needed.
Not needed for F64 bring-up.

**Also distinct:** Tang Console / Retro Console is a different
dock for the same 138K/60K SOMs [S4]. Some Sipeed example notes
mention Console explicitly (DDR3 LED on V13 is described as a
Console Dock LED [S5: ddr_memory/README.md]); do not assume
Console dock details apply to the NEO dock. The SOM-level pins
(clock, DDR3, UART) are shared because they are on the SOM;
dock-level pins (LEDs, buttons, Ethernet, SD, HDMI, audio) are
dock-specific and each is labelled below by which dock the
evidence actually covers.

## 2. Board / SOM revision variants — check on arrival

**Proved variants that affect bring-up:**

- **Device version B vs C** (silicon revision, not board rev).
  Only version C supports SSRAM by default; on B, Gowin disabled
  SSRAM due to a silicon defect (officially since IDE 1.9.10.x),
  and using it on B requires selecting VCC=1.0V and raising core
  voltage 0.9V→1.0V in hardware [S1]. Identify from the FPGA
  laser marking: third line, fifth character [S7]; DS1239
  equivalently says the fifth character of the date code
  indicates device version [G1]. The IDE device version must
  match the actual chip (B/C) [S1], and prebuilt example
  bitstreams are version-specific: the current DDR3 example
  source targets version C; for B, change the device model and
  regenerate **all** Gowin IPs [S5: ddr_memory/README.md].
  Which version Jeff's board has: **unknown** until it arrives.
- **Flash size.** 128/64Mbit x1 on the SOM; "128Mbits Flash
  version available with the Anniversary Update (Oct. 2025) and
  for all later releases" [S1]. A board shipped Dec 2026/Jan 2027
  is therefore expected to be 128Mbit, but that is an inference
  from the date, not proved for this unit — read the flash chip
  marking / programmer ID on arrival.
- **Board version numbers** (printed on the back of the board,
  below the DIP switch [S5: pcie_dma_demo/readme.md]). Numbers
  appearing in Sipeed examples: dock version 31000 (pmod_fan
  "Not working for version 31000 due to hardware design"
  [S5: readme.md]); cam_dvi applicable to "Tang Mega 138k Dock
  (Version 31002 or later)" and SOM "Version 30153 or later"
  [S5: cam_dvi/readme.md]; DDR3 test applicable to SOM
  standalone "Version 30153 or later, both VerB & VerC", dock
  "Version 31004 or later", Console "33001C or later"
  [S5: ddr_memory/README.md]; PCIe auto-power-on modification
  (solder/short R190 or R191) needed on 138K/60K boards
  **before version 31005** [S5: pcie_dma_demo/readme.md].
  So: record both SOM and dock version numbers on arrival;
  if dock < 31005, PCIe-host use needs the R190/R191 mod, and
  if dock < 31004 the current DDR3 example is not stated to
  apply. Whether the version numbering is dock-only or
  SOM+dock combined beyond those statements: **unknown**.
- **Speed grade — conflicting.** Wiki overview/FAQ:
  GW5AST-LV138PG484AC1/I0 [S1]. Older (Mar 2024) Sipeed example
  constraint headers: "Part Number: GW5AST-LV138PG484AC2/I1,
  Device Version: B" (sd_card, audio_i2s, pmod_led, pwm_fan
  .cst files [S5]). Newer DDR3 example header (2026):
  "GW5AST-LV138PG484AC1/I0, Device Version: C"
  [S5: ddr_memory/ddr_memory_test_uart/src/ddr3_1v4_hs.cst].
  Engineering-sample parts (…PG484AES) also appear in example
  readmes [S5: cam_dvi/readme.md, pcie_dma_demo/readme.md].
  Gowin ordering: LV = 0.9V/1.0V core, 138 = 138.24K LUTs
  (density code only; no fit claim), PG484A = PBGA484 1.0mm,
  C1/I0 = slowest grade, C2/I1 = fastest; C=commercial
  (85°C max), I=industrial (100°C max), screened to industrial
  standards so one device carries both codes [G1]. Which grade
  is fitted to Jeff's SOM: **unknown** — read the chip marking.
  For IDE project creation this matters only as the exact part
  string; Sipeed examples exist for both C1/I0 and C2/I1, so
  match the marking rather than copying an example header.

## 3. Clock / oscillator

- **Proved: 50MHz on ball V22, LVCMOS33, BANK_VCCIO=3.3.**
  Evidence: sd_card example names it `clk_50M` at V22 and its
  SDC is `create_clock -period 20` on that port; CH569 example
  names it `pad_i_clk_50MHz` at V22; DDR3 example readme:
  "feeds the 50 MHz `clk` input on V22 into `gowin_pll`"
  (stated for Console, same SOM); cam_dvi/joycon/ws2812/
  pwm_fan/hdmi examples all constrain `clk` to V22 LVCMOS33
  [S5]. Oscillator part number, tolerance, and whether it is
  on SOM or dock: **unknown** (schematic). The PCIe readme
  calls it "the oscillator clock input pin V22 on the SOM"
  and warns V22 is **not a GCLK pin** — expect Gowin warning
  PR1014 (generic routing for clock); Sipeed says it can be
  ignored for that design [S5: pcie_dma_demo/readme.md].
  For F64: route V22 into a PLL / global buffer deliberately;
  do not assume dedicated clock routing.
- MS5351 (1x on NEO dock) provides SerDes RefClk, controlled
  via onboard UART (i.e. by the BL616 debugger) [S1]. Its
  output frequencies / programming for PCIe/USB3: **unknown**
  from sources read here. Not needed unless SerDes is used.
- On-chip oscillator: Gowin OSC IP is used by audio/pmod_led
  examples instead of V22 [S5]; frequency accuracy for UART
  baud etc. not established here — use V22 for F64.

## 4. Reset, buttons, switches

Wiki dock table: Buttons 3+1 = 3x User-KEY + 1x Reconfig-KEY,
plus a separate power button (hold 2s) [S1]. Pin evidence from
Sipeed examples (all LVCMOS33 unless noted):

| Signal (example name) | Ball | Evidence | Status |
|---|---|---|---|
| KEY.0 / `rst_n` | AA13 | cam_dvi readme "1 button KEY.0(AA13)"; cam_dvi + dvp_rgb .cst `rst_n` AA13 PULL_MODE=UP | Proved (NEO dock) |
| KEY.1 / `rst_n` / `key_in` | AB13 | pcie readme "1 button KEY.1(AB13)"; sd_card/joycon/ws2812/pwm_fan/pcie .cst AB13 PULL_MODE=UP | Proved (NEO dock) |
| `rst` / `key1_F4` (audio top comment: S2 key) | F4 | audio_i2s .cst `rst` F4 IO_TYPE=LVCMOS15 BANK_VCCIO=1.5; DDR3 .cst `key1_F4` F4 LVCMOS15 PULL_MODE=DOWN BANK_VCCIO=1.5 | Proved pin; **conflicting** pull (NONE vs DOWN) and polarity handling (audio top inverts it: `rst_n = !rst`) |
| Reconfig-KEY | — | wiki counts it; no example constrains it (it presumably drives FPGA reconfig, not user IO) | Unknown pin; do not use as user reset |
| Power button | — | hold 2s toggles power; next to HDMI port per wiki FAQ [S1] | Not an FPGA user input (proved as behaviour; pin unknown) |

Notes: AA13/AB13 are active-low in examples (`rst_n`, pull-up).
F4 sits in a 1.5V bank (same bank voltage as DDR3) — constraining
it LVCMOS33 would be wrong; both examples use LVCMOS15. Which
physical silkscreen labels (S0/S1/S2…) correspond to
AA13/AB13/F4: **partially proved** — KEY.0=AA13, KEY.1=AB13,
"S2"=F4 in one comment; sd_card top comment says "press S1 to
start" for its AB13 `rst_n`, consistent with KEY.1=S1. Verify
against silkscreen on arrival. There is no proved dedicated
board reset supervisor output to the FPGA; F64 reset should be
derived from a button + PLL lock + power-on counter in fabric.

**DIP switch.** Sipeed system_report: pins [1:3] = Boot
Mode[0:2], pin [6] = DBG_EN (off: debug device not found; on:
debug connection established) [S5:
system_report/bootmode_dip_switch.md]. Wiki FAQ: check DIP
position (photo) before burning to flash [S1]. Functions of
DIP pins 4, 5 and any beyond 6, and the exact boot-mode
encoding / correct positions for SRAM vs flash boot:
**unknown** from text read here (the wiki shows it as an
image). Photograph the as-delivered DIP positions before
changing anything.

## 5. UART / USB-serial

- **Proved: FPGA UART TX = U15, RX = V14, LVCMOS33,
  BANK_VCCIO=3.3, PULL_MODE=UP** [S5:
  ddr_memory/ddr_memory_test_uart/src/ddr3_1v4_hs.cst:
  `uart_tx` U15, `uart_rx` V14]. That example runs UART
  115200 8N1 via the onboard debugger's Virtual COM Port
  ("usually the one with the higher number") and echoes input
  [S5: ddr_memory/README.md]. This is the UART to use for F64
  bring-up.
- **Conflicting / do not use:** sd_card example drives its
  print UART `txp` on R19 [S5: sd_card pin.cst/top.sv]. R19 is
  also `led[1]` in pmod_led and `leds[6]` in joycon examples
  (PMOD LED area). So R19 is not the USB-serial TX; the sd_card
  example's UART output presumably goes to a PMOD/header pin
  for an external adapter. Label R19-as-UART **not proved** for
  the onboard debugger path.
- USB side: onboard debugger is a BL616 MCU (Mega NEO row in
  Sipeed's debugger table; firmware serial 2025030317 listed)
  [S6]. Wiki FAQ: debugger presents as USB Converter A/B plus
  a COM port; reinstall FTDI drivers if UART fails; if baud is
  4x set value or garbled, update debugger firmware [S1][S7].
  Sipeed common-doc: the debugger serves JTAG and UART; using
  its UART function disables JTAG until the Type-C cable is
  replugged [S7]. Exact USB VID/PID and which converter
  channel is JTAG vs UART on the NEO dock: **unknown** from
  sources read here — enumerate on arrival. DEBUG-USB2 is the
  marked debug USB-C connector on the NEO dock top side, with
  the debugger Update Button below it [S6]. This USB2 debug
  port is distinct from the USB3 (CH569) port.

## 6. LEDs

Wiki dock table: LEDs 4+8 = 4x Battery-Indicator + 8x PMOD_LED,
plus 1x WS2812 (shares pin with aRGB strip connector) [S1].
The 8 "PMOD_LED" are on a plug-in PMOD LED module, not
necessarily fitted — cam_dvi/pcie readmes: "You need a
PMOD_LED module… plug the module into the LEFT connector near
the board edge", LED0 far right (pcie: next to HDMI) [S5].

Proved pins (LVCMOS33, BANK_VCCIO=3.3):

- PMOD LED module 8 LEDs (joycon `leds[0..7]`, cam_dvi
  `state_led[0..4]` subset agrees): T18, R18, R17, P16, U21,
  T21, R19, P19 [S5: joycon/src/Joycon.cst,
  cam_dvi/cam2dvi/src/138K_DOCK.cst]. Bit order vs physical
  LED0..7: cam_dvi LED0 = state_led[0] = T18 (far right);
  joycon leds[0]=T18 likewise. Proved as example mapping;
  physical left/right order beyond that: verify visually.
- pmod_led example drives 16 `led[0..15]`: P19,R19,T21,U21,
  P16,R17,R18,T18 plus Y21,Y22,AB21,AB22,AA20,AA21,AA19,AB20
  [S5: pmod_led eda_proj.cst]. The second eight overlap DVP
  camera pins in cam_dvi (e.g. AB22=cmos_pwdn, Y21=cmos_vsync)
  — i.e. both PMOD/header positions multiplexed with DVP.
  Only the first eight are the LEFT-connector PMOD_LED mapping
  above; treat the other eight as header/DVP pins, not LEDs,
  unless a second module is fitted there.
- WS2812 / aRGB: J16, BANK_VCCIO=3.3, DRIVE=8
  [S5: ws2812 eda_proj.cst]. Proved.
- `led` W21 (audio_i2s .cst, LVCMOS33 DRIVE=8) and `led_V13`
  V13 (DDR3 .cst, LVCMOS33 PULL_MODE=UP DRIVE=4): single-LED
  pins in examples. DDR3 readme calls V13 a green LED on the
  **Console** Dock; whether V13/W21 are dock LEDs on the NEO
  dock, SOM LEDs, or header pins: **unknown/conflicting**.
  Wiki FAQ mentions an "SOM indicator light" and four dock
  indicator lights (battery) [S1] without pins. For F64
  heartbeat, safest proved-visible outputs are WS2812 (J16,
  needs WS2812 timing) or a PMOD LED pin if the module is in
  the parcel; otherwise verify W21/V13 on the actual board
  (schematic / continuity / blink test) before relying on them.
- Battery-indicator LED pins: **unknown** (presumably driven
  by power-management, not FPGA).

## 7. SD card (microSD)

- Wiki: SD slot 1x, "1-bit SDIO/MMC or SPI mode" [S1].
  (Jeff's listing says microSD; wiki says SD slot — form
  factor to confirm on arrival.)
- **Proved pins** (sd_card example, LVCMOS33 BANK_VCCIO=3.3):
  `sdclk` V15, `sdcmd` Y16, `sddat0` AA15 [S5:
  sd_card/eda_proj/src/pin.cst]. The example is a 1-bit
  SD reader (sdclk/sdcmd/sddat0 only) printing over UART.
- **Unknown:** DAT1/DAT2/DAT3 pins (no Sipeed example read
  here constrains them; wiki's "1-bit" wording suggests they
  may not be routed to the FPGA at all), card-detect pin,
  and the SPI-mode signal mapping (which of CMD/DAT0 is
  MOSI/MISO/CS in SPI mode is not stated in the example —
  do not invent; the 1-bit SDIO mapping above is the proved
  path, and SPI mode needs the schematic). Pull-ups on
  CMD/DAT0: example uses PULL_MODE=NONE, so any pull-ups are
  on-board or absent — **unknown**.

## 8. HDMI / DVI

- Wiki: DVI(HDMI) 1x, "DVI supports both RX and TX"; board
  features "HDMI TX/RX x 1" [S1]. One connector, direction
  presumably selected by design/bitstream; how RX vs TX is
  switched electrically (mux, termination): **unknown**.
- **Proved TX TMDS pairs** (hdmi_colorbar + cam_dvi .cst agree;
  cam_dvi readme says tested on non-Pro Tang MEGA 138K,
  720p60/30 TMDS via HDMI connector):
  - data0: J14,H14
  - data1: J15,H15
  - data2: K17,J17
  - clock: G15,G16
  Pair order as written in IO_LOC (P,N). **Conflicting IO
  attributes:** hdmi_colorbar uses IO_TYPE=LVCMOS33D
  PULL_MODE=NONE DRIVE=8; cam_dvi uses only PULL_MODE=NONE
  DRIVE=3.5 (no IO_TYPE, i.e. default/LVDS-style drive).
  Both are Sipeed examples for this board; which is correct
  for the fitted termination network is **unknown** — check
  schematic; do not mix. (Gowin DS1239 lists LVCMOS33D as a
  3.3V differential-capable output standard [G1]; true LVDS25
  is 2.5/3.3V bank [G1]. Bank voltage for these pins is not
  stated in either .cst — **unknown**.)
- **HPD: K13** controls the HDMI HPD signal; cam_dvi readme
  says if the monitor shows no signal, manually pull up HPD,
  "On this board, K13 is responsible for controlling the HPD
  signal" [S5: cam_dvi/readme.md]. Direction/polarity/pull:
  **unknown** beyond that sentence.
- **Unknown:** DDC (SCL/SDA for EDID), CEC, HDMI 5V control,
  and all RX TMDS pins. The commented-out second channel in
  hdmi .cst (`tmds_d_p_1` D19,C19 / M15,L15 / J25,J26, clock
  K20,J20) is **not proved** for the NEO dock — the hdmi_svo
  project IP headers target the Pro FPG676A package, so those
  commented pins are most likely Pro leftovers. Do not use.
- Gowin DVI TX/RX IP exists (IPUG938; GW5AST-138 C1/I0 row
  lists 80MHz max pixel clock / 1280x720@60 in its recommended
  reference rates — that is a Gowin IP reference figure, not
  an F64 claim) [G3]. Sipeed cam_dvi uses a DVI_TX_Top IP
  block [S5]. For F64, TMDS encoding in VHDL + these pins is
  the proved electrical path; DDC/EDID remains unknown.

## 9. Ethernet

- Wiki: Ethernet 1x 1000Mbps [S1]. That is all the wiki says:
  PHY part, interface type, and pins are **not** stated there.
- **Conflicting / not proved for NEO:** the only Ethernet
  example in the non-Pro repo, udp_rgmii_send, states in its
  readme that the implementation environment is the
  **138K PRO DOCK**, sends via RGMII to an **RTL8211F**, and
  its IP headers target GW5AST-LV138FPG676AC1/I0 (Pro package)
  [S5: udp_rgmii_send/README.md, eda_proj/src/top.cst,
  gowin_pll/GMII_pll.mod]. Its TX-side pins (RGMII_GTXCLK F20,
  PHY_CLK V19, TXD[0..3] D21,E21,D22,E22, TXEN F21,
  RGMII_RST_N W20, all LVCMOS33; rst_n AA13, sys_clk V22) are
  therefore **Pro-board evidence only**. They may or may not
  coincide with the NEO dock routing — **unknown**, and they
  must not be copied into an F64 .cst for Jeff's board without
  schematic confirmation. (This note deliberately does not
  present them as NEO pins.)
- **Unknown for NEO dock:** PHY part number, RGMII vs other
  interface (RGMII is proved only for Pro), RX pins
  (RXC/RXCTL/RXD), TX pins, PHY reference clock source/pin,
  PHY reset pin/polarity, MDC/MDIO pins and PHY address/straps,
  IO voltage of the PHY interface bank. All of these need the
  NEO schematic / All-PIN-Constraints download [S1 resources]
  or reading the PHY chip marking on arrival (part number
  only; pins still need schematic).
- Consequence for the existing F64 skeleton: its Ethernet
  stub must stay a stub (RMII assumption in
  TANG-MEGA-READINESS.md is **not** supported by any source
  read here — even the Pro board is RGMII, not RMII).

## 10. DDR3

- **Proved:** 1GB DDR3 = 512MB x 2 on the SOM [S1]; DDR3
  interface speed listed as 800 (Mbps) for this board/package
  [S1], matching Gowin DS1239's GW5AST-138 DDR3 800Mbps table
  entry (the 1,333 figure on the Pro page / generic SSTL15
  text does not apply to the PG484A board) [G1][S2].
  Sipeed DDR3 example: MEMORY_CLK=400 (MHz), CLK_RATIO=1:4,
  module DDR3_Memory_Interface_Top, IP type ddr3 version 3.0,
  target_device=gw5ast138c-007 in the checked-in .ipc [S5:
  ddr_memory/.../ddr3_memory_interface.ipc]. Gowin IPUG281:
  DDR3 Memory Interface IP supports x8/x16 chips, data path
  widths including 32 bits, and 1:4 clock ratio for
  GW5AST-138 [G2].
- **Chip part number: unknown** from authoritative sources
  read here. The DDR3 readme mentions an independent test on
  a "30354 1 GB Hynix SOM" (Console) and "both onboard DDR3
  memory devices (labeled W and R)" [S5: ddr_memory/README.md]
  — so Hynix devices on at least some SOMs, exact part
  (density/width/speed bin) **unknown**. Read both chip
  markings on arrival; the IP timing parameters in the .ipc
  (tRAS/tRC/tRCD/tRP/tRFC etc.) are Sipeed's chosen values,
  not a substitute for the fitted part's datasheet.
- **Proved pins** [S5: ddr3_1v4_hs.cst, Device Version C,
  C1/I0 header; cam_dvi 138K_DOCK.cst agrees on all pins
  checked, differing only in DRIVE 12 vs 8 on address/command
  — **conflicting drive strength**, schematic/IP guidance
  needed]. All SSTL15 (diff: SSTL15D), BANK_VCCIO=1.5,
  PULL_MODE=NONE:
  - bank[2:0]: M6, P2, P5
  - addr[14:0]: D1, K1, K4, H3, L1, H5, J5, J1, G3, H2, J2,
    J4, G2, K2, M1 (addr[15] R1 is commented out in both
    files — not used / not proved routed)
  - odt M2, cke K6, we M5, cas L4, ras L5, cs P4,
    reset_n L6, ck L3,K3 (SSTL15D pair)
  - dm[3:0]: W1, T6, V7, AA4
  - dq[31:0]: Y2,U1,V2,U2,U3,T1,Y1,W2, T5,V5,T4,Y6,R4,U6,R6,U5,
    Y9,AB6,W9,AB8,Y7,AB7,Y8,AA8, AB1,AB5,AB2,AA1,V4,AA5,AB3,Y4
    (dq31 first, descending)
  - dqs[3:0] pairs: R3,R2 / W6,W5 / V9,V8 / Y3,AA3 (SSTL15D)
  - Placement constraints in the same file: PLL at PLL_L[0],
    DDR DLL at DDRDLLM_BL, fclkdiv at LEFTSIDE[4] (INS_LOC) —
    these are part of Sipeed's working example; keep them if
    reusing that IP configuration.
- Inference (labelled as such): one cs/cke/odt/ck set with
  32 DQ + 4 DM/DQS byte lanes means the two x16 devices form
  a single 32-bit-wide array, not two independent memories.
  This follows from the proved pin list; chip-internal
  organisation still needs the part marking.
- **Controller IP:** Gowin DDR3 Memory Interface IP
  (IPUG281) [G2], generated per device version — regenerate
  for B vs C and for the exact part; do not reuse a generated
  netlist across device versions [S5: ddr_memory/README.md].
  The generated IP is vendor Verilog; F64 is VHDL-only, so a
  VHDL wrapper/instantiation boundary and mixed-language
  synthesis in the Gowin IDE must be verified in the tool —
  **unknown** from sources read here, and no performance
  claim is made. User-interface width/timing: see IPUG281
  and the example top [S5: ddr_memory/ddr_memory_test_uart/
  src/top.v]; not summarised here to avoid transcription
  errors — read before designing the F64 memory adapter.

## 11. Audio

- Wiki: speaker connectors 2x (stereo, 2x 3W), 3.5mm headphone
  stereo without mic [S1]. DAC/amplifier part numbers:
  **unknown** (schematic/BOM).
- **Proved I2S pins** (audio_i2s .cst, LVCMOS33 BANK_VCCIO=3.3
  PULL_MODE=UP DRIVE=8): HP_BCK Y17, HP_WS AB17, HP_DIN AA16,
  PA_EN AB16 [S5: audio_i2s/eda_proj/src/audio.cst]. Example
  top: BCK ≈1.536MHz, WS low = left channel, 16-bit samples
  in 32-BCK frames [S5: audio_i2s top.v].
- **Conflicting PA_EN polarity:** audio top comment says
  "PA_EN, high level effective" but the code assigns
  `PA_EN = 1'b0` with comment "PA always on" [S5]. So either
  the enable is active-low on this dock or the example is
  wrong; **unknown**. Test at low volume / measure before
  driving AB16 high continuously. Whether speaker and
  headphone share this I2S stream / PA_EN: **unknown**.
- Mic array interface exists [S1]; its pins are **unknown**
  (no example read here constrains them). No audio input path
  is proved.

## 12. JTAG / programming / flash

- **Proved:** onboard BL616 debugger on NEO dock provides
  USB JTAG + UART via DEBUG-USB2 (USB-C) [S1][S6]; SOM also
  has JTAG+UART on JST SH1.0 8-pin connector [S1] (pinout of
  that connector: **unknown** from text read here).
  Sipeed system_report shows Gowin Programmer talking to
  "USB Debugger A/0/13089/null@15MHz", target GW5AST-138B
  ID code 0x0001081B, SRAM erase/program OK [S5:
  system_report/fpga_programmer.md] — that ID/version is that
  test board's, not a guarantee for Jeff's unit.
- **IDE/programmer versions — conflicting wiki text.**
  Getting-started: educational IDE ≥ V1.9.9, commercial
  ≥ V1.9.11.03; flash via "exFlash Erase, Program through
  GAO-Bridge 5A" (≥V1.9.11.03) or "GAO-Bridge Arora V"
  (≥V1.9.12); standalone Programmer 1.9.12 SP1 recommended
  [S1]. FAQ on the same page swaps the numbers ("commercial
  ≥1.9.9, educational ≥1.9.11.03") [S1]. DDR3/cam examples
  state Gowin EDA V1.9.12.02_SP1 [S5]. Use ≥1.9.12.02_SP1
  class tools and verify device support for the exact
  B/C + grade in the installed IDE; licence route (education
  vs commercial vs Sipeed online licence server) is described
  on the wiki [S1] — server details not copied here.
  Pro board is commercial-IDE-only [S2]; non-Pro is stated
  education-supported [S1] — another check that the right
  board arrived.
- Dual-purpose pins: PCIe example troubleshooting — LED pins
  can hit "dedicated pin (CPU/SSPI)" errors; fix is
  Project→Configuration→Dual-Purpose Pin, check "Use SSPI as
  regular IO" / "Use CPU as regular IO" as applicable [S5:
  pcie_dma_demo/readme.md]. Expect this for PMOD LED pins.
- Flash boot: DIP switch boot-mode pins + DBG_EN (section 4);
  exact positions **unknown** from text (wiki photo) [S1][S5].
  First bring-up should be SRAM programming (volatile), flash
  only after DIP positions are confirmed from the board/wiki
  photo. openFPGALoader is mentioned in wiki FAQ ("try update
  debugger firmware") [S1]; board name/flags for this dock:
  **unknown** from authoritative sources read here.
- Debugger firmware update: BouffaloLabDevCube, BL616/618,
  DFU via Update Button below DEBUG-USB2; Mega NEO firmware
  serial listed 2025030317 [S6]. Only update if UART/JTAG
  misbehaves (4x baud symptom [S1]).

## 13. Voltages / IO standards / power

- **Proved:** GPIO header IO voltage is 3.3V; exceeding it
  permanently damages the PCBA [S1]. Most dock IO in examples
  is LVCMOS33 BANK_VCCIO=3.3; DDR3 bank is SSTL15/SSTL15D
  BANK_VCCIO=1.5; F4 key is LVCMOS15 BANK_VCCIO=1.5 [S5].
  Gowin DS1239: each bank has independent VCCIO
  (3.3/2.5/1.8/1.5/1.35/1.2/1.0V options), VCCX aux 1.8V,
  LVCMOS33 VCCIO 3.135–3.465V, SSTL15 VCCIO 1.425–1.575V
  with VREF 0.75V nominal [G1]. Which physical bank each
  dock signal sits in (beyond the BANK_VCCIO values in the
  .cst files) and the HDMI bank voltage: **unknown** —
  UG1102 package/pinout guide [G4] + schematic needed before
  adding any new IO to a bank.
- Core voltage: LV = 0.9V/1.0V [G1]; SSRAM-on-B caveat in
  section 2. Actual fitted core rail on the SOM: **unknown**
  (Sipeed system_report power measurements on their test
  board: +3V3 3.32V, +1V8 1.83V, Core_0.9V measured 0.95V,
  Core_1.5V 1.54V, Core_1.8V 1.86V, Core_3.3V 3.40V,
  DDRVTT 0.78V, idle, 5V USB input [S5:
  system_report/power_supply.md] — one board, idle, not a
  specification).
- Power inputs: 12V DC5521, USB 5V (debug + USB3 ports),
  3.7V Li-ion with charge management [S1]. Wiki FAQ: if
  power is insufficient (indicators cycle), use both USB3 +
  USB-DEBUG 5V, or 12V DC (USB-C-to-12V accessory needs a PD
  source with 12V output), or battery ≥3.6V / ≥600mA
  continuous [S1]. Power button hold 2s; board may appear
  dead (only 4 dock indicators) until held [S1]. Whether
  Jeff's Basic Package includes a 12V supply: **unknown**.
  Plan on dual-USB or a 12V supply for DDR3/HDMI work.

## 14. Example projects / constraints (Sipeed, authoritative)

Repo: https://github.com/sipeed/TangMega-138K-example
(commit read: 77e500376807c1e11e16f18d35b21f839b1cda6f).
Relevant directories [S5]: `ddr_memory` (DDR3+UART test,
current, version-C source), `cam_dvi` (DVP+DDR3+HDMI TX,
NEO-tested), `hdmi_colorbar`, `hdmi_svo` (IP headers are Pro
package — caution), `sd_card` (1-bit SD), `audio_i2s`,
`pmod_led`, `ws2812`, `pwm_fan` (not on dock 31000),
`joycon`, `ch569_hspi2cdc` (USB3 CH569 HSPI),
`pcie_dma_demo` (Gen2/Gen3), `udp_rgmii_send` (**Pro board**,
see Ethernet), `system_report` (DIP switch, programmer log,
power measurements), `lcd_rgb666_screen`, `dvp_rgb`.
Constraint files cited above are under each project's
`eda_proj/src/` (or `src/`) as named in the sections.
Wiki hardware resources (schematics, BOM, dimensions, 3D,
chip manuals, All PIN Constraints) are linked from [S1] as:
https://dl.sipeed.com/shareURL/TANG/Mega_138K_60K/02_Schematic
https://dl.sipeed.com/shareURL/TANG/Mega_138K_60K/08_Misc
(the second is the "All PIN Constraints" link target as
fetched; other resource links are on the wiki page).
Downloading and reading those two is the single highest-value
next step: it should settle Ethernet, HDMI DDC/RX, SD DAT1-3,
audio parts/PA_EN, LED W21/V13, DIP encodings, bank voltages,
and DDR3 chip / oscillator / PHY part numbers.

## 15. What this means for F64 bring-up (no RTL changed here)

Proved enough to constrain a first bitstream (SRAM-loaded):
clk V22 50MHz LVCMOS33; reset from AA13 or AB13 (active-low,
pull-up) and/or F4 (LVCMOS15, polarity to confirm); UART
TX U15 / RX V14 LVCMOS33 115200 8N1 via BL616 VCP; heartbeat
on WS2812 J16 or PMOD LED T18…P19 if module fitted (W21/V13
unverified). SD 1-bit (V15/Y16/AA15), HDMI TX pairs + HPD K13,
audio I2S (Y17/AB17/AA16, PA_EN AB16 polarity unknown), and
the full DDR3 pin set + Gowin DDR3 IP configuration are
proved at pin level, subject to device-version (B/C) IP
regeneration and the drive-strength / TMDS-attribute
conflicts noted. Ethernet is **not** proved for this dock at
all — keep it stubbed until the schematic is read. F64 stays
VHDL-only; vendor IP (DDR3, PLL, DVI) wrappers are the
boundary to verify in the Gowin IDE. No LUT, Fmax, or
hardware-working claim is made in this note.

## Sources

- [S1] Sipeed wiki, Tang Mega 138K Dock (non-Pro):
  https://wiki.sipeed.com/hardware/en/tang/tang-mega-138k/mega-138k.html
- [S2] Sipeed wiki, Tang Mega 138K Pro Dock:
  https://wiki.sipeed.com/hardware/en/tang/tang-mega-138k/mega-138k-pro.html
- [S3] Sipeed wiki, Tang Mega 60K Dock (shared NEO dock):
  https://wiki.sipeed.com/hardware/en/tang/tang-mega-60k/mega-60k.html
- [S4] Sipeed wiki, Tang Console:
  https://wiki.sipeed.com/hardware/en/tang/tang-console/mega-console.html
- [S5] Sipeed GitHub examples (paths cited inline):
  https://github.com/sipeed/TangMega-138K-example
- [S6] Sipeed wiki, Update debugger:
  https://wiki.sipeed.com/hardware/en/tang/common-doc/update_debugger.html
- [S7] Sipeed wiki, Related Questions / Solutions (device
  version marking, debugger UART/JTAG behaviour):
  https://wiki.sipeed.com/hardware/en/tang/common-doc/questions.html
- [G1] Gowin DS1239-1.0.3E, GW5AST series Data Sheet:
  https://www.gowinsemi.com/upload/database_doc/3099/document/690dba8c631d9.pdf
- [G2] Gowin IPUG281, DDR3 Memory Interface IP User Guide:
  https://cdn.gowinsemi.com.cn/IPUG281E.pdf
- [G3] Gowin IPUG938, DVI TX RX IP User Guide:
  https://www.gowinsemi.com/upload/database_doc/2720/document/69cab0e35c660.pdf
- [G4] Gowin UG1102, GW5AST Package & Pinout User Guide
  (listed at Gowin document index; PDF not read here):
  https://www.gowinsemi.com/en/document/main/product/60/?support_search=&type=category&order=ASC&page=4
- Gowin Arora V product page (package table cross-check):
  https://www.gowinsemi.com/en/product/detail/60/
