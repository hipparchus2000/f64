# f64 BSP — board support package (simulation SoC)

Rust `no_std` crate for the f64 SoC simulation map
(DECISIONS #17/#19/#20/#21/#24/#25/#26/#27/#28), plus `boot.s`, the hand-assembled
boot/trap/CSR shim. Gate-verified 19 Dec 2026 on the golden model
(toolchain `hello-bsp/`, exact UART, instret 311499, re-run 23 Dec 2026).

## Why here, why assembly

The BSP lives in this repo because the hardware contract belongs
with the ISA/SoC docs; the toolchain gate crate and later LenaOS
consume it by path dependency. `boot.s` is assembly because
cg_clif `asm!()` emits text for an external riscv-shaped assembler
and cannot produce f64 instructions yet — boot stack setup, trap
entry and CSR access (CSR numbers are instruction immediates)
therefore live in a shim assembled by `golden/f64_asm.py` and
placed by the flat linker. Everything else is Rust.

## Contents

- `memmap` — RAM 256 MiB DDR-class at 0 (#24); low layout: image
  < 0x200000, heap 0x200000..0x240000 (256 KiB), tp page 0x3d0000,
  trap stack top 0x3e0000, stack top 0x3f0000; MMIO bases per
  #17/#19/#20/#24.
- `ddr` — DDR discovery stub: status/init-done/size/ram-base.
  Flagged simulation choices, not a frozen board ABI.
- `boot` — boot-ROM header v2 readers + SD image constants
  (LBA 64, FNV-1a/32) and the entry contract (#26).
- `display` — HDMI framebuffer controller (#25): mode config,
  cache-clean present, vsync wait, frame hash.
- `eth` — Ethernet MAC (#27): PIO packet windows (no DMA, no
  cache maintenance), MAC/link/counters, `send_poll`/`recv`;
  trap dispatcher counts source 7 and masks RX IRQ until
  `eth::rx_ack`.
- `audio` — I2S/PCM controller (#28): circular 2048-byte PIO
  buffer, commit/total/start, underrun counter, low-watermark
  IRQ (PLIC source 8, dispatcher masks low until refill),
  `play_poll` for one buffer, continuous + refill for streams.
- `uart` — TX/RX + `core::fmt::Write` (`uprintln!` macro).
- `timer` — shared mtime, per-hart mtimecmp/msip slots for the
  four shaped harts (only hart 0 wired); hart indices checked.
- `gpio` — out/oe/in/irq-mask/status/set/clear.
- `plic` — priority/pending plus per-context (per-hart)
  enable/threshold/claim/complete, sources 1 UART, 2 GPIO,
  3 SD, 4 PS/2 kbd, 5 PS/2 mouse, 6 display, 7 Ethernet,
  8 audio, 9 inference, 10 blitter. Enable each source in
  exactly one context (affinity).
- `sd` — INIT/READ/WRITE polling driver, 512-byte blocks,
  buffer-window PIO, async `start_read` for IRQ completion.
- `ps2` — keyboard/mouse byte FIFOs, overflow W1C, IRQ enable.
- `csr` — supervisor CSR wrappers over the shim; interrupt
  enable/disable.
- `accel`/`inference`/`blitter` — DMA command rings (#35) plus
  `accel::SharedQueue`: multi-producer submit from any hart to
  the one shared device, sequence-echoed completion tickets,
  typed submit/poll helpers with cache maintenance; locked
  direct-register variants. See docs/SMP-BSP.md cache contract.
- `smp` — quad-readiness software contract (docs/SMP-BSP.md):
  hartid/layout, IPI inbox over msip, spinlock/barrier,
  secondary release mailbox, TLB-shootdown protocol. Map shapes
  four harts; only hart 0 is wired today.
- `trap` — dispatcher called from the shim, per receiving hart:
  external IRQ claim loop on that hart's PLIC context routing
  into fixed SPSC rings (UART/PS2), timer tick + rearm of that
  hart's slot, software IRQ/IPI inbox drain, ECALL recorded
  and skipped, other exceptions recorded then halt. **No alloc
  and no FP/vector in handlers** (allocator lock is not
  interrupt-reentrant; shim saves integer registers only).
- `heap` — `GlobalAlloc` over the fixed memmap arena,
  address-ordered first-fit with splitting/coalescing.

## Boot contract

Reset enters the boot ROM (#26), which loads the image from SD
(LBA 64 header + payload, FNV-1a/32 checked) and jumps to the
entry with a0=hartid, a1=boot-ROM base, a2=RAM size,
a3=load address, sp=RAM top. Shim `_boot_entry` sets sp/gp/tp,
`sstatus.FS/VS=1`, `stvec`, `sscratch` (trap stack), zeroes BSS,
calls Rust `_start`, clears `stvec`, returns to the harness stub
whose `ebreak` halts. `.data` needs no relocation copy in
simulation (load == run address); the boot ROM loads the flat
image to its SD-header load address, so no relocation copy is
needed unless the image is linked elsewhere. Nested traps are not supported (SIE
clears on entry; handler must not fault). `_boot_entry` branches
on the hartid CSR first: a secondary hart (none wired yet) sets
up its own stack/tp/trap stack and parks on its release mailbox
instead of zeroing BSS or calling `_start` (docs/SMP-BSP.md).

## Limits

- Golden-model verified only. RTL testbench RAM is 256 KiB —
  the 742 KB gate image plus heap/stack do not fit; an RTL run
  needs the Stage 6 remainder DDR/RAM sizing decision.
- Single hart wired (map shapes four; SMP software contract in
  docs/SMP-BSP.md, coherence/quad RTL still gates it), no
  paging/PMP setup yet (LenaOS kernel milestone), DMA only via
  the inference/blitter command rings, SD single-block PIO,
  PS/2 wire protocol is FPGA-stage.
- Host tests: `cargo test` in `bsp/` (pure logic, shim stubs)
  and `python3 bsp/tests/smp_boot_check.py` (boot shim executed
  on the golden model with hartid forced). Neither is a
  multi-hart or hardware proof.
- Heap fixed 256 KiB, align ≤ 4096, OOM/panic spin in the app.
