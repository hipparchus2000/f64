# f64 Rust emulator

A fast Rust port of the Python golden model (`../golden/f64_model.py`),
per DECISIONS #23/#30. The Python model remains the reference
specification: this emulator is trace-diffed against it, and where
the two disagree the Python model wins and this code has a bug.

Why it exists: the golden model runs LenaOS at ~0.036 MIPS (banner
complete at instret 2.67M after ~75 s, then framebuffer zeroing
dominates). This emulator runs the same image at ~25 MIPS, so LenaOS
on f64 can boot in seconds — the intended LenaOS release variant —
and the FPGA stage gets a fast software twin.

## Build

```sh
cargo build --release        # no external crates; stable Rust
```

## Run

```sh
# LenaOS flat image, direct RAM load, framebuffer PNG at the end
./target/release/f64-emu --image lenaos-f64.bin --load 0x100000 \
    --max-steps 3000M --fb-png desktop.png

# Boot ROM path: SD card image with an F64IMG1 payload at LBA 64
./target/release/f64-emu --sd card.img

# Small program at address 0, interactive serial on stdio
./target/release/f64-emu --image prog.bin --load 0 --mem 256K \
    --serial-stdio

# Commit trace + final state (for diffing)
./target/release/f64-emu --image prog.bin --load 0 \
    --trace trace.txt --state state.txt
```

Defaults: 256 MiB RAM, trap dispatch on, boot ROM at `0x20000000`
with the pattern SD card when no image is given. `--image` loads flat
at `--load` (default `0x100000`) and starts there; `--pc` overrides.
UART output goes to stdout, the run summary (result, instret, traps,
MIPS) to stderr. Exit 0 on EBREAK/step-limit, 2 on an undispatched
trap. Sizes accept `K`/`M`/`G` suffixes; addresses accept `0x`.

The framebuffer dump reads the display controller's configured
geometry (1280×720 XRGB8888 by default, RGB565 also handled) and
writes a PNG with a small built-in encoder.

## What is modelled

The full golden-model surface: integer/R3 ALU, loads/stores, branches,
S/U modes, PMP, Sv39-style paging + TLBs, scalar FP (exact rounding,
all modes, FTZ, canonical NaN), 128-bit SIMD + mask registers,
LR/SC/AMO atomics, CSR file, and the Stage 6 SoC — UART, timer/RTC,
GPIO, PLIC sources 1–10, SD-over-SPI, PS/2 keyboard/mouse, DDR
discovery (256 MiB), HDMI framebuffer scanout/hash, boot ROM,
Ethernet MAC, audio PCM, inference accelerator + blitter with
command rings (DECISIONS #35; jobs complete at the doorbell
store, BUSY never observed). Timing-dependent behaviour (mtime, BUSY
durations, streaming counters) matches the golden model's contracts,
including WFI fast-forward.

## Verification

```sh
python3 trace_diff.py            # directed + randomised + SD boot
python3 trace_diff.py --random 200
```

Every directed program in `../rtl/tests/*.hex`, randomised programs
mixing integer/FP/SIMD/atomics/CSR/SoC MMIO, and a boot-ROM SD boot
must produce a commit trace, UART output and final architectural
state identical to the Python model. LenaOS check: UART output at
instret 2,670,000 is byte-identical to the golden model, ~680×
faster (0.036 → 24 MIPS on that workload). A longer run reaches
the LenaOS desktop/login/shell prompt by ~419M retired instructions;
the framebuffer PNG was still black there and an apparent
interrupt storm set in after ~464M retired instructions. Both
root-caused and fixed the same day (DECISIONS #32): BSP init
disabled the display _start had enabled, and core spin_loop
emitted RISC-V `pause` bytes, illegal on f64, nesting fatal
traps until the stacks overwrote the shim. Login now draws and
runs stable past 1.25B instructions (timer traps only, PLIC
claims zero). Diagnostics: stderr diag line (traps by cause,
PLIC claims by source, display state) and `--watch ADDR:LEN`
write watchpoint.

## Limits

- Single hart (contexts 1–3 shaped in the PLIC/timer map, as in the
  golden model); no crypto extension (traps illegal, as specified).
- No JIT: a straightforward interpreter at ~25 MIPS on LenaOS.
  Block translation is future work if desktop interaction needs it.
- Serial stdio input is polled between 1M-instruction chunks.
- Ethernet/audio/PS2 peer injection is via the library API
  (`eth_inject`, `ps2_rx`), not the CLI.
