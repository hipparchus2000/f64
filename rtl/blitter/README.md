# rtl/blitter — Stage 8b blitter
XRGB8888 fill/copy/alpha-blend. MMIO 0x1000D000, PLIC 10.
Golden: ../../golden/f64_accel.py (standalone) + f64_model.py (integrated
contract, DECISIONS #35). TB: tb_blitter.vhd (GHDL pass, --synth pass).
SoC-integrated 19 Dec 2026 (#35): direct registers + 64-byte command-ring
descriptors, shared DMA arbiter, BSP driver, bit-exact software blend.
Next: LenaOS compositor dispatch.
