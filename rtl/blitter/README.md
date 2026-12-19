# rtl/blitter — Stage 8b blitter
XRGB8888 fill/copy/alpha-blend. MMIO 0x1000D000, PLIC 10.
Golden: ../../golden/f64_accel.py. TB: tb_blitter.vhd (GHDL pass, --synth pass).
Next: SoC integration, compositor driver, bit-exact software fallback check.
