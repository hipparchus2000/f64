# rtl/inference — Stage 8a inference accelerator
Int8 matmul, shift requantise, optional ReLU. MMIO 0x1000C000, PLIC 9.
Golden: ../../golden/f64_accel.py. TB: tb_inference.vhd (GHDL pass, --synth pass).
Next: SoC integration, command ring, 32 MAC/cycle widening, BSP/LenaOS dispatch.
