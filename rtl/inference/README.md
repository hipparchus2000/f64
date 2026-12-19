# rtl/inference — Stage 8a inference accelerator
Int8 matmul, shift requantise, optional ReLU. MMIO 0x1000C000, PLIC 9.
Golden: ../../golden/f64_accel.py (standalone) + f64_model.py (integrated
contract, DECISIONS #35). TB: tb_inference.vhd (GHDL pass, --synth pass).
SoC-integrated 19 Dec 2026 (#35): direct registers + 64-byte command-ring
descriptors, shared DMA arbiter, BSP driver. Next: 32 MAC/cycle widening,
LenaOS dispatch with VDOT/software fallback, quad replication + coherence.
