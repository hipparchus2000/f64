#!/usr/bin/env python3
"""f00/64 ("f64") golden ISA model -- executable specification.

This is the reference the VHDL will be diffed against (commit trace:
PC, rd, value; rd = 32+vd for a v-register write with the full
128-bit value, rd = 64+kd for a mask-register write).  It implements
the subset defined in ../docs/F64-ISA.md and ../docs/DECISIONS.md:

  IMPLEMENTED   ALU register/immediate (incl. mul/div, rotates, clz/ctz/
                popcnt, min/max, byte-reverse, 32-bit "W" ops), three-source
                ADDC/SUBB/MADD, LUI/AUIPC/LI20, loads/stores (byte..
                doubleword, sign/zero extend), conditional branches,
                JAL/JALR, ECALL/EBREAK/ERET, S/U modes, opt-in trap and
                interrupt dispatch to stvec, PMP (8 regions, TOR/NAPOT),
                timer/software/external interrupts, CSR file (incl.
                stimecmp, pmpcfg0/pmpaddr0-7, sarch), UART MMIO at
                0x10000000 plus (Stage 6a, 19 Dec 2026) the SoC slice:
                timer/RTC (mtime/mtimecmp/msip per hart), GPIO and a
                PLIC-like external interrupt controller (priorities,
                per-context enables/thresholds, claim/complete; four
                contexts shaped, hart 0 wired) and a boot ROM
                (header stub DECISIONS #17; real image/reset vector
                Stage 6f, DECISIONS #26) and (Stage 6b, 19 Dec 2026) an
                SD-over-SPI controller (INIT/CMD17/CMD24 against a
                modelled card, 512-byte sector buffer window, PLIC
                source 3; DECISIONS #19), precise traps for illegal
                instruction /
                misaligned access / access fault / PMP fault, and
                (Stage 4a, 18 Dec 2026) scalar IEEE 754 binary32/
                binary64 FP: FLW/FLD/FSW/FSD, FADD/FSUB/FMUL/FDIV/
                FSQRT/FMIN/FMAX/FEQ/FLT/FLE/FSGNJ*, FMADD family,
                FCVT (fp<->fp, fp<->i32/u32/i64/u64 saturating),
                FMV bit moves, FCLASS, fcsr flags/rounding/FTZ,
                sstatus.FS gating, NaN-boxed f32 in 128-bit v regs,
                and (Stage 4b, 18 Dec 2026) 128-bit SIMD: VLD/VST
                (masked), V_R/V_R2 lane arithmetic incl. VDOT.S8 /
                VDOT.U8S8, VSHUFFLE, VFMA f32x4/f64x2, saturating /
                widening / narrowing ops, interleave/deinterleave,
                broadcast, immediate splat/shifts, mask registers
                k0-k7 with compare-to-mask and mask logic,
                sstatus.VS gating, and (Stage 5, 18 Dec 2026)
                Sv39-style paging: ptbr mode/ASID/root, 39-bit
                canonical VA, 3-level page tables (4 KiB / 2 MiB /
                1 GiB pages), split 16-entry I/D TLBs (round-robin,
                ASID/G tagged, SFENCE.VMA flush-all, no install on
                a faulting translation), U/SUM/MXR permission rules,
                A/D fault-to-OS, PMP checked on the physical
                address after translation (DECISIONS #16), and
                LR/SC/AMO atomics (19 Dec 2026, DECISIONS #21):
                .W/.D, acquire/release bits, 32-byte reservation
                granule, TSO with plain AMOs sequentially
                consistent.
  STUBBED       the crypto extension: *specified* in
                F64-ISA.md (later stage) but traps illegal here.
                Do not read stub behaviour as architectural intent
                beyond "traps for now".

Trap dispatch is opt-in: F64(dispatch_traps=True) vectors traps and
interrupts to stvec; the default (False) preserves the original
self-test behaviour of raising Trap to the caller.

Encoding (fixed 32-bit parcels, little-endian, 4-byte aligned):

  R:  op[31:25] rd[24:20] rs1[19:15] rs2[14:10] funct[9:0]
  I:  op[31:25] rd[24:20] rs1[19:15] imm15[14:0]        (signed)
  S:  op[31:25] rs2[24:20] rs1[19:15] imm15[14:0]       (store data in rd slot)
  B:  op[31:25] imm[14:10][24:20] rs1[19:15] rs2[14:10] imm[9:0][9:0]
      byte offset = sign_extend(imm15) << 2
  U:  op[31:25] rd[24:20] imm20[19:0]
  J:  op[31:25] rd[24:20] imm20[19:0]   byte offset = sign_extend(imm20) << 2

rs1/rs2/rd sit in the same bit positions in every format that has them, so
an OOO rename stage can read register specifiers before full decode.
The all-zero word is illegal (catches fetch from uninitialised memory);
NOP is ADDI r0, r0, 0.
"""

MASK64 = (1 << 64) - 1
MASK32 = (1 << 32) - 1

try:
    from bootrom_image import BOOTROM_IMAGE, BOOTROM_IMAGE_SIZE
except ImportError:  # imported as a package / from elsewhere
    import os as _os, sys as _sys
    _sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
    from bootrom_image import BOOTROM_IMAGE, BOOTROM_IMAGE_SIZE

# --------------------------------------------------------------------------
# Encoding tables -- single source of truth, imported by f64_asm.py.
# --------------------------------------------------------------------------

OP = {
    "ALU_R": 0x00,
    "ADDI": 0x01, "ANDI": 0x02, "ORI": 0x03, "XORI": 0x04,
    "SLTI": 0x05, "SLTIU": 0x06, "SLLI": 0x07, "SRLI": 0x08, "SRAI": 0x09,
    "LUI": 0x0A, "AUIPC": 0x0B, "LI20": 0x0C,
    "ADDIW": 0x0D, "SLLIW": 0x0E, "SRLIW": 0x0F, "SRAIW": 0x10,
    "ALU_R3": 0x11,  # three-source ALU (ADDC/SUBB/MADD)
    # 0x12..0x17 reserved (ALU extension space)
    "LB": 0x18, "LH": 0x19, "LW": 0x1A, "LD": 0x1B,
    "LBU": 0x1C, "LHU": 0x1D, "LWU": 0x1E, "PREFETCH": 0x1F,
    "SB": 0x20, "SH": 0x21, "SW": 0x22, "SD": 0x23,
    # 0x24..0x27 reserved (load/store extension: paired, vector-adjacent)
    "BEQ": 0x28, "BNE": 0x29, "BLT": 0x2A, "BGE": 0x2B,
    "BLTU": 0x2C, "BGEU": 0x2D, "JAL": 0x2E, "JALR": 0x2F,
    # FP scalar -- Stage 4a implemented (docs/DECISIONS.md #14)
    "FLW": 0x30, "FLD": 0x31, "FSW": 0x32, "FSD": 0x33,
    "FP_R": 0x34, "FP_R3": 0x35, "FP_MV": 0x36,
    # 0x37 reserved
    # SIMD 128-bit -- Stage 4b implemented (docs/DECISIONS.md #15)
    "VLD": 0x38, "VST": 0x39, "V_R": 0x3A, "V_R2": 0x3B,
    "V_BCAST": 0x3C, "V_I": 0x3D,
    # 0x3E, 0x3F reserved
    "SYSTEM": 0x40,
    "CSRRW": 0x41, "CSRRS": 0x42, "CSRRC": 0x43,
    "CSRRWI": 0x44, "CSRRSI": 0x45, "CSRRCI": 0x46,
    "CACHE": 0x47,
    # Atomics -- implemented (DECISIONS #21)
    "LR": 0x48, "SC": 0x49, "AMO": 0x4A,
    # Optional LenaOS crypto extension -- specified, STUB in this model
    "XCRYPTO": 0x50,
    # everything else reserved -> illegal instruction
}

# ALU_R funct[9:0]
FUNCT_ALU = {
    "ADD": 0, "SUB": 1, "AND": 2, "OR": 3, "XOR": 4,
    "SLL": 5, "SRL": 6, "SRA": 7, "SLT": 8, "SLTU": 9,
    "MUL": 10, "MULH": 11, "MULHSU": 12, "MULHU": 13,
    "DIV": 14, "DIVU": 15, "REM": 16, "REMU": 17,
    "ROL": 18, "ROR": 19,
    "CLZ": 20, "CTZ": 21, "POPCNT": 22,          # unary: rs2 must be 0
    "MIN": 23, "MAX": 24, "MINU": 25, "MAXU": 26,
    "REV8": 27,                                   # unary: rs2 must be 0
    "ADDW": 28, "SUBW": 29, "SLLW": 30, "SRLW": 31, "SRAW": 32,
    "MULW": 33, "DIVW": 34, "DIVUW": 35, "REMW": 36, "REMUW": 37,
    "SEXT_B": 38, "SEXT_H": 39, "SEXT_W": 40,    # unary: rs2 must be 0
    # 41..1023 reserved
}
UNARY_ALU = {"CLZ", "CTZ", "POPCNT", "REV8", "SEXT_B", "SEXT_H", "SEXT_W"}

# ALU_R3 funct[4:0] (R3 format: rs3 in bits [9:5])
FUNCT_R3 = {"ADDC": 0, "SUBB": 1, "MADD": 2}

# --------------------------------------------------------------------------
# Scalar FP encoding (Stage 4a; docs/F64-ISA.md section 7, DECISIONS #14)
#
# FP_R  (0x34): funct[9:7] format (0=f32 "S", 1=f64 "D", else illegal),
#               funct[6:4] rounding mode, funct[3:0] operation below.
# FP_R3 (0x35): funct[4] format (0=S, 1=D), funct[3:2] variant
#               (0=FMADD, 1=FMSUB, 2=FNMADD, 3=FNMSUB), funct[1:0]=0,
#               rs3 in bits [9:5], always dynamic rounding.
# FP_MV (0x36): funct[9:7] rounding mode, funct[6:0] operation below,
#               rs2 field must be 0.  Rounding modes: 0 RNE, 1 RTZ,
#               2 RDN, 3 RUP, 4 RMM, 7 dynamic from fcsr[7:5];
#               5/6 are illegal, as is a dynamic mode naming 5/6/7.
# --------------------------------------------------------------------------

FP_FMT = {"S": 0, "D": 1}
FP_RM = {"RNE": 0, "RTZ": 1, "RDN": 2, "RUP": 3, "RMM": 4, "DYN": 7}
FUNCT_FP_R = {
    "FADD": 0, "FSUB": 1, "FMUL": 2, "FDIV": 3, "FSQRT": 4,
    "FMIN": 5, "FMAX": 6, "FEQ": 7, "FLT": 8, "FLE": 9,
    "FSGNJ": 10, "FSGNJN": 11, "FSGNJX": 12,
    # 13..15 reserved
}
FUNCT_FP_R3 = {"FMADD": 0, "FMSUB": 1, "FNMADD": 2, "FNMSUB": 3}
FUNCT_FP_MV = {
    "FCVT.S.D": 0, "FCVT.D.S": 1,
    "FCVT.W.S": 2, "FCVT.WU.S": 3, "FCVT.L.S": 4, "FCVT.LU.S": 5,
    "FCVT.W.D": 6, "FCVT.WU.D": 7, "FCVT.L.D": 8, "FCVT.LU.D": 9,
    "FCVT.S.W": 10, "FCVT.S.WU": 11, "FCVT.S.L": 12, "FCVT.S.LU": 13,
    "FCVT.D.W": 14, "FCVT.D.WU": 15, "FCVT.D.L": 16, "FCVT.D.LU": 17,
    "FMV.X.W": 18, "FMV.W.X": 19, "FMV.X.D": 20, "FMV.D.X": 21,
    "FCLASS.S": 22, "FCLASS.D": 23,
    # 24..127 reserved
}
# fcsr exception flags [4:0], RISC-V order.
FP_FLAG = {"NV": 1 << 4, "DZ": 1 << 3, "OF": 1 << 2,
           "UF": 1 << 1, "NX": 1 << 0}
# sarch layout (DECISIONS #14/#16/#21): bit0 FP, bit1 SIMD,
# bit2 atomics, bit3 crypto, bit4 paging, bits[15:8] VLEN in
# bytes.  FP + SIMD + atomics + paging, VLEN 16 -> 0x1017.
SARCH = 0x1017

# Atomics encoding (F64-ISA.md section 12, DECISIONS #21): R format,
# funct[9:7] size code (2 = .W 4 bytes, 3 = .D 8 bytes, i.e. log2
# bytes; every other code illegal), funct[6] acquire, funct[5]
# release, funct[4:0] operation (LR/SC operation must be 0 and LR
# rs2 field must be 0; AMO operations below, 9..31 illegal).
ATOMIC_SIZE = {"W": 2, "D": 3}
FUNCT_AMO = {"ADD": 0, "SWAP": 1, "XOR": 2, "AND": 3, "OR": 4,
             "MIN": 5, "MAX": 6, "MINU": 7, "MAXU": 8}
CACHE_LINE = 32               # reservation granule (D-cache line)

# --------------------------------------------------------------------------
# SIMD encoding (Stage 4b; docs/F64-ISA.md section 8, DECISIONS #15)
#
# V format (V_R 0x3A, V_R2 0x3B, V_BCAST 0x3C): vd[24:20] vs1[19:15]
# vs2[14:10] funct[9:0], funct[9:7] = element width code
# (0=i8, 1=i16, 2=i32, 3=i64, 4=f32, 5=f64, 6-7 illegal),
# funct[6:3] = operation, funct[2:0] = governing mask register
# (k0 = all-ones = unmasked; inactive lanes undisturbed).
# VLD/VST (0x38/0x39): vd/vs[24:20] rs1[19:15] imm12[14:3]
# mask[2:0]; byte offset = sext(imm12) << 4 (16-byte alignment).
# V_I (0x3D): vd[24:20] vs1[19:15] imm5[14:10] funct[9:0] as V.
# --------------------------------------------------------------------------

V_WIDTH = {"I8": 0, "I16": 1, "I32": 2, "I64": 3, "F32": 4, "F64": 5}
V_WIDTH_BITS = {0: 8, 1: 16, 2: 32, 3: 64, 4: 32, 5: 64}
FUNCT_V_R = {
    "VADD": 0, "VSUB": 1, "VMUL": 2, "VMIN": 3, "VMAX": 4,
    "VAND": 5, "VOR": 6, "VXOR": 7, "VSLL": 8, "VSRL": 9,
    "VSRA": 10, "VCMP_EQ": 11, "VCMP_LT": 12, "VSHUFFLE": 13,
    "VDOT": 14, "VFMA": 15,
}
FUNCT_V_R2 = {
    "VADD_SAT": 0, "VSUB_SAT": 1, "VMUL_WIDE": 2, "VQMOVN": 3,
    "VDOT_U8S8": 4, "VABS": 5, "VNOT": 6,
    "VINTERLEAVE": 7, "VDEINTERLEAVE": 8,
    # 9..15 reserved (extract/insert/horizontal: later, DECISIONS #15)
}
# V_BCAST funct[6:3] = source kind: 0 GPR, 1 FP scalar (low bits of
# vs1), 2 vector element (index in vs2 field [3:0], [4] must be 0).
V_BCAST_KIND = {"GPR": 0, "FP": 1, "ELEM": 2}
FUNCT_V_I = {
    "VSPLAT": 0, "VSLL_I": 1, "VSRL_I": 2, "VSRA_I": 3,
    # 4..7 reserved
    "KAND": 8, "KOR": 9, "KXOR": 10, "KNOT": 11,
    "KMOV_K_X": 12, "KMOV_X_K": 13,
    # 14..15 reserved
}
MASK128 = (1 << 128) - 1

# Stage 1 boot / MMIO map (docs/DECISIONS.md #10): reset PC 0, RAM at 0,
# UART data (TX write / RX read) and status.
UART_BASE = 0x10000000
UART_DATA = 0x10000000    # store: TX byte (low byte); load: RX byte, consumed
UART_STATUS = 0x10000008  # load: bit0 RX-ready, bit1 TX-ready (always 1)

# Stage 6a SoC map (docs/DECISIONS.md #17, flagged for Jeff): simulation
# slice of masterplan Stage 6 -- timer/RTC, GPIO and a multicore-shaped
# PLIC-like external interrupt controller alongside the UART, plus a
# boot ROM (#26).  Each peripheral owns a 4 KiB page (PLIC two:
# sources, then per-context blocks); registers are 8-byte slots and an
# access must land exactly on a register base (size 1/2/4/8, naturally
# aligned).  Loads return the low bytes of the register; stores merge
# the low bytes into it (UART data and GPIO set/clear excepted, below).
# Read-only registers fault on store, write-only on load, undefined
# offsets fault, and there is no vector MMIO.  Four harts/contexts are
# shaped in the map; only hart/context 0 is wired to a core.
SOC_BASE = 0x10000000
TIMER_BASE = 0x10001000
MTIME = TIMER_BASE + 0x00        # RW64, ticks every cycle (model: step)
MTIME_FREQ = TIMER_BASE + 0x08   # RO64, nominal ticks/second (see #17)
MSIP = [TIMER_BASE + 0x10 + 8 * h for h in range(4)]        # RW bit0
MTIMECMP = [TIMER_BASE + 0x40 + 8 * h for h in range(4)]    # RW64, ~0 reset
MTIME_FREQ_HZ = 10_000_000
GPIO_BASE = 0x10002000
GPIO_OUT = GPIO_BASE + 0x00      # RW32 LED/output latch
GPIO_OE = GPIO_BASE + 0x08       # RW32 1 = pin driven from OUT
GPIO_IN = GPIO_BASE + 0x10       # RO32 pin levels (OUT if OE else input)
GPIO_IRQ_MASK = GPIO_BASE + 0x18     # RW32
GPIO_IRQ_STATUS = GPIO_BASE + 0x20   # RO32 = IN & IRQ_MASK
GPIO_OUT_SET = GPIO_BASE + 0x28      # WO32 atomic set
GPIO_OUT_CLEAR = GPIO_BASE + 0x30    # WO32 atomic clear
PLIC_BASE = 0x10003000
PLIC_PRIORITY = [PLIC_BASE + 8 * i for i in range(32)]  # [0] RO 0, RW 3-bit
PLIC_PENDING = PLIC_BASE + 0x100                     # RO32, bit per source
PLIC_CTX = [PLIC_BASE + 0x1000 + 0x40 * c for c in range(4)]
PLIC_ENABLE = [base + 0x00 for base in PLIC_CTX]     # RW32, bit0 reads 0
PLIC_THRESHOLD = [base + 0x08 for base in PLIC_CTX]  # RW 3-bit
PLIC_CLAIM = [base + 0x10 for base in PLIC_CTX]      # load claim/store complete
# PLIC source IDs (level-sensitive): 1 UART RX-ready, 2 GPIO IRQ,
# 3 SD ready (Stage 6b, DECISIONS #19).  4..31 are reserved:
# priority storage exists, they never pend.
PLIC_SRC_UART = 1
PLIC_SRC_GPIO = 2
PLIC_SRC_SD = 3
PLIC_SRC_PS2_KBD = 4
PLIC_SRC_PS2_MOUSE = 5
PLIC_SRC_DISPLAY = 6
PLIC_SRC_ETH = 7
PLIC_SRC_AUDIO = 8
PLIC_SRC_INFERENCE = 9
PLIC_SRC_BLITTER = 10
# Stage 6b SD-over-SPI controller (DECISIONS #19, flagged for Jeff):
# one 4 KiB page after the PLIC's two.  CONTROL is write-only (store
# a command: 0 nop, 1 INIT, 2 READ/CMD17, 3 WRITE/CMD24, anything
# else completes with BAD_CMD); STATUS is read + write-1-to-clear
# DONE/ERROR; the 512-byte sector buffer is a window at +0x200
# (aligned accesses of size 1/2/4/8 anywhere inside it, the one
# exception to the exact-register-base rule).  Commands run
# asynchronously on the SPI pins in RTL; the model completes them
# functionally at the CONTROL store, so BUSY duration is
# timing-dependent like mtime and is never compared across the two
# until software has waited (poll, WFI or IRQ) for DONE.
SD_BASE = 0x10005000
SD_CONTROL = SD_BASE + 0x00      # WO32 command (see SD_CMD_*)
SD_STATUS = SD_BASE + 0x08       # RW32, W1C DONE/ERROR (SD_ST_*)
SD_LBA = SD_BASE + 0x10          # RW32 block address (512-byte blocks)
SD_IRQ_ENABLE = SD_BASE + 0x18   # RW bit0: PLIC source 3 = DONE level
SD_CAPACITY = SD_BASE + 0x20     # RO32 blocks, 0 until INIT succeeds
SD_CLK_DIV = SD_BASE + 0x28      # RW32 sck period = 2*(div+1) cycles
SD_BUFFER = SD_BASE + 0x200      # RW 512-byte sector buffer window
SD_BLOCK_SIZE = 512
SD_DEFAULT_BLOCKS = 1024         # modelled card size (TB generic too)
SD_CMD_NOP, SD_CMD_INIT, SD_CMD_READ, SD_CMD_WRITE = 0, 1, 2, 3
# STATUS bits: BUSY/DONE/ERROR/READY/CCS, error code [15:8],
# last R1 [23:16] (0xFF = no response / no command sent),
# last command echo [31:24].
SD_ST_BUSY, SD_ST_DONE, SD_ST_ERROR = 1 << 0, 1 << 1, 1 << 2
SD_ST_READY, SD_ST_CCS = 1 << 3, 1 << 4
SD_ERR_NONE, SD_ERR_TIMEOUT, SD_ERR_NOT_INIT = 0, 1, 2
SD_ERR_BAD_LBA, SD_ERR_BAD_CMD = 3, 4
SD_ERR_DATA_TOKEN, SD_ERR_CRC, SD_ERR_WRITE_REJECT = 5, 6, 7
SD_ERR_BUSY_TIMEOUT, SD_ERR_R1 = 8, 9
# Stage 6c PS/2 keyboard + mouse (DECISIONS #20, flagged for Jeff):
# one 4 KiB page, keyboard port at +0x000, mouse at +0x100, each
# DATA/STATUS/COUNT/IRQ_ENABLE/CONTROL in 8-byte slots.  DATA load
# pops one received byte (0 when empty), DATA store transmits one
# byte (host-to-device command, e.g. keyboard LED/reset, mouse
# enable).  16-byte RX FIFO per port; bytes arriving at a full FIFO
# are dropped and set sticky OVERFLOW in STATUS (W1C via STATUS
# store).  STATUS: bit0 RX-ready, bit1 TX-ready (always 1),
# bit2 OVERFLOW.  COUNT = FIFO occupancy.  IRQ_ENABLE bit0 gates
# PLIC source 4 (keyboard) / 5 (mouse) = RX-ready level.
# CONTROL: bit0 enable (reset 1; 0 drops RX and clears FIFO),
# bit1 write-1 reset FIFO + overflow.  Wire protocol (clock/data
# pins, parity, ACK) is FPGA-stage; simulation injects bytes.
PS2_BASE = 0x10006000
PS2_KBD_BASE = PS2_BASE
PS2_MOUSE_BASE = PS2_BASE + 0x100
PS2_FIFO_DEPTH = 16
PS2_ST_RX_READY, PS2_ST_TX_READY, PS2_ST_OVERFLOW = 1, 2, 4
def _ps2_regs(base):
    return {"data": base, "status": base+8, "count": base+0x10,
            "irq_enable": base+0x18, "control": base+0x20}
PS2_PORTS = [_ps2_regs(PS2_KBD_BASE), _ps2_regs(PS2_MOUSE_BASE)]
# Stage 6d DDR controller stub (DECISIONS #24, flagged for Jeff):
# RAM is 256 MiB at 0 by default (DDR-class; Arty 256 MB DDR3 in the
# masterplan, LenaOS browser+desktop+inference headroom; a 32 MiB
# ULX3S-class board is a smaller mem_size, discovered here, not a
# different map).  The stub is discovery only: init is done at
# reset in simulation (real training is boot-ROM/board work), all
# registers read-only, SIZE reports the configured mem_size so
# small simulation configs are honest.  STATUS bit0 init_done,
# bit1 = DDR-class (vs SRAM/BRAM), bits[15:8] version=1.
RAM_BASE = 0
RAM_SIZE_DEFAULT = 256 * 1024 * 1024
DDR_BASE = 0x10007000
DDR_STATUS = DDR_BASE + 0x00     # RO: 1 | 2 | (1 << 8)
DDR_SIZE = DDR_BASE + 0x08       # RO64 configured RAM bytes
DDR_RAM_BASE = DDR_BASE + 0x10   # RO64 = 0
DDR_STATUS_VALUE = 1 | 2 | (1 << 8)
# Stage 6e HDMI/display framebuffer controller (DECISIONS #25,
# flagged for Jeff): one 4 KiB page.  Simulation scanout reads the
# framebuffer from physical RAM one byte per tick (model: retired
# instruction, RTL: clock), hashing visible bytes (stride padding
# skipped) with FNV-1a/32 into FRAME_HASH at each vsync; no TMDS
# encoding in this slice (FPGA stage).  Config registers are
# shadowed: they latch at enable and at each frame boundary, so a
# mid-frame mode change never tears the timing.  PERIOD is ticks
# per frame, 0 = auto (visible bytes, so scanout just completes);
# a shorter period underruns (ERROR sticky, hash not updated).
# PLIC source 6 = CTRL.irq_enable & STATUS.vsync (sticky, W1C).
# Scanout is NOT coherent with the D-cache: software cache-cleans
# the framebuffer before enabling / after drawing (BSP does).
DISP_BASE = 0x10008000
DISP_CTRL = DISP_BASE + 0x00        # RW bit0 enable, bit1 irq_enable
DISP_STATUS = DISP_BASE + 0x08      # RW: active/vsync(W1C)/valid/error(W1C)
DISP_FB_BASE = DISP_BASE + 0x10     # RW64 physical RAM address
DISP_WIDTH = DISP_BASE + 0x18       # RW32 pixels
DISP_HEIGHT = DISP_BASE + 0x20      # RW32 lines
DISP_STRIDE = DISP_BASE + 0x28      # RW32 bytes per line
DISP_FORMAT = DISP_BASE + 0x30      # RW32 0=XRGB8888, 1=RGB565
DISP_PERIOD = DISP_BASE + 0x38      # RW32 ticks/frame, 0=auto
DISP_FRAME_COUNT = DISP_BASE + 0x40  # RO64 vsyncs since reset
DISP_FRAME_HASH = DISP_BASE + 0x48   # RO32 FNV-1a of last full frame
DISP_CAPS = DISP_BASE + 0x50         # RO64 ver|max_w<<16|max_h<<32|fmts<<48
DISP_CTRL_ENABLE, DISP_CTRL_IRQ = 1, 2
DISP_ST_ACTIVE, DISP_ST_VSYNC = 1, 2
DISP_ST_VALID, DISP_ST_ERROR = 4, 8
DISP_FMT_XRGB8888, DISP_FMT_RGB565 = 0, 1
DISP_BPP = {0: 4, 1: 2}
DISP_MAX_W, DISP_MAX_H, DISP_MAX_STRIDE = 1920, 1200, 16384
DISP_MIN_W, DISP_MIN_H = 16, 16
DISP_DEFAULT_FB = 0x1000000         # 16 MiB: clear of image/heap/stack
DISP_CAPS_VALUE = (1 | (DISP_MAX_W << 16) | (DISP_MAX_H << 32)
                   | (0b11 << 48))
# Stage 6g Ethernet MAC (DECISIONS #27, flagged for Jeff): PIO
# packet windows, not descriptor-ring DMA (the SD buffer-window
# precedent; no DMA coherency contract, no descriptor ABI to
# freeze, one frame each way -- a ring is a v2 if throughput ever
# demands it).  Span 0x1800: registers, TX window +0x800, RX
# window +0x1000 (read-only), 2048 bytes each; next free page
# 0x1000B000.  Buffers hold the frame without FCS (dst..payload,
# 14..1514 bytes; TX pads to 60, hardware appends FCS, RX verifies
# and strips it).  Wire frames are 64..1518 bytes incl. FCS.
# CTRL reset = enable (link is up at reset in simulation, as PS/2
# is enabled at reset, so peer frames injected at construction
# land deterministically).  PLIC source 7 level =
# (IRQ_ENABLE.rx & STATUS.rx_ready) | (.tx & .tx_done W1C) |
# (.error & .error W1C).  TX_GO/RX_ACK are write-only command
# registers (store 1; 0 = nop), SD_CONTROL precedent.  The model
# completes TX functionally at the TX_GO store (eth_out captures
# the wire frame incl. FCS); RTL streams 1 byte/clock, so TX_BUSY
# duration is timing-dependent and never compared until software
# waits (WFI/IRQ) for TX_DONE -- the SD BUSY contract (#19).
ETH_BASE = 0x10009000
ETH_CTRL = ETH_BASE + 0x00        # RW bit0 enable, bit1 promiscuous
ETH_STATUS = ETH_BASE + 0x08      # link/tx_busy/rx_ready RO, tx_done/error W1C
ETH_IRQ_ENABLE = ETH_BASE + 0x10  # RW bit0 rx, bit1 tx, bit2 error
ETH_MAC_LO = ETH_BASE + 0x18      # RW32 MAC bytes 0..3 (byte0 = LSB)
ETH_MAC_HI = ETH_BASE + 0x20      # RW16 MAC bytes 4..5
ETH_TX_LEN = ETH_BASE + 0x28      # RW32 frame bytes in TX window
ETH_TX_GO = ETH_BASE + 0x30       # WO32 store 1 = transmit
ETH_RX_LEN = ETH_BASE + 0x38      # RO32 frame bytes in RX window
ETH_RX_ACK = ETH_BASE + 0x40      # WO32 store 1 = release RX frame
ETH_LINK = ETH_BASE + 0x48        # RO up|full_duplex<<1|Mbps<<16
ETH_CAPS = ETH_BASE + 0x50        # RO64 ver|max_frame<<16|buf<<32|pio<<48
ETH_TX_FRAMES = ETH_BASE + 0x58   # RO32 counters
ETH_RX_FRAMES = ETH_BASE + 0x60
ETH_TX_ERRORS = ETH_BASE + 0x68
ETH_RX_ERRORS = ETH_BASE + 0x70   # bad FCS / runt / oversize
ETH_RX_FILTERED = ETH_BASE + 0x78 # other-unicast, not promiscuous
ETH_RX_OVERFLOW = ETH_BASE + 0x80 # occupied / disabled / link down
ETH_TX_BUF = ETH_BASE + 0x800     # RW 2048-byte TX packet window
ETH_RX_BUF = ETH_BASE + 0x1000    # RO 2048-byte RX packet window
ETH_BUF_SIZE = 2048
ETH_MIN_FRAME, ETH_MAX_FRAME = 60, 1514    # without FCS
ETH_MIN_WIRE, ETH_MAX_WIRE = 64, 1518      # with FCS
ETH_CTRL_ENABLE, ETH_CTRL_PROMISC = 1, 2
ETH_ST_LINK, ETH_ST_TX_BUSY, ETH_ST_RX_READY = 1, 2, 4
ETH_ST_TX_DONE, ETH_ST_ERROR = 8, 16
ETH_IRQ_RX, ETH_IRQ_TX, ETH_IRQ_ERROR = 1, 2, 4
ETH_DEFAULT_MAC = bytes([0x02, 0x66, 0x34, 0x00, 0x00, 0x01])
ETH_LINK_VALUE = 1 | 2 | (100 << 16)       # up, full duplex, 100 Mb/s
ETH_CAPS_VALUE = 1 | (ETH_MAX_FRAME << 16) | (ETH_BUF_SIZE << 32) | (1 << 48)

# Stage 6h audio I2S/PCM (DECISIONS #28, flagged for Jeff):
# standalone PCM controller, not HDMI audio (that rides the #25
# display slice's FPGA-stage TMDS work; Jeff's call).  One 4 KiB
# page: registers + a 2048-byte circular TX buffer window at
# +0x800 (PIO, SD/Ethernet precedent; no DMA/descriptor ABI).
# Software writes PCM frames into the window at TAIL, COMMITs a
# frame count, sets TOTAL frames to play (0 = continuous until
# stop) and starts with CTRL.enable.  One frame streams per tick
# (model: retired instruction, RTL: clock -- RATE is the nominal
# sample rate for the FPGA I2S divider, as Ethernet's 100 Mb/s
# link streams 1 byte/clock in simulation).  An empty FIFO while
# running emits a silence frame and counts an underrun, so a
# bounded TOTAL play is exact: captured samples + silence, in
# audio_out here / the TB peer capture in RTL.  LEVEL/HEAD/TAIL/
# counters while running are timing-dependent (tick rate differs)
# and exact once done/stopped, the SD BUSY contract (#19).
# Config (RATE/FORMAT/TOTAL/WATERMARK) latches at start; writes
# while running are ignored + error.  FORMAT change while stopped
# flushes the FIFO (frame size changes).  CTRL bit1 = flush
# (write-1, reads 0).  Done/invalid-start auto-clear CTRL.enable.
# PLIC source 8 level = IRQ_ENABLE & (low level | done |
# underrun | error stickies W1C); low = running & LEVEL<=WATERMARK.
AUDIO_BASE = 0x1000B000
AUDIO_CTRL = AUDIO_BASE + 0x00       # RW bit0 enable/run, bit1 flush W1
AUDIO_STATUS = AUDIO_BASE + 0x08     # running/low/valid RO, done/underrun/error W1C
AUDIO_IRQ_ENABLE = AUDIO_BASE + 0x10 # RW low/done/underrun/error
AUDIO_RATE = AUDIO_BASE + 0x18       # RW32 Hz, default 48000
AUDIO_FORMAT = AUDIO_BASE + 0x20     # RW32 0=S16 stereo 1=S16 mono 2=U8 stereo 3=U8 mono
AUDIO_TOTAL = AUDIO_BASE + 0x28      # RW32 frames to play, 0=continuous
AUDIO_COMMIT = AUDIO_BASE + 0x30     # WO32 append n frames at TAIL
AUDIO_LEVEL = AUDIO_BASE + 0x38      # RO32 frames buffered
AUDIO_WATERMARK = AUDIO_BASE + 0x40  # RW32 low threshold, default 64
AUDIO_CAPS = AUDIO_BASE + 0x48       # RO64 ver|buf<<16|formats<<32|pio<<48
AUDIO_PLAYED = AUDIO_BASE + 0x50     # RO32 real frames played
AUDIO_UNDERRUNS = AUDIO_BASE + 0x58  # RO32 silence frames
AUDIO_ERRORS = AUDIO_BASE + 0x60     # RO32 invalid start/commit/config
AUDIO_HEAD = AUDIO_BASE + 0x68       # RO32 play frame index
AUDIO_TAIL = AUDIO_BASE + 0x70       # RO32 commit frame index
AUDIO_BUF = AUDIO_BASE + 0x800       # RW 2048-byte circular PCM window
AUDIO_BUF_SIZE = 2048
AUDIO_RATES = (8000, 11025, 16000, 22050, 32000, 44100, 48000,
               88200, 96000)
AUDIO_FMT_BYTES = {0: 4, 1: 2, 2: 2, 3: 1}   # frame bytes by format
AUDIO_CTRL_ENABLE, AUDIO_CTRL_FLUSH = 1, 2
AUDIO_ST_RUNNING, AUDIO_ST_LOW = 1, 2
AUDIO_ST_DONE, AUDIO_ST_UNDERRUN = 4, 8
AUDIO_ST_ERROR, AUDIO_ST_VALID = 16, 32
AUDIO_IRQ_LOW, AUDIO_IRQ_DONE = 1, 2
AUDIO_IRQ_UNDERRUN, AUDIO_IRQ_ERROR = 4, 8
AUDIO_CAPS_VALUE = 1 | (AUDIO_BUF_SIZE << 16) | (0b1111 << 32) | (1 << 48)

# Stage 8a/8b SoC integration (DECISIONS #35, flagged for Jeff): the
# standalone inference accelerator (rtl/inference, int8 matmul) and
# blitter (rtl/blitter, XRGB8888 fill/copy/alpha) wired into the SoC
# as DMA masters with a shared command-ring pattern.  One 4 KiB page
# each, 8-byte register slots, merge-on-store, exact-base decode.
# Device registers live below +0x80; the common tail at +0x80 is
# CAPS / RING_BASE / RING_SIZE / RING_HEAD / RING_TAIL (doorbell) /
# COMPLETED / ERRORS.  PLIC sources 9 (inference) / 10 (blitter),
# level = CTRL.irq_enable & (STATUS.done | STATUS.error), both
# sticky W1C.  CTRL: bit0 irq_enable, bit1 start (write-1, reads 0),
# bit2 ring_enable.  STATUS: bit0 done (W1C), bit1 busy (RO; never
# set in the model, which completes jobs functionally at the start /
# doorbell store -- BUSY duration is timing-dependent, the SD
# contract #19), bit2 error (W1C), bit3 ring_nonempty (RO),
# bits[15:8] last error code (RO, cleared with error W1C).
# DMA reads/writes physical RAM, bypassing the D-cache exactly like
# display scanout (#25): software CACHE-cleans inputs + descriptors
# before the doorbell and CACHE-invalidates outputs + completion
# words after done.  Jobs are validated whole before any DMA write:
# an invalid direct start error-completes (done+error, no writes);
# an invalid descriptor error-completes in its completion word and
# the ring advances to the next descriptor (never wedges).
# Overlap between input and output buffers is defined by the RTL
# raster order (matmul i,j,k with C written per dot product; blitter
# raster y,x reading src/dst per pixel), mirrored here loop for loop.
INF_BASE = 0x1000C000
BLIT_BASE = 0x1000D000
ACCEL_BASES = (INF_BASE, BLIT_BASE)
ACCEL_CTRL, ACCEL_STATUS = 0x00, 0x08
ACCEL_CAPS, ACCEL_RING_BASE = 0x80, 0x88
ACCEL_RING_SIZE, ACCEL_RING_HEAD = 0x90, 0x98
ACCEL_RING_TAIL, ACCEL_COMPLETED = 0xA0, 0xA8
ACCEL_ERRORS = 0xB0
# Inference device registers (offsets): A/B/C phys addrs, M/K/N dims,
# CFG shift[7:0] + relu[8].
INF_A, INF_B, INF_C = 0x10, 0x18, 0x20
INF_M, INF_K, INF_N, INF_CFG = 0x28, 0x30, 0x38, 0x40
# Blitter device registers: SRC/DST phys addrs, strides in pixels,
# WIDTH/HEIGHT pixels, CFG mode[1:0] (0 fill, 1 copy, 2 alpha) +
# alpha[15:8], COLOUR XRGB8888.
BLIT_SRC, BLIT_DST = 0x10, 0x18
BLIT_SSTRIDE, BLIT_DSTRIDE = 0x20, 0x28
BLIT_WIDTH, BLIT_HEIGHT = 0x30, 0x38
BLIT_CFG, BLIT_COLOUR = 0x40, 0x48
ACCEL_CTRL_IRQ, ACCEL_CTRL_START, ACCEL_CTRL_RING = 1, 2, 4
ACCEL_ST_DONE, ACCEL_ST_BUSY = 1, 2
ACCEL_ST_ERROR, ACCEL_ST_RING = 4, 8
# CAPS: version[15:0]=1, lanes[31:16]=1 (1 MAC / 1 pixel per cycle
# in this slice; widening is a later slice), descriptor bytes
# [47:32]=64, max ring entries [63:48]=256.
ACCEL_CAPS_VALUE = 1 | (1 << 16) | (64 << 32) | (256 << 48)
ACCEL_DESC_BYTES = 64
ACCEL_RING_MAX = 256
ACCEL_OP = 1            # descriptor word0 op[7:0]; seq in [63:32]
# Error codes (STATUS[15:8], descriptor completion word6[15:8]).
ACCEL_ERR_NONE, ACCEL_ERR_DIMS = 0, 1     # zero dim / bad mode/shift
ACCEL_ERR_ADDR, ACCEL_ERR_OP = 2, 3       # range/align, bad desc op
ACCEL_ERR_RING, ACCEL_ERR_STRIDE = 4, 5   # ring config, stride<width
# Descriptor (64 bytes, 8 little-endian u64, in RAM):
#   w0 op[7:0]=1 | flags[15:8] (ignored) | seq[63:32]
#   inference: w1 A, w2 B, w3 C,
#              w4 M[15:0]|K[31:16]|N[47:32]|shift[55:48]|relu[56]
#   blitter:   w1 SRC, w2 DST,
#              w3 sstride[15:0]|dstride[31:16]|width[47:32]|height[63:48]
#              w4 mode[7:0]|alpha[15:8]|colour[63:32]
#   w5 reserved (ignored), w7 reserved (ignored)
#   w6 completion (HW writes): status[7:0]=1 done | err[15:8] |
#              seq echo[63:32]; software zeroes w6 before doorbell.
# Ring: RING_SIZE entries (0 = disabled, else power of two
# 2..256), RING_BASE 64-aligned with the whole ring inside RAM,
# head = hardware consumer, tail = software producer (write =
# doorbell); head == tail is empty, so size-1 descriptors can be
# outstanding.  Ring config writes are ignored while the ring is
# nonempty/busy in RTL (the model drains synchronously, so it is
# never nonempty at a store); disabling the ring (CTRL.ring_enable
# 1->0 while idle) resets head = tail = 0.


def eth_fcs(frame):
    """Ethernet FCS (CRC-32/ISO-HDLC) of a frame without FCS,
    as transmitted: little-endian byte order on the wire."""
    import binascii
    return (binascii.crc32(bytes(frame)) & 0xFFFFFFFF).to_bytes(4, "little")


def eth_wire(frame):
    """Wire bytes for a buffer frame: zero-pad to 60, append FCS."""
    frame = bytes(frame)
    if len(frame) < ETH_MIN_FRAME:
        frame += bytes(ETH_MIN_FRAME - len(frame))
    return frame + eth_fcs(frame)

FNV1A32_OFFSET, FNV1A32_PRIME = 2166136261, 16777619


def fnv1a32(data, h=FNV1A32_OFFSET):
    for b in data:
        h = ((h ^ b) * FNV1A32_PRIME) & 0xFFFFFFFF
    return h


def sd_pattern_byte(lba, offset):
    """Initial contents of the modelled SD card (golden model and
    the VHDL testbench card model generate the same pattern)."""
    return (0xA5 + lba * 31 + offset * 7) & 0xFF


# The pattern block repeats every 256 LBAs; precompute once so that
# constructing a model (the self-test builds many) stays cheap.
_SD_PATTERN_BLOCKS = [
    bytes(sd_pattern_byte(lba, off) for off in range(SD_BLOCK_SIZE))
    for lba in range(256)]
# Boot ROM (Stage 6f, DECISIONS #26, flagged for Jeff): 64 KiB
# read-only/executable window at 0x20000000 (moved in #24:
# 0x0F000000 lies inside the 256 MiB RAM) holding the generated
# image (boot/boot.s via tools/make_bootrom.py; identical bytes in
# rtl/f64_bootrom_pkg.vhd).  Layout: +0x00 reset vector (jal over
# the header -- reset PC is BOOTROM_BASE), header 8-byte fields
# +0x08 magic "F64BOOT1", +0x10 version 2, +0x18 ROM base,
# +0x20 ROM size, +0x28 RAM base, +0x30 SoC base, +0x38 harts
# wired, +0x40 harts shaped, +0x48 RAM size (config-dependent,
# spliced by _soc_read), +0x50 entry (= base), +0x58 SD image
# header LBA, +0x60 recommended load address, +0x68 stack reserve
# kept clear at RAM top, +0x70 header size, +0x78 image size;
# code from +0x80.  Loads anywhere in the window read the image
# (zero past its end, no vector loads), stores/atomics fault,
# fetch is allowed.  The ROM loads a kernel image from SD: header
# sector at BOOT_IMAGE_LBA (magic "F64IMG1", version, load, entry,
# length, FNV-1a/32 checksum), payload sectors after it; see
# boot/boot.s for the full contract and fallback codes.
BOOTROM_BASE = 0x20000000
BOOTROM_SIZE = 0x10000
BOOTROM_MAGIC = int.from_bytes(b"F64BOOT1", "little")
BOOTROM_VERSION = 2
BOOTROM_HEADER_SIZE = 0x80
BOOTROM_ENTRY = BOOTROM_BASE
BOOT_IMAGE_LBA = 64
BOOT_IMAGE_MAGIC = int.from_bytes(b"F64IMG1\0", "little")
BOOT_IMAGE_VERSION = 1
BOOT_IMAGE_LOAD_DEFAULT = 0x1000
BOOT_STACK_RESERVE = 0x10000


def make_sd_image(payload, load_addr=BOOT_IMAGE_LOAD_DEFAULT,
                  entry=None, magic=BOOT_IMAGE_MAGIC,
                  version=BOOT_IMAGE_VERSION, checksum=None):
    """SD card bytes with a bootable f64 image at BOOT_IMAGE_LBA
    (header sector + payload sectors; pattern/zero elsewhere is
    the caller's card model).  Keyword overrides exist so tests
    can build bad-magic/bad-checksum cards."""
    if entry is None:
        entry = load_addr
    if checksum is None:
        checksum = fnv1a32(payload)
    header = bytearray(SD_BLOCK_SIZE)
    for off, val in ((0, magic), (8, version), (16, load_addr),
                     (24, entry), (32, len(payload)),
                     (40, checksum)):
        header[off:off + 8] = (val & MASK64).to_bytes(8, "little")
    card = bytearray(BOOT_IMAGE_LBA * SD_BLOCK_SIZE)
    card += header
    card += payload
    card += bytes(-len(card) % SD_BLOCK_SIZE)
    return bytes(card)


def soc_register(pa):
    """Decode a physical MMIO address -> (name, readable, writable)
    or None.  Single statement of the Stage 6a/6b map for the model;
    the RTL core decode and rtl/f64_soc.vhd mirror it
    (DECISIONS #17/#19)."""
    if pa == UART_DATA:
        return ("uart_data", True, True)
    if pa == UART_STATUS:
        return ("uart_status", True, False)
    if BOOTROM_BASE <= pa < BOOTROM_BASE + BOOTROM_SIZE:
        return ("bootrom", True, False)
    if pa in (DDR_STATUS, DDR_SIZE, DDR_RAM_BASE):
        return ("ddr_ro", True, False)
    if pa in (DISP_CTRL, DISP_STATUS, DISP_FB_BASE, DISP_WIDTH,
              DISP_HEIGHT, DISP_STRIDE, DISP_FORMAT, DISP_PERIOD):
        return ("disp_rw", True, True)
    if pa in (DISP_FRAME_COUNT, DISP_FRAME_HASH, DISP_CAPS):
        return ("disp_ro", True, False)
    if pa in (ETH_CTRL, ETH_STATUS, ETH_IRQ_ENABLE, ETH_MAC_LO,
              ETH_MAC_HI, ETH_TX_LEN):
        return ("eth_rw", True, True)
    if pa in (ETH_TX_GO, ETH_RX_ACK):
        return ("eth_wo", False, True)
    if pa in (ETH_RX_LEN, ETH_LINK, ETH_CAPS, ETH_TX_FRAMES,
              ETH_RX_FRAMES, ETH_TX_ERRORS, ETH_RX_ERRORS,
              ETH_RX_FILTERED, ETH_RX_OVERFLOW):
        return ("eth_ro", True, False)
    if ETH_TX_BUF <= pa < ETH_TX_BUF + ETH_BUF_SIZE:
        return ("eth_tx_buf", True, True)
    if ETH_RX_BUF <= pa < ETH_RX_BUF + ETH_BUF_SIZE:
        return ("eth_rx_buf", True, False)
    if pa in (AUDIO_CTRL, AUDIO_STATUS, AUDIO_IRQ_ENABLE, AUDIO_RATE,
              AUDIO_FORMAT, AUDIO_TOTAL, AUDIO_WATERMARK):
        return ("audio_rw", True, True)
    if pa == AUDIO_COMMIT:
        return ("audio_wo", False, True)
    if pa in (AUDIO_LEVEL, AUDIO_CAPS, AUDIO_PLAYED, AUDIO_UNDERRUNS,
              AUDIO_ERRORS, AUDIO_HEAD, AUDIO_TAIL):
        return ("audio_ro", True, False)
    if AUDIO_BUF <= pa < AUDIO_BUF + AUDIO_BUF_SIZE:
        return ("audio_buf", True, True)
    for _base, _dev in ((INF_BASE, (INF_A, INF_B, INF_C, INF_M, INF_K,
                                    INF_N, INF_CFG)),
                        (BLIT_BASE, (BLIT_SRC, BLIT_DST, BLIT_SSTRIDE,
                                     BLIT_DSTRIDE, BLIT_WIDTH,
                                     BLIT_HEIGHT, BLIT_CFG,
                                     BLIT_COLOUR))):
        _off = pa - _base
        if _off in (ACCEL_CTRL, ACCEL_STATUS, ACCEL_RING_BASE,
                    ACCEL_RING_SIZE, ACCEL_RING_TAIL) or _off in _dev:
            return ("accel_rw", True, True)
        if _off in (ACCEL_CAPS, ACCEL_RING_HEAD, ACCEL_COMPLETED,
                    ACCEL_ERRORS):
            return ("accel_ro", True, False)
    if pa == MTIME:
        return ("mtime", True, True)
    if pa == MTIME_FREQ:
        return ("mtime_freq", True, False)
    if pa in MSIP:
        return ("msip", True, True)
    if pa in MTIMECMP:
        return ("mtimecmp", True, True)
    if pa in (GPIO_OUT, GPIO_OE, GPIO_IRQ_MASK):
        return ("gpio_rw", True, True)
    if pa in (GPIO_IN, GPIO_IRQ_STATUS):
        return ("gpio_ro", True, False)
    if pa in (GPIO_OUT_SET, GPIO_OUT_CLEAR):
        return ("gpio_wo", False, True)
    if pa == PLIC_PRIORITY[0] or pa == PLIC_PENDING:
        return ("plic_ro", True, False)
    if pa in PLIC_PRIORITY[1:] or pa in PLIC_ENABLE \
            or pa in PLIC_THRESHOLD or pa in PLIC_CLAIM:
        return ("plic_rw", True, True)
    if pa == SD_CONTROL:
        return ("sd_control", False, True)
    if pa in (SD_STATUS, SD_LBA, SD_IRQ_ENABLE, SD_CLK_DIV):
        return ("sd_rw", True, True)
    if pa == SD_CAPACITY:
        return ("sd_ro", True, False)
    if SD_BUFFER <= pa < SD_BUFFER + SD_BLOCK_SIZE:
        return ("sd_buffer", True, True)
    for port in PS2_PORTS:
        if pa == port["data"]:
            return ("ps2_data", True, True)
        if pa == port["status"]:
            return ("ps2_status", True, True)
        if pa == port["count"]:
            return ("ps2_ro", True, False)
        if pa in (port["irq_enable"], port["control"]):
            return ("ps2_rw", True, True)
    return None

# sstatus bits.  NOTE Stage 1 SPP encoding: SPP=1 means the previous mode
# was U, SPP=0 means S (the opposite polarity to RISC-V; see DECISIONS.md).
SSTATUS = {"SIE": 1 << 0, "SPIE": 1 << 1, "SPP": 1 << 2, "SUM": 1 << 3,
           "MXR": 1 << 4, "FS": 0b11 << 5, "VS": 0b11 << 7,
           "CFREEZE": 1 << 9}
SSTATUS_MASK = 0x3FF      # bits [9:0] all writable in Stage 1

# Interrupt bits in sie/sip: SS=1, ST=5, SE=9.
IRQ = {"SS": 1, "ST": 5, "SE": 9}
IRQ_MASK = (1 << 1) | (1 << 5) | (1 << 9)
_IRQ_ALIASES = {"SS": 1, "SOFTWARE": 1, "ST": 5, "TIMER": 5,
                "SE": 9, "EXTERNAL": 9}

# SYSTEM imm15 sub-functions
SYS_FUNCT = {
    "ECALL": 0, "EBREAK": 1, "WFI": 2, "ERET": 3,
    "FENCE": 4, "FENCE_I": 5, "SFENCE_VMA": 6,
}

# Trap causes (F64-ISA.md section 9).  Interrupt causes have the top bit set
# in scause.
CAUSE = {
    "MISALIGNED_FETCH": 0, "FETCH_ACCESS": 1, "ILLEGAL": 2,
    "BREAKPOINT": 3, "MISALIGNED_LOAD": 4, "LOAD_ACCESS": 5,
    "MISALIGNED_STORE": 6, "STORE_ACCESS": 7,
    "ECALL_U": 8, "ECALL_S": 9,
    "FETCH_PAGE_FAULT": 12, "LOAD_PAGE_FAULT": 13, "STORE_PAGE_FAULT": 15,
}

# CSR numbers (stub file).  Numbering deliberately echoes RISC-V supervisor
# CSRs so a Cranelift/LLVM backend author has familiar landmarks; this is
# not binary compatibility with anything.
CSR = {
    "fcsr": 0x003,
    "sstatus": 0x100, "sie": 0x104, "stvec": 0x105,
    "sscratch": 0x140, "sepc": 0x141, "scause": 0x142,
    "stval": 0x143, "sip": 0x144, "stimecmp": 0x14D, "ptbr": 0x180,
    "pmpcfg0": 0x3A0,
    **{f"pmpaddr{i}": 0x3B0 + i for i in range(8)},
    "cycle": 0xC00, "time": 0xC01, "instret": 0xC02,
    # Performance counters (DECISIONS #38): microarchitectural,
    # read-only, U-readable.  The golden model has no pipeline,
    # so they read as zero here; RTL values are timing-dependent
    # and trace-diff programs must not observe them.
    "perf_rob_full": 0xC03, "perf_iq_full": 0xC04,
    "perf_lsq_full": 0xC05, "perf_icache_miss": 0xC06,
    "perf_dcache_miss": 0xC07, "perf_mispredict": 0xC08,
    "perf_fetch_bubble": 0xC09, "perf_slow_busy": 0xC0A,
    "hartid": 0xF14,
    # Feature discovery: SARCH above (Stage 4b: FP+SIMD, VLEN 16).
    "sarch": 0xF15,
}
CSR_BY_NUM = {v: k for k, v in CSR.items()}
CSR_READ_ONLY = {"cycle", "time", "instret", "hartid", "sarch",
                 "perf_rob_full", "perf_iq_full", "perf_lsq_full",
                 "perf_icache_miss", "perf_dcache_miss",
                 "perf_mispredict", "perf_fetch_bubble",
                 "perf_slow_busy"}
# CSRs readable/writable from U mode; every other CSR traps illegal in U.
CSR_U_ACCESSIBLE = {"fcsr", "cycle", "time", "instret", "hartid", "sarch",
                    "perf_rob_full", "perf_iq_full", "perf_lsq_full",
                    "perf_icache_miss", "perf_dcache_miss",
                    "perf_mispredict", "perf_fetch_bubble",
                    "perf_slow_busy"}

# Paging (Stage 5, F64-ISA.md section 10, DECISIONS #16).  ptbr =
# {mode[63], ASID[59:44], root PPN[43:0]} (bits [62:60] read zero);
# 39-bit canonical VA, 40-bit PA.  64-bit PTE: RSW[63:54] (ignored),
# PPN[53:10], reserved-zero[9:8], D[7] A[6] G[5] U[4] X[3] W[2] R[1] V[0].
PTE = {"V": 1 << 0, "R": 1 << 1, "W": 1 << 2, "X": 1 << 3,
       "U": 1 << 4, "G": 1 << 5, "A": 1 << 6, "D": 1 << 7}
PTBR_MODE = 1 << 63
PTBR_MASK = PTBR_MODE | (0xFFFF << 44) | ((1 << 44) - 1)
TLB_N = 16                    # split I/D, fully associative, round-robin


def _sext(value, bits):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def _s64(v):
    return _sext(v, 64)


def _s32(v):
    return _sext(v, 32)


# --------------------------------------------------------------------------
# Scalar FP engine (Stage 4a).  Exact integer arithmetic throughout:
# a finite value is sign x mant x 2**exp with mant a non-negative
# integer; division/sqrt additionally carry a sticky bit meaning the
# true magnitude is mant x 2**exp plus something in (0, 2**exp).
# _fp_round is the single rounding point (all five rounding modes,
# subnormals, overflow/underflow flags, FTZ output flush), so the
# VHDL -- which mirrors this structure -- has exactly one place to
# agree with.  Semantics choices are DECISIONS #14: canonical quiet
# NaN results, tininess-after-rounding underflow, FTZ flushes
# subnormal inputs (arithmetic/conversions) and subnormal outputs.
# --------------------------------------------------------------------------

# fmt -> (precision p incl. hidden bit, emin, emax, exponent bias, bits)
_FP_FMT = {0: (24, -126, 127, 127, 32), 1: (53, -1022, 1023, 1023, 64)}
_FP_CANON_NAN = {0: 0x7FC00000, 1: 0x7FF8000000000000}


def _fp_box(fmt, bits):
    """Low-64 register image of an FP result: f32 NaN-boxed."""
    if fmt == 0:
        return 0xFFFFFFFF00000000 | (bits & MASK32)
    return bits & MASK64


def _fp_parse(fmt, reg64):
    """Parse an FP operand from a register's low 64 bits.

    Returns dict(sign, kind, quiet, mant, exp, subnormal, raw) with
    kind in zero/finite/inf/nan and value = mant * 2**exp for
    finite/zero.  An f32 operand whose upper 32 bits are not all
    ones is not NaN-boxed and reads as the canonical quiet NaN
    (DECISIONS #14); raw always holds the unboxed format bits.
    """
    p, emin, emax, bias, nbits = _FP_FMT[fmt]
    raw = reg64 & ((1 << nbits) - 1)
    if fmt == 0 and (reg64 >> 32) != MASK32:
        return dict(sign=0, kind="nan", quiet=True, mant=0, exp=0,
                    subnormal=False, raw=raw)
    sign = raw >> (nbits - 1)
    efield = (raw >> (p - 1)) & ((1 << (nbits - p)) - 1)
    frac = raw & ((1 << (p - 1)) - 1)
    if efield == (1 << (nbits - p)) - 1:
        kind = "nan" if frac else "inf"
        return dict(sign=sign, kind=kind, quiet=bool(frac >> (p - 2)),
                    mant=0, exp=0, subnormal=False, raw=raw)
    if efield == 0:
        if frac == 0:
            return dict(sign=sign, kind="zero", quiet=False, mant=0,
                        exp=emin - (p - 1), subnormal=False, raw=raw)
        return dict(sign=sign, kind="finite", quiet=False, mant=frac,
                    exp=emin - (p - 1), subnormal=True, raw=raw)
    return dict(sign=sign, kind="finite", quiet=False,
                mant=(1 << (p - 1)) | frac,
                exp=(efield - bias) - (p - 1), subnormal=False, raw=raw)


def _fp_flush_input(x, ftz):
    """FTZ: a subnormal arithmetic/conversion input reads as zero."""
    if ftz and x["subnormal"]:
        return dict(x, kind="zero", mant=0, subnormal=False)
    return x


def _fp_round(fmt, sign, mant, exp, sticky, rm, ftz):
    """Round sign x (mant x 2**exp + sticky-epsilon) to fmt.

    Returns (format bits, flags).  mant > 0, or mant == 0 with
    sticky for a magnitude below 2**exp (not produced by the
    operations below, handled anyway).  sticky is only ever set
    when exp is far below the result LSB, so it cannot carry into
    the guard bit.
    """
    p, emin, emax, bias, nbits = _FP_FMT[fmt]
    if mant == 0:
        if not sticky:
            return sign << (nbits - 1), 0
        mant, exp = 1, exp - 1        # magnitude in (0, 2**exp)
    e_unb = exp + mant.bit_length() - 1      # value in [2**e, 2**(e+1))
    lsb_exp = max(e_unb - (p - 1), emin - (p - 1))
    shift = lsb_exp - exp
    if shift > 0:
        sig = mant >> shift
        guard = (mant >> (shift - 1)) & 1 if shift >= 1 else 0
        below = mant & ((1 << (shift - 1)) - 1) if shift > 1 else 0
        inexact = bool(guard or below or sticky)
        sticky_bit = bool(below or sticky)
    else:
        sig = mant << (-shift)
        guard = 0
        inexact = bool(sticky)
        sticky_bit = bool(sticky)
    if rm == 0:        # RNE
        inc = bool(guard and (sticky_bit or (sig & 1)))
    elif rm == 4:      # RMM: ties to max magnitude
        inc = bool(guard)
    elif rm == 1:      # RTZ
        inc = False
    elif rm == 3:      # RUP
        inc = not sign and inexact
    else:              # RDN
        inc = bool(sign) and inexact
    sig += 1 if inc else 0
    flags = FP_FLAG["NX"] if inexact else 0
    if e_unb >= emin:
        if sig >> p:                       # rounding carried out
            sig >>= 1
            e_unb += 1
        if e_unb > emax:                   # overflow
            to_inf = rm in (0, 4) or (rm == 3 and not sign) \
                or (rm == 2 and bool(sign))
            if to_inf:
                bits = ((1 << (nbits - p)) - 1) << (p - 1)
            else:                          # largest finite
                bits = (((1 << (nbits - p)) - 2) << (p - 1)) \
                    | ((1 << (p - 1)) - 1)
            return (sign << (nbits - 1)) | bits, \
                FP_FLAG["OF"] | FP_FLAG["NX"]
        bits = ((e_unb + bias) << (p - 1)) | (sig & ((1 << (p - 1)) - 1))
        return (sign << (nbits - 1)) | bits, flags
    # Subnormal or zero result (sig counts subnormal quanta).
    if sig >= (1 << (p - 1)):              # rounded up to min normal
        return (sign << (nbits - 1)) | (1 << (p - 1)), flags
    if inexact:
        flags |= FP_FLAG["UF"]
    if sig and ftz:                        # flush subnormal output
        return sign << (nbits - 1), FP_FLAG["UF"] | FP_FLAG["NX"]
    return (sign << (nbits - 1)) | sig, flags


def _fp_zero(fmt, sign):
    return _fp_box(fmt, sign << (_FP_FMT[fmt][4] - 1))


def _fp_inf(fmt, sign):
    p, emin, emax, bias, nbits = _FP_FMT[fmt]
    return _fp_box(fmt, (sign << (nbits - 1))
                   | (((1 << (nbits - p)) - 1) << (p - 1)))


def _fp_nan(fmt):
    return _fp_box(fmt, _FP_CANON_NAN[fmt])


def _fp_addsub(fmt, a, b, rm, ftz):
    """a + b with b's sign already flipped for FSUB.  a/b parsed,
    FTZ-flushed.  Returns (boxed result, flags)."""
    if a["kind"] == "nan" or b["kind"] == "nan":
        nv = (a["kind"] == "nan" and not a["quiet"]) or \
             (b["kind"] == "nan" and not b["quiet"])
        return _fp_nan(fmt), FP_FLAG["NV"] if nv else 0
    if a["kind"] == "inf" or b["kind"] == "inf":
        if a["kind"] == b["kind"] == "inf" and a["sign"] != b["sign"]:
            return _fp_nan(fmt), FP_FLAG["NV"]
        inf = a if a["kind"] == "inf" else b
        return _fp_inf(fmt, inf["sign"]), 0
    if a["kind"] == "zero" and b["kind"] == "zero":
        sign = a["sign"] & b["sign"]
        if rm == 2 and a["sign"] != b["sign"]:
            sign = 1                       # (+0) + (-0) in RDN is -0
        return _fp_zero(fmt, sign), 0
    exp = min(a["exp"], b["exp"])
    total = ((-1) ** a["sign"]) * (a["mant"] << (a["exp"] - exp)) \
        + ((-1) ** b["sign"]) * (b["mant"] << (b["exp"] - exp))
    if total == 0:                         # exact cancellation
        return _fp_zero(fmt, 1 if rm == 2 else 0), 0
    bits, flags = _fp_round(fmt, 1 if total < 0 else 0,
                            abs(total), exp, False, rm, ftz)
    return _fp_box(fmt, bits), flags


def _fp_mul(fmt, a, b, rm, ftz):
    if a["kind"] == "nan" or b["kind"] == "nan":
        nv = (a["kind"] == "nan" and not a["quiet"]) or \
             (b["kind"] == "nan" and not b["quiet"]) or \
             (a["kind"] == "inf" and b["kind"] == "zero") or \
             (b["kind"] == "inf" and a["kind"] == "zero")
        return _fp_nan(fmt), FP_FLAG["NV"] if nv else 0
    sign = a["sign"] ^ b["sign"]
    if a["kind"] == "inf" or b["kind"] == "inf":
        other = b if a["kind"] == "inf" else a
        if other["kind"] == "zero":
            return _fp_nan(fmt), FP_FLAG["NV"]
        return _fp_inf(fmt, sign), 0
    if a["kind"] == "zero" or b["kind"] == "zero":
        return _fp_zero(fmt, sign), 0
    bits, flags = _fp_round(fmt, sign, a["mant"] * b["mant"],
                            a["exp"] + b["exp"], False, rm, ftz)
    return _fp_box(fmt, bits), flags


def _fp_div(fmt, a, b, rm, ftz):
    if a["kind"] == "nan" or b["kind"] == "nan":
        nv = (a["kind"] == "nan" and not a["quiet"]) or \
             (b["kind"] == "nan" and not b["quiet"])
        return _fp_nan(fmt), FP_FLAG["NV"] if nv else 0
    sign = a["sign"] ^ b["sign"]
    if a["kind"] == "inf" and b["kind"] == "inf":
        return _fp_nan(fmt), FP_FLAG["NV"]
    if a["kind"] == "zero" and b["kind"] == "zero":
        return _fp_nan(fmt), FP_FLAG["NV"]
    if a["kind"] == "inf":
        return _fp_inf(fmt, sign), 0
    if b["kind"] == "inf" or a["kind"] == "zero":
        return _fp_zero(fmt, sign), 0
    if b["kind"] == "zero":
        return _fp_inf(fmt, sign), FP_FLAG["DZ"]
    scale = 220
    quot, rem = divmod(a["mant"] << scale, b["mant"])
    bits, flags = _fp_round(fmt, sign, quot,
                            a["exp"] - b["exp"] - scale,
                            rem != 0, rm, ftz)
    return _fp_box(fmt, bits), flags


def _fp_sqrt(fmt, a, rm, ftz):
    if a["kind"] == "nan":
        return _fp_nan(fmt), 0 if a["quiet"] else FP_FLAG["NV"]
    if a["kind"] == "zero":
        return _fp_zero(fmt, a["sign"]), 0
    if a["sign"]:
        return _fp_nan(fmt), FP_FLAG["NV"]
    if a["kind"] == "inf":
        return _fp_inf(fmt, 0), 0
    mant, exp = a["mant"], a["exp"]
    if exp % 2:
        mant <<= 1
        exp -= 1
    scale = 160
    radicand = mant << (2 * scale)
    root = _isqrt(radicand)
    sticky = root * root != radicand
    bits, flags = _fp_round(fmt, 0, root, exp // 2 - scale,
                            sticky, rm, ftz)
    return _fp_box(fmt, bits), flags


def _isqrt(n):
    """Integer square root (floor), exact for any size."""
    if n < 2:
        return n
    x = 1 << ((n.bit_length() + 1) // 2)
    while True:
        y = (x + n // x) // 2
        if y >= x:
            return x
        x = y


def _fp_fma(fmt, a, b, c, variant, rm, ftz):
    """variant: 0 a*b+c, 1 a*b-c, 2 -(a*b)+c, 3 -(a*b)-c."""
    prod_sign = a["sign"] ^ b["sign"] ^ (1 if variant >= 2 else 0)
    c_sign = c["sign"] ^ (1 if variant % 2 else 0)
    any_snan = any(x["kind"] == "nan" and not x["quiet"]
                   for x in (a, b, c))
    prod_invalid = (a["kind"] == "inf" and b["kind"] == "zero") or \
                   (b["kind"] == "inf" and a["kind"] == "zero")
    if any(x["kind"] == "nan" for x in (a, b, c)) or prod_invalid:
        return _fp_nan(fmt), \
            FP_FLAG["NV"] if (any_snan or prod_invalid) else 0
    prod_inf = a["kind"] == "inf" or b["kind"] == "inf"
    if prod_inf or c["kind"] == "inf":
        if prod_inf and c["kind"] == "inf" and prod_sign != c_sign:
            return _fp_nan(fmt), FP_FLAG["NV"]
        return _fp_inf(fmt, prod_sign if prod_inf else c_sign), 0
    prod_mant = a["mant"] * b["mant"]
    prod_exp = a["exp"] + b["exp"]
    if prod_mant == 0 and c["kind"] == "zero":
        sign = prod_sign & c_sign
        if rm == 2 and prod_sign != c_sign:
            sign = 1
        return _fp_zero(fmt, sign), 0
    exp = min(prod_exp, c["exp"])
    total = ((-1) ** prod_sign) * (prod_mant << (prod_exp - exp)) \
        + ((-1) ** c_sign) * (c["mant"] << (c["exp"] - exp))
    if total == 0:
        return _fp_zero(fmt, 1 if rm == 2 else 0), 0
    bits, flags = _fp_round(fmt, 1 if total < 0 else 0,
                            abs(total), exp, False, rm, ftz)
    return _fp_box(fmt, bits), flags


def _fp_compare(fmt, a, b):
    """Returns -1/0/1, or None if either is NaN.  -0 == +0."""
    if a["kind"] == "nan" or b["kind"] == "nan":
        return None
    def key(x):
        if x["kind"] == "inf":
            mag = (2, 0, 0)
        elif x["kind"] == "zero":
            mag = (0, 0, 0)
        else:
            # Normalise mantissa to a fixed width for comparison.
            mag = (1, x["exp"] + x["mant"].bit_length(),
                   x["mant"] << (64 - x["mant"].bit_length()))
        return (0, mag) if not x["sign"] else (1, mag)
    ka, kb = key(a), key(b)
    if ka[1] == (0, 0, 0) and kb[1] == (0, 0, 0):
        return 0
    if ka[0] != kb[0]:
        return -1 if ka[0] else 1
    if ka[1] == kb[1]:
        return 0
    less = ka[1] < kb[1]
    if ka[0]:
        less = not less
    return -1 if less else 1


def _fp_to_int(fmt, a, width, signed, rm, ftz):
    """Saturating FP->int conversion.  Returns (value, flags) with
    value already sign-extended to 64 bits for width 32 (both W and
    WU, RISC-V style) and masked to 64 bits."""
    lo = -(1 << (width - 1)) if signed else 0
    hi = (1 << (width - 1)) - 1 if signed else (1 << width) - 1
    def finish(v, flags):
        if width == 32:
            v = _s32(v & MASK32)
        return v & MASK64, flags
    if a["kind"] == "nan":
        # Saturating: NaN converts to the maximum (JS-adjacent
        # primitive per ISA section 7; DECISIONS #14 flags this --
        # RISC-V saturates NaN to max for signed, max for unsigned).
        return finish(hi, FP_FLAG["NV"])
    if a["kind"] == "inf":
        return finish(hi if not a["sign"] else lo, FP_FLAG["NV"])
    a = _fp_flush_input(a, ftz)
    if a["kind"] == "zero":
        return finish(0, 0)
    mant, exp = a["mant"], a["exp"]
    if exp >= 0:
        mag, inexact, guard, sticky_bit = mant << exp, False, 0, False
        sig_lsb = mag & 1
    else:
        shift = -exp
        mag = mant >> shift
        guard = (mant >> (shift - 1)) & 1 if shift >= 1 else 0
        below = mant & ((1 << (shift - 1)) - 1) if shift > 1 else 0
        inexact = bool(guard or below)
        sticky_bit = bool(below)
        sig_lsb = mag & 1
    if rm == 0:
        inc = bool(guard and (sticky_bit or sig_lsb))
    elif rm == 4:
        inc = bool(guard)
    elif rm == 1:
        inc = False
    elif rm == 3:
        inc = not a["sign"] and inexact
    else:
        inc = bool(a["sign"]) and inexact
    mag += 1 if inc else 0
    value = -mag if a["sign"] else mag
    if value > hi:
        return finish(hi, FP_FLAG["NV"])
    if value < lo:
        return finish(lo, FP_FLAG["NV"])
    return finish(value, FP_FLAG["NX"] if inexact else 0)


def _fp_from_int(fmt, value, rm, ftz):
    sign = 1 if value < 0 else 0
    bits, flags = _fp_round(fmt, sign, abs(value), 0, False, rm, ftz)
    return _fp_box(fmt, bits), flags


def _fp_convert(dst_fmt, src_fmt, a, rm, ftz):
    if a["kind"] == "nan":
        return _fp_nan(dst_fmt), \
            0 if a["quiet"] else FP_FLAG["NV"]
    if a["kind"] == "inf":
        return _fp_inf(dst_fmt, a["sign"]), 0
    a = _fp_flush_input(a, ftz)
    if a["kind"] == "zero":
        return _fp_zero(dst_fmt, a["sign"]), 0
    bits, flags = _fp_round(dst_fmt, a["sign"], a["mant"], a["exp"],
                            False, rm, ftz)
    return _fp_box(dst_fmt, bits), flags


def _fp_class(fmt, a):
    """FCLASS mask, RISC-V bit order (DECISIONS #14)."""
    if a["kind"] == "nan":
        return 1 << (8 if not a["quiet"] else 9)
    if a["kind"] == "inf":
        return 1 << (0 if a["sign"] else 7)
    if a["kind"] == "zero":
        return 1 << (3 if a["sign"] else 4)
    if a["subnormal"]:
        return 1 << (2 if a["sign"] else 5)
    return 1 << (1 if a["sign"] else 6)


# --------------------------------------------------------------------------
# Encoders (used by the assembler and by this file's self-tests)
# --------------------------------------------------------------------------

def enc_r(op_name, rd, rs1, rs2, funct):
    return ((OP[op_name] << 25) | (rd << 20) | (rs1 << 15)
            | (rs2 << 10) | (funct & 0x3FF))


def enc_alu_r(mnemonic, rd, rs1, rs2=0):
    return enc_r("ALU_R", rd, rs1, rs2, FUNCT_ALU[mnemonic])


def enc_atomic(op_name, rd, rs1, rs2=0, size="D", aq=False,
               rl=False, operation=0):
    """LR/SC/AMO word (DECISIONS #21).  For AMO, operation is a
    FUNCT_AMO value (or use enc_amo with the operation name)."""
    funct = ((ATOMIC_SIZE[size] << 7) | (bool(aq) << 6)
             | (bool(rl) << 5) | (operation & 0x1F))
    return enc_r(op_name, rd, rs1, rs2, funct)


def enc_amo(name, rd, rs1, rs2, size="D", aq=False, rl=False):
    return enc_atomic("AMO", rd, rs1, rs2, size=size, aq=aq, rl=rl,
                      operation=FUNCT_AMO[name])


def enc_r3(mnemonic, rd, rs1, rs2, rs3):
    return ((OP["ALU_R3"] << 25) | (rd << 20) | (rs1 << 15)
            | (rs2 << 10) | (rs3 << 5) | FUNCT_R3[mnemonic])


def enc_fp_r(mnemonic, rd, rs1, rs2, fmt="D", rm="DYN"):
    funct = (FP_FMT[fmt] << 7) | (FP_RM[rm] << 4) | FUNCT_FP_R[mnemonic]
    return enc_r("FP_R", rd, rs1, rs2, funct)


def enc_fp_r3(mnemonic, rd, rs1, rs2, rs3, fmt="D"):
    funct5 = (FP_FMT[fmt] << 4) | (FUNCT_FP_R3[mnemonic] << 2)
    return ((OP["FP_R3"] << 25) | (rd << 20) | (rs1 << 15)
            | (rs2 << 10) | (rs3 << 5) | funct5)


def enc_fp_mv(mnemonic, rd, rs1, rm="DYN"):
    funct = (FP_RM[rm] << 7) | FUNCT_FP_MV[mnemonic]
    return enc_r("FP_MV", rd, rs1, 0, funct)


def enc_v(op_name, mnemonic, vd, vs1, vs2, width="I32", mask=0):
    """V_R / V_R2 instruction word."""
    table = FUNCT_V_R if op_name == "V_R" else FUNCT_V_R2
    funct = (V_WIDTH[width] << 7) | (table[mnemonic] << 3) | mask
    return enc_r(op_name, vd, vs1, vs2, funct)


def enc_vld(vd, rs1, byte_offset, mask=0):
    assert byte_offset % 16 == 0, "VLD offset must be 16-aligned"
    imm12 = byte_offset >> 4
    assert -2048 <= imm12 <= 2047, "VLD offset out of range"
    return ((OP["VLD"] << 25) | (vd << 20) | (rs1 << 15)
            | ((imm12 & 0xFFF) << 3) | mask)


def enc_vst(vs, rs1, byte_offset, mask=0):
    assert byte_offset % 16 == 0, "VST offset must be 16-aligned"
    imm12 = byte_offset >> 4
    assert -2048 <= imm12 <= 2047, "VST offset out of range"
    return ((OP["VST"] << 25) | (vs << 20) | (rs1 << 15)
            | ((imm12 & 0xFFF) << 3) | mask)


def enc_vbcast(vd, src, kind="GPR", width="I32", mask=0, index=0):
    funct = (V_WIDTH[width] << 7) | (V_BCAST_KIND[kind] << 3) | mask
    vs2 = index if kind == "ELEM" else 0
    return enc_r("V_BCAST", vd, src, vs2, funct)


def enc_vi(mnemonic, vd, vs1, imm5, width="I32", mask=0):
    funct = (V_WIDTH[width] << 7) | (FUNCT_V_I[mnemonic] << 3) | mask
    return ((OP["V_I"] << 25) | (vd << 20) | (vs1 << 15)
            | ((imm5 & 0x1F) << 10) | funct)


def enc_k(mnemonic, kd, ks1, ks2=0):
    """Mask-logic word (V_I funct space, width/mask fields zero).
    KMOV_K_X: kd, GPR rs1 in vs1 field.  KMOV_X_K: GPR rd in vd
    field, ks1 in vs1 field low 3 bits."""
    return enc_vi(mnemonic, kd, ks1, ks2, width="I8", mask=0)


def enc_i(op_name, rd, rs1, imm15):
    return ((OP[op_name] << 25) | (rd << 20) | (rs1 << 15)
            | (imm15 & 0x7FFF))


def enc_s(op_name, rs2, rs1, imm15):
    return ((OP[op_name] << 25) | (rs2 << 20) | (rs1 << 15)
            | (imm15 & 0x7FFF))


def enc_b(op_name, rs1, rs2, byte_offset):
    assert byte_offset % 4 == 0, "branch offset must be 4-aligned"
    imm = byte_offset >> 2
    assert -16384 <= imm <= 16383, "branch offset out of range"
    imm &= 0x7FFF
    return ((OP[op_name] << 25) | (((imm >> 10) & 0x1F) << 20)
            | (rs1 << 15) | (rs2 << 10) | (imm & 0x3FF))


def enc_u(op_name, rd, imm20):
    return (OP[op_name] << 25) | (rd << 20) | (imm20 & 0xFFFFF)


def enc_j(rd, byte_offset):
    assert byte_offset % 4 == 0, "jump offset must be 4-aligned"
    imm = byte_offset >> 2
    assert -(1 << 19) <= imm < (1 << 19), "jump offset out of range"
    return enc_u("JAL", rd, imm & 0xFFFFF)


NOP = enc_i("ADDI", 0, 0, 0)


class Trap(Exception):
    """Precise trap.  With dispatch_traps=True the model sets
    sepc/scause/stval and vectors to stvec (F64-ISA.md section 9);
    otherwise the trap propagates to the caller, as in the original
    self-tests."""

    def __init__(self, cause, epc, tval=0):
        super().__init__(f"trap cause={cause} epc={epc:#x} tval={tval:#x}")
        self.cause = cause
        self.epc = epc
        self.tval = tval


class SparseMem:
    """Byte-addressable RAM backed by 4 KiB pages allocated on
    write (DECISIONS #24): a 256 MiB default must not cost a
    256 MiB zeroed bytearray per model instance.  Supports the
    bytearray subset callers use: len, int/slice get (bytes) and
    set.  Unwritten bytes read 0."""

    PAGE = 4096

    def __init__(self, size):
        self.size = size
        self.pages = {}

    def __len__(self):
        return self.size

    def __getitem__(self, key):
        if isinstance(key, slice):
            start, stop, step = key.indices(self.size)
            assert step == 1, "SparseMem slice step"
            out = bytearray(stop - start)
            off = 0
            while off < len(out):
                addr = start + off
                page = self.pages.get(addr // self.PAGE)
                lo = addr % self.PAGE
                n = min(self.PAGE - lo, len(out) - off)
                if page is not None:
                    out[off:off + n] = page[lo:lo + n]
                off += n
            return bytes(out)
        if key < 0:
            key += self.size
        page = self.pages.get(key // self.PAGE)
        return page[key % self.PAGE] if page is not None else 0

    def __setitem__(self, key, value):
        if isinstance(key, slice):
            start, stop, step = key.indices(self.size)
            assert step == 1, "SparseMem slice step"
            data = bytes(value)
            assert len(data) == stop - start, "SparseMem slice size"
            off = 0
            while off < len(data):
                addr = start + off
                page = self.pages.get(addr // self.PAGE)
                if page is None:
                    page = self.pages[addr // self.PAGE] = \
                        bytearray(self.PAGE)
                lo = addr % self.PAGE
                n = min(self.PAGE - lo, len(data) - off)
                page[lo:lo + n] = data[off:off + n]
                off += n
            return
        if key < 0:
            key += self.size
        page = self.pages.get(key // self.PAGE)
        if page is None:
            page = self.pages[key // self.PAGE] = bytearray(self.PAGE)
        page[key % self.PAGE] = value


class F64:
    """Golden model.  Flat RAM at 0 plus UART MMIO; S/U modes, PMP,
    scalar FP (Stage 4a), 128-bit SIMD (Stage 4b), Sv39-style
    paging/TLB (Stage 5), Stage 6a SoC (timer/GPIO/PLIC/boot-ROM
    header, DECISIONS #17), Stage 6b SD-over-SPI (DECISIONS #19),
    LR/SC/AMO atomics (DECISIONS #21), opt-in trap/interrupt
    dispatch.  No crypto yet."""

    def __init__(self, mem_size=RAM_SIZE_DEFAULT, pc=BOOTROM_BASE,
                 dispatch_traps=False, uart_in=b"", gpio_in=0,
                 sd_present=True, sd_blocks=SD_DEFAULT_BLOCKS,
                 sd_card=None, ps2_kbd_in=b"", ps2_mouse_in=b"",
                 eth_rx_frames=(), eth_link_up=True, hart_id=0):
        self.mem = SparseMem(mem_size)
        self.mem_size = mem_size
        self.regs = [0] * 32          # r0 hardwired zero
        self.vregs = [0] * 32         # 128-bit v0..v31 (scalar FP low)
        self.kregs = [0xFFFF] + [0] * 7   # mask k0..k7, k0 all-ones
        self.pc = pc
        self.mode = "S"               # reset: S, PC=boot ROM (#26)
        self.dispatch_traps = dispatch_traps
        self.csrs = {name: 0 for name in CSR}
        # Reset stimecmp to "never" so no spurious timer interrupt fires
        # before software arms it (time starts at 0).
        self.csrs["stimecmp"] = MASK64
        self.csrs["sarch"] = SARCH    # FP+SIMD+atomics+paging, VLEN 16
        self.hart_id = hart_id        # quad: 0..3, hartid CSR
        self.csrs["hartid"] = hart_id
        # LR reservation: physical cache-line base (32 B granule)
        # or None.  Invalidation rules: DECISIONS #21.
        self.reservation = None
        # Split TLBs (Stage 5): entries are dicts or None; see
        # _translate.  The RTL mirrors size/replacement/invalidation
        # so stale-translation behaviour matches until SFENCE.VMA.
        self.itlb = [None] * TLB_N
        self.dtlb = [None] * TLB_N
        self._itlb_rr = 0
        self._dtlb_rr = 0
        self.instret = 0
        # (pc, rd, value) commit trace; rd = 32+vd for v writes
        # (128-bit value), 64+kd for mask writes, -1 for stores/
        # branches and other non-writing instructions.
        self.trace = []
        # UART: transmitted bytes are captured; received bytes are a queue.
        # uart_in may be assigned bytes/list/bytearray at any time; loads
        # consume from the front.
        self.uart_out = bytearray()
        self.uart_in = bytearray(uart_in)
        # Externally injected pending interrupts: a set of names
        # ("SS"/"software", "ST"/"timer", "SE"/"external") and/or bit
        # numbers (1/5/9).  The timer also pends when time >= stimecmp.
        self.pending_interrupts = set()
        self.trap_count = 0           # dispatched traps/interrupts
        # Stage 6a SoC state (DECISIONS #17).  mtime ticks once per
        # retired instruction in the model and once per clock in the
        # RTL, so exact mtime values are timing-dependent and must
        # not be compared across the two; expiry (mtime >= mtimecmp)
        # and the compare registers are architectural.  CFREEZE does
        # not stop mtime (it freezes the core counters, not the SoC).
        self.mtime = 0
        self.msip = [0] * 4
        self.soc_mtimecmp = [MASK64] * 4   # reset to "never", as stimecmp
        self.gpio_out = 0
        self.gpio_oe = 0
        self.gpio_irq_mask = 0
        # External pin levels for pins not driven (buttons); the TB
        # drives the same default (0) unless its GPIO_IN generic says
        # otherwise.  May be assigned at any time.
        self.gpio_in = gpio_in & 0xFFFFFFFF
        self.plic_priority = [0] * 32
        self.plic_enable = [0] * 4
        self.plic_threshold = [0] * 4
        # Gateway state: source -> claiming context, or None.  A
        # claimed source does not pend again until complete, even
        # though its level stays asserted (PLIC claim/complete).
        self.plic_claimed_by = [None] * 32
        # Stage 6b SD controller + modelled card (DECISIONS #19).
        # The card is sd_blocks x 512 bytes, pattern-filled unless
        # sd_card bytes are supplied (padded/truncated to size);
        # sd_present=False models an empty slot (INIT times out).
        # Commands complete functionally at the CONTROL store; the
        # RTL SPI transfer is asynchronous, so BUSY is never set
        # here -- completion state (DONE/ERROR/code/R1) is exact.
        self.sd_present = sd_present
        self.sd_blocks = sd_blocks
        if sd_card is None:
            self.sd_card = bytearray(b"".join(
                _SD_PATTERN_BLOCKS[lba & 0xFF]
                for lba in range(sd_blocks)))
        else:
            self.sd_card = bytearray(sd_card[:sd_blocks * SD_BLOCK_SIZE])
            self.sd_card += bytes(
                sd_blocks * SD_BLOCK_SIZE - len(self.sd_card))
        self.sd_buf = bytearray(SD_BLOCK_SIZE)
        self.sd_lba = 0
        self.sd_irq_enable = 0
        self.sd_clk_div = 0
        self.sd_ready = False       # INIT succeeded (READY/CCS bits)
        self.sd_done = False
        self.sd_error = False
        self.sd_err = SD_ERR_NONE
        self.sd_r1 = 0xFF
        self.sd_last_cmd = 0
        # Stage 6c PS/2 ports (DECISIONS #20): injected RX bytes
        # fill the 16-byte FIFO at construction (overflow drops +
        # sticky bit, as RTL); TX bytes captured per port.
        self.ps2_fifo = [[], []]
        self.ps2_overflow = [False, False]
        self.ps2_irq_enable = [0, 0]
        self.ps2_enable = [1, 1]
        self.ps2_out = [bytearray(), bytearray()]
        for i, data in enumerate((ps2_kbd_in, ps2_mouse_in)):
            for b in bytes(data):
                self._ps2_rx(i, b)
        # Stage 6e display (DECISIONS #25): reset mode is the
        # default 1280x720 XRGB8888, disabled; FB default sits
        # above the BSP layout in the 256 MiB config (invalid, so
        # STATUS.valid=0, in the legacy 256 KiB sim config until
        # software points it at real RAM).
        self.disp_ctrl = 0
        self.disp_fb_base = DISP_DEFAULT_FB
        self.disp_width = 1280
        self.disp_height = 720
        self.disp_stride = 1280 * 4
        self.disp_format = DISP_FMT_XRGB8888
        self.disp_period = 0            # auto
        self.disp_frame_count = 0
        self.disp_frame_hash = 0
        self.disp_vsync = False
        self.disp_error = False
        self.disp_active = False
        self._disp_latched = None       # dict, see _disp_latch
        self._disp_tick_in_frame = 0
        self._disp_scan_idx = 0         # visible byte index
        self._disp_hash_work = FNV1A32_OFFSET
        # Stage 6g Ethernet MAC (DECISIONS #27): peer wire frames
        # (incl. FCS) injected at construction land in the RX
        # window / counters exactly as RTL byte-stream injection
        # does; transmitted wire frames are captured in eth_out.
        self.eth_ctrl = ETH_CTRL_ENABLE
        self.eth_irq_enable = 0
        self.eth_mac = bytearray(ETH_DEFAULT_MAC)
        self.eth_tx_buf = bytearray(ETH_BUF_SIZE)
        self.eth_rx_buf = bytearray(ETH_BUF_SIZE)
        self.eth_tx_len = 0
        self.eth_rx_len = 0
        self.eth_rx_ready = False
        self.eth_tx_done = False
        self.eth_error = False
        self.eth_link_up = bool(eth_link_up)
        self.eth_tx_frames = 0
        self.eth_rx_frames = 0
        self.eth_tx_errors = 0
        self.eth_rx_errors = 0
        self.eth_rx_filtered = 0
        self.eth_rx_overflow = 0
        self.eth_out = []
        for frame in eth_rx_frames:
            self.eth_inject(frame)
        # Stage 6h audio (DECISIONS #28): stopped, 48 kHz S16
        # stereo default, empty FIFO; audio_out captures the exact
        # PCM byte stream (real frames + underrun silence).
        self.audio_irq_enable = 0
        self.audio_rate = 48000
        self.audio_format = 0
        self.audio_total = 0
        self.audio_watermark = 64
        self.audio_buf = bytearray(AUDIO_BUF_SIZE)
        self.audio_level = 0
        self.audio_head = 0
        self.audio_tail = 0
        self.audio_running = False
        self.audio_done = False
        self.audio_underrun = False
        self.audio_error = False
        self.audio_played = 0
        self.audio_underruns = 0
        self.audio_errors = 0
        self.audio_out = bytearray()
        self._audio_latched = None   # dict at start: fmt/total/wm/remain
        # Stage 8a/8b accelerators (DECISIONS #35): [inference,
        # blitter] register/ring state.  Jobs complete functionally
        # at the start/doorbell store, so busy is never observed
        # here; completion state, counters, descriptor writeback
        # and DMA results in RAM are exact.
        self.accel = [dict(ctrl=0, done=False, error=False, err=0,
                           ring_base=0, ring_size=0, ring_head=0,
                           ring_tail=0, completed=0, errors=0,
                           regs={}) for _ in range(2)]

    # -- UART --------------------------------------------------------------
    def _uart_rx_ready(self):
        return len(self.uart_in) > 0

    def _uart_rx_pop(self):
        if isinstance(self.uart_in, (bytes, bytearray)):
            if not self.uart_in:
                return 0
            byte = self.uart_in[0]
            self.uart_in = bytearray(self.uart_in[1:])
            return byte
        # list (or other sequence) queue
        if not self.uart_in:
            return 0
        return self.uart_in.pop(0) & 0xFF

    def _uart_status(self):
        return (1 if self._uart_rx_ready() else 0) | (1 << 1)  # TX-ready=1

    # -- Stage 6a SoC: GPIO / PLIC (DECISIONS #17) -------------------------
    def _gpio_pins(self):
        return ((self.gpio_out & self.gpio_oe)
                | (self.gpio_in & ~self.gpio_oe)) & 0xFFFFFFFF

    def _gpio_irq_status(self):
        return self._gpio_pins() & self.gpio_irq_mask

    def _ps2_rx(self, port, byte):
        if not self.ps2_enable[port]:
            return
        if len(self.ps2_fifo[port]) >= PS2_FIFO_DEPTH:
            self.ps2_overflow[port] = True
        else:
            self.ps2_fifo[port].append(byte & 0xFF)

    def _ps2_status(self, port):
        st = PS2_ST_TX_READY
        if self.ps2_fifo[port]:
            st |= PS2_ST_RX_READY
        if self.ps2_overflow[port]:
            st |= PS2_ST_OVERFLOW
        return st

    # -- Stage 6e display (DECISIONS #25) --------------------------------
    def _disp_mode_valid(self):
        bpp = DISP_BPP.get(self.disp_format)
        if bpp is None:
            return False
        if not (DISP_MIN_W <= self.disp_width <= DISP_MAX_W
                and DISP_MIN_H <= self.disp_height <= DISP_MAX_H):
            return False
        row = self.disp_width * bpp
        if not (row <= self.disp_stride <= DISP_MAX_STRIDE):
            return False
        if self.disp_fb_base & 7:
            return False
        end = (self.disp_fb_base
               + self.disp_stride * (self.disp_height - 1) + row)
        return end <= self.mem_size

    def _disp_status(self):
        st = 0
        if self.disp_active:
            st |= DISP_ST_ACTIVE
        if self.disp_vsync:
            st |= DISP_ST_VSYNC
        if self._disp_mode_valid():
            st |= DISP_ST_VALID
        if self.disp_error:
            st |= DISP_ST_ERROR
        return st

    def _disp_latch(self):
        """Latch shadow config for a new frame; invalid mode stops
        scanout and sticks ERROR (CTRL.enable stays set)."""
        if not self._disp_mode_valid():
            self.disp_active = False
            self._disp_latched = None
            self.disp_error = True
            return
        bpp = DISP_BPP[self.disp_format]
        row = self.disp_width * bpp
        visible = row * self.disp_height
        self._disp_latched = {
            "fb": self.disp_fb_base, "row": row,
            "stride": self.disp_stride, "visible": visible,
            "period": self.disp_period or visible}
        self.disp_active = True
        self._disp_tick_in_frame = 0
        self._disp_scan_idx = 0
        self._disp_hash_work = FNV1A32_OFFSET

    def _disp_tick(self, n=1):
        """Advance scanout n ticks (1 byte hashed per tick)."""
        while n > 0 and self.disp_active:
            lat = self._disp_latched
            step = min(n, lat["period"] - self._disp_tick_in_frame)
            if self._disp_scan_idx < lat["visible"]:
                chunk = min(step, lat["visible"] - self._disp_scan_idx)
                idx = self._disp_scan_idx
                h = self._disp_hash_work
                for i in range(idx, idx + chunk):
                    addr = (lat["fb"] + (i // lat["row"]) * lat["stride"]
                            + (i % lat["row"]))
                    h = ((h ^ self.mem[addr]) * FNV1A32_PRIME) & 0xFFFFFFFF
                self._disp_hash_work = h
                self._disp_scan_idx += chunk
                self._disp_tick_in_frame += chunk
                n -= chunk
            else:
                self._disp_tick_in_frame += step
                n -= step
            if self._disp_tick_in_frame >= lat["period"]:
                self.disp_frame_count = (self.disp_frame_count + 1) & MASK64
                self.disp_vsync = True
                if self._disp_scan_idx >= lat["visible"]:
                    self.disp_frame_hash = self._disp_hash_work
                else:
                    self.disp_error = True      # underrun: hash stale
                if self.disp_ctrl & DISP_CTRL_ENABLE:
                    self._disp_latch()
                else:
                    self.disp_active = False

    def _disp_frame_bytes(self):
        """Visible bytes of the latched (or configured) frame, for
        dump/hash checks by tests and the future Rust emulator."""
        lat = self._disp_latched
        if lat is None:
            if not self._disp_mode_valid():
                return b""
            row = self.disp_width * DISP_BPP[self.disp_format]
            lat = {"fb": self.disp_fb_base, "row": row,
                   "stride": self.disp_stride}
        out = bytearray()
        rows = lat["visible"] // lat["row"] if "visible" in lat \
            else self.disp_height
        for r in range(rows):
            start = lat["fb"] + r * lat["stride"]
            out += bytes(self.mem[start:start + lat["row"]])
        return bytes(out)

    # -- Stage 6g Ethernet MAC (DECISIONS #27) -------------------------
    def _eth_status(self):
        st = 0
        if self.eth_link_up:
            st |= ETH_ST_LINK
        # TX_BUSY never set here: TX completes at the TX_GO store
        # (RTL streams; busy duration is timing-dependent, #19/#27).
        if self.eth_rx_ready:
            st |= ETH_ST_RX_READY
        if self.eth_tx_done:
            st |= ETH_ST_TX_DONE
        if self.eth_error:
            st |= ETH_ST_ERROR
        return st

    def eth_inject(self, wire):
        """Peer -> MAC: one wire frame incl. FCS.  Deterministic
        drop rules, in order: disabled/link-down/RX-occupied ->
        overflow (buffer untouched); runt/oversize/bad-FCS ->
        rx_errors + error sticky (buffer holds the received bytes
        up to the window size, as RTL streaming does); other-
        unicast while not promiscuous -> filtered (no error);
        else delivered: RX_LEN = wire-4, rx_ready set.  Broadcast
        and multicast are always accepted."""
        wire = bytes(wire)
        if not self.eth_ctrl & ETH_CTRL_ENABLE or not self.eth_link_up \
                or self.eth_rx_ready:
            self.eth_rx_overflow = (self.eth_rx_overflow + 1) & 0xFFFFFFFF
            self.eth_error = True
            return
        n = min(len(wire), ETH_BUF_SIZE)
        self.eth_rx_buf[:n] = wire[:n]
        if not ETH_MIN_WIRE <= len(wire) <= ETH_MAX_WIRE \
                or eth_fcs(wire[:-4]) != wire[-4:]:
            self.eth_rx_errors = (self.eth_rx_errors + 1) & 0xFFFFFFFF
            self.eth_error = True
            return
        dst = wire[:6]
        if dst != bytes(self.eth_mac) and not dst[0] & 1 \
                and not self.eth_ctrl & ETH_CTRL_PROMISC:
            self.eth_rx_filtered = (self.eth_rx_filtered + 1) & 0xFFFFFFFF
            return
        self.eth_rx_len = len(wire) - 4
        self.eth_rx_ready = True
        self.eth_rx_frames = (self.eth_rx_frames + 1) & 0xFFFFFFFF

    def _eth_tx_go(self):
        """TX_GO store of 1: validate and transmit functionally.
        Any failure (disabled, link down, TX_LEN outside
        14..1514) completes with tx_done + error sticky +
        tx_errors and no wire frame, so the driver always wakes."""
        self.eth_tx_done = True
        if not self.eth_ctrl & ETH_CTRL_ENABLE or not self.eth_link_up \
                or not 14 <= self.eth_tx_len <= ETH_MAX_FRAME:
            self.eth_tx_errors = (self.eth_tx_errors + 1) & 0xFFFFFFFF
            self.eth_error = True
            return
        self.eth_out.append(
            eth_wire(self.eth_tx_buf[:self.eth_tx_len]))
        self.eth_tx_frames = (self.eth_tx_frames + 1) & 0xFFFFFFFF

    # -- Stage 6h audio I2S/PCM (DECISIONS #28) ------------------------
    def _audio_frame_bytes(self):
        fmt = (self._audio_latched["format"] if self.audio_running
               else self.audio_format)
        return AUDIO_FMT_BYTES.get(fmt, 4)

    def _audio_capacity(self):
        return AUDIO_BUF_SIZE // self._audio_frame_bytes()

    def _audio_valid(self):
        return (self.audio_rate in AUDIO_RATES
                and self.audio_format in AUDIO_FMT_BYTES
                and self.audio_watermark
                <= AUDIO_BUF_SIZE // AUDIO_FMT_BYTES[self.audio_format])

    def _audio_low(self):
        return (self.audio_running and self.audio_level
                <= self._audio_latched["watermark"])

    def _audio_status(self):
        st = 0
        if self.audio_running:
            st |= AUDIO_ST_RUNNING
        if self._audio_low():
            st |= AUDIO_ST_LOW
        if self.audio_done:
            st |= AUDIO_ST_DONE
        if self.audio_underrun:
            st |= AUDIO_ST_UNDERRUN
        if self.audio_error:
            st |= AUDIO_ST_ERROR
        if self._audio_valid():
            st |= AUDIO_ST_VALID
        return st

    def _audio_flush(self):
        self.audio_level = 0
        self.audio_head = 0
        self.audio_tail = 0

    def _audio_error_event(self):
        self.audio_error = True
        self.audio_errors = (self.audio_errors + 1) & 0xFFFFFFFF

    def _audio_start(self):
        """CTRL.enable 0->1: latch config and run, or error-complete
        (done+error, enable auto-clears) so a waiter always wakes."""
        self.audio_done = False
        self.audio_underrun = False
        self.audio_error = False
        if not self._audio_valid():
            self.audio_done = True
            self._audio_error_event()
            return
        self._audio_latched = {
            "format": self.audio_format, "rate": self.audio_rate,
            "total": self.audio_total,
            "watermark": self.audio_watermark,
            "remain": self.audio_total}
        self.audio_running = True

    def _audio_commit(self, n):
        """Append n frames written at TAIL; overcommit (n > free
        space) is rejected whole + error, FIFO untouched."""
        if n == 0:
            return
        if n > self._audio_capacity() - self.audio_level:
            self._audio_error_event()
            return
        self.audio_tail = (self.audio_tail + n) % self._audio_capacity()
        self.audio_level += n

    def _audio_tick(self, n=1):
        """Stream n frames, 1 per tick: FIFO frame at HEAD, or
        silence + underrun when empty.  Bounded TOTAL reaching
        zero stops with done sticky (enable auto-clears)."""
        while n > 0 and self.audio_running:
            n -= 1
            fb = self._audio_frame_bytes()
            if self.audio_level > 0:
                off = self.audio_head * fb
                self.audio_out += self.audio_buf[off:off + fb]
                self.audio_head = ((self.audio_head + 1)
                                   % self._audio_capacity())
                self.audio_level -= 1
                self.audio_played = (self.audio_played + 1) & 0xFFFFFFFF
            else:
                self.audio_out += bytes(fb)      # silence frame
                self.audio_underrun = True
                self.audio_underruns = \
                    (self.audio_underruns + 1) & 0xFFFFFFFF
            lat = self._audio_latched
            if lat["total"]:
                lat["remain"] -= 1
                if lat["remain"] <= 0:
                    self.audio_running = False
                    self.audio_done = True

    # -- Stage 8a/8b inference + blitter (DECISIONS #35) -------------
    def _accel_status(self, i):
        a = self.accel[i]
        st = 0
        if a["done"]:
            st |= ACCEL_ST_DONE
        # BUSY never set: functional completion (SD contract #19).
        if a["error"]:
            st |= ACCEL_ST_ERROR
        if a["ring_head"] != a["ring_tail"]:
            st |= ACCEL_ST_RING
        return st | ((a["err"] & 0xFF) << 8)

    def _accel_range_ok(self, addr, length):
        return addr + length <= self.mem_size

    def _accel_validate(self, i, prm):
        """Whole-job validation before any DMA write; returns an
        ACCEL_ERR_* code.  Mirrored in rtl/f64_soc.vhd and the Rust
        emulator."""
        if i == 0:      # inference: C[MxN] = requant(A[MxK] . B[KxN])
            if not prm["m"] or not prm["k"] or not prm["n"] \
                    or prm["shift"] > 31:
                return ACCEL_ERR_DIMS
            if prm["c"] & 3 \
                    or not self._accel_range_ok(
                        prm["a"], prm["m"] * prm["k"]) \
                    or not self._accel_range_ok(
                        prm["b"], prm["k"] * prm["n"]) \
                    or not self._accel_range_ok(
                        prm["c"], prm["m"] * prm["n"] * 4):
                return ACCEL_ERR_ADDR
            return ACCEL_ERR_NONE
        # blitter: XRGB8888 fill/copy/alpha, strides in pixels
        if prm["mode"] > 2 or not prm["w"] or not prm["h"]:
            return ACCEL_ERR_DIMS
        if prm["dstride"] < prm["w"] or (prm["mode"] != 0
                                         and prm["sstride"] < prm["w"]):
            return ACCEL_ERR_STRIDE
        dst_len = ((prm["h"] - 1) * prm["dstride"] + prm["w"]) * 4
        if prm["dst"] & 3 or not self._accel_range_ok(prm["dst"],
                                                      dst_len):
            return ACCEL_ERR_ADDR
        if prm["mode"] != 0:
            src_len = ((prm["h"] - 1) * prm["sstride"]
                       + prm["w"]) * 4
            if prm["src"] & 3 or not self._accel_range_ok(
                    prm["src"], src_len):
                return ACCEL_ERR_ADDR
        return ACCEL_ERR_NONE

    def _accel_execute(self, i, prm):
        """Run a validated job in exact RTL raster order, so
        overlapping input/output buffers behave identically."""
        mem = self.mem
        if i == 0:
            for r in range(prm["m"]):
                for c in range(prm["n"]):
                    acc = 0
                    for k in range(prm["k"]):
                        av = mem[prm["a"] + r * prm["k"] + k]
                        bv = mem[prm["b"] + k * prm["n"] + c]
                        acc += (av - 256 if av > 127 else av) \
                            * (bv - 256 if bv > 127 else bv)
                    v = acc >> prm["shift"]   # arithmetic, as VHDL
                    if prm["relu"] and v < 0:
                        v = 0
                    off = prm["c"] + (r * prm["n"] + c) * 4
                    mem[off:off + 4] = (v & 0xFFFFFFFF).to_bytes(
                        4, "little")
            return
        for y in range(prm["h"]):
            for x in range(prm["w"]):
                doff = prm["dst"] + (y * prm["dstride"] + x) * 4
                if prm["mode"] == 0:
                    px = prm["colour"]
                else:
                    soff = prm["src"] + (y * prm["sstride"] + x) * 4
                    px = int.from_bytes(mem[soff:soff + 4], "little")
                    if prm["mode"] == 2:
                        dst = int.from_bytes(mem[doff:doff + 4],
                                             "little")
                        a = prm["alpha"]
                        src_px, px = px, 0xFF000000
                        for ch in range(3):
                            v = (((src_px >> (ch * 8)) & 0xFF) * a
                                 + ((dst >> (ch * 8)) & 0xFF)
                                 * (255 - a)) >> 8
                            px |= v << (ch * 8)
                mem[doff:doff + 4] = (px & 0xFFFFFFFF).to_bytes(
                    4, "little")

    def _accel_finish(self, i, err):
        a = self.accel[i]
        a["done"] = True
        a["completed"] = (a["completed"] + 1) & MASK64
        if err:
            a["error"] = True
            a["err"] = err
            a["errors"] = (a["errors"] + 1) & MASK64

    def _accel_direct_params(self, i):
        r = self.accel[i]["regs"]
        if i == 0:
            cfg = r.get(INF_CFG, 0)
            return dict(a=r.get(INF_A, 0), b=r.get(INF_B, 0),
                        c=r.get(INF_C, 0), m=r.get(INF_M, 0),
                        k=r.get(INF_K, 0), n=r.get(INF_N, 0),
                        shift=cfg & 0xFF, relu=bool(cfg & 0x100))
        cfg = r.get(BLIT_CFG, 0)
        return dict(src=r.get(BLIT_SRC, 0), dst=r.get(BLIT_DST, 0),
                    sstride=r.get(BLIT_SSTRIDE, 0),
                    dstride=r.get(BLIT_DSTRIDE, 0),
                    w=r.get(BLIT_WIDTH, 0), h=r.get(BLIT_HEIGHT, 0),
                    mode=cfg & 3, alpha=(cfg >> 8) & 0xFF,
                    colour=r.get(BLIT_COLOUR, 0))

    def _accel_direct_start(self, i):
        prm = self._accel_direct_params(i)
        err = self._accel_validate(i, prm)
        if not err:
            self._accel_execute(i, prm)
        self._accel_finish(i, err)

    def _accel_ring_config_ok(self, i):
        a = self.accel[i]
        size = a["ring_size"]
        return (2 <= size <= ACCEL_RING_MAX
                and size & (size - 1) == 0
                and a["ring_base"] & (ACCEL_DESC_BYTES - 1) == 0
                and self._accel_range_ok(
                    a["ring_base"], size * ACCEL_DESC_BYTES))

    def _accel_drain_ring(self, i):
        """Consume descriptors head..tail (wrapping), snapshot
        each 64-byte descriptor before running it, write its
        completion word (w6) afterwards, advance head.  Invalid
        descriptors error-complete and the ring moves on."""
        a = self.accel[i]
        if not a["ctrl"] & ACCEL_CTRL_RING:
            return
        if a["ring_head"] == a["ring_tail"]:
            return
        if not self._accel_ring_config_ok(i):
            # Bad ring config at doorbell: error-complete the
            # submission as a whole, head/tail unchanged, no DMA.
            a["done"] = True
            a["error"] = True
            a["err"] = ACCEL_ERR_RING
            a["errors"] = (a["errors"] + 1) & MASK64
            return
        while a["ring_head"] != a["ring_tail"]:
            base = a["ring_base"] + a["ring_head"] * ACCEL_DESC_BYTES
            w = [int.from_bytes(self.mem[base + 8 * j:
                                         base + 8 * j + 8],
                                "little") for j in range(8)]
            seq = (w[0] >> 32) & 0xFFFFFFFF
            if w[0] & 0xFF != ACCEL_OP:
                err = ACCEL_ERR_OP
            elif i == 0:
                prm = dict(a=w[1] & 0xFFFFFFFF, b=w[2] & 0xFFFFFFFF,
                           c=w[3] & 0xFFFFFFFF, m=w[4] & 0xFFFF,
                           k=(w[4] >> 16) & 0xFFFF,
                           n=(w[4] >> 32) & 0xFFFF,
                           shift=(w[4] >> 48) & 0xFF,
                           relu=bool(w[4] >> 56 & 1))
                # Descriptor addrs are 64-bit fields; a nonzero
                # high half is out of range, not truncated.
                if w[1] >> 32 or w[2] >> 32 or w[3] >> 32:
                    err = ACCEL_ERR_ADDR
                else:
                    err = self._accel_validate(i, prm)
                    if not err:
                        self._accel_execute(i, prm)
            else:
                prm = dict(src=w[1] & 0xFFFFFFFF,
                           dst=w[2] & 0xFFFFFFFF,
                           sstride=w[3] & 0xFFFF,
                           dstride=(w[3] >> 16) & 0xFFFF,
                           w=(w[3] >> 32) & 0xFFFF,
                           h=(w[3] >> 48) & 0xFFFF,
                           mode=w[4] & 0xFF,
                           alpha=(w[4] >> 8) & 0xFF,
                           colour=(w[4] >> 32) & 0xFFFFFFFF)
                if w[1] >> 32 or w[2] >> 32:
                    err = ACCEL_ERR_ADDR
                else:
                    err = self._accel_validate(i, prm)
                    if not err:
                        self._accel_execute(i, prm)
            comp = 1 | (err << 8) | (seq << 32)
            self.mem[base + 48:base + 56] = comp.to_bytes(
                8, "little")
            a["ring_head"] = (a["ring_head"] + 1) % a["ring_size"]
            self._accel_finish(i, err)

    def _plic_source_level(self, src):
        if src == PLIC_SRC_UART:
            return self._uart_rx_ready()
        if src == PLIC_SRC_GPIO:
            return self._gpio_irq_status() != 0
        if src == PLIC_SRC_SD:
            return bool(self.sd_irq_enable and self.sd_done)
        if src == PLIC_SRC_PS2_KBD:
            return bool(self.ps2_irq_enable[0] and self.ps2_fifo[0])
        if src == PLIC_SRC_PS2_MOUSE:
            return bool(self.ps2_irq_enable[1] and self.ps2_fifo[1])
        if src == PLIC_SRC_DISPLAY:
            return bool(self.disp_ctrl & DISP_CTRL_IRQ and self.disp_vsync)
        if src == PLIC_SRC_ETH:
            return bool((self.eth_irq_enable & ETH_IRQ_RX
                         and self.eth_rx_ready)
                        or (self.eth_irq_enable & ETH_IRQ_TX
                            and self.eth_tx_done)
                        or (self.eth_irq_enable & ETH_IRQ_ERROR
                            and self.eth_error))
        if src in (PLIC_SRC_INFERENCE, PLIC_SRC_BLITTER):
            a = self.accel[src - PLIC_SRC_INFERENCE]
            return bool(a["ctrl"] & ACCEL_CTRL_IRQ
                        and (a["done"] or a["error"]))
        if src == PLIC_SRC_AUDIO:
            return bool((self.audio_irq_enable & AUDIO_IRQ_LOW
                         and self._audio_low())
                        or (self.audio_irq_enable & AUDIO_IRQ_DONE
                            and self.audio_done)
                        or (self.audio_irq_enable & AUDIO_IRQ_UNDERRUN
                            and self.audio_underrun)
                        or (self.audio_irq_enable & AUDIO_IRQ_ERROR
                            and self.audio_error))
        return False

    def _plic_pending_bits(self):
        bits = 0
        for src in range(1, 32):
            if self.plic_claimed_by[src] is None \
                    and self._plic_source_level(src):
                bits |= 1 << src
        return bits

    def _plic_claim_candidate(self, ctx):
        """Source a claim by ctx would return now (0 = none): highest
        priority above threshold among pending+enabled, ties to the
        lowest ID.  Priority 0 never interrupts."""
        best, best_pri = 0, self.plic_threshold[ctx]
        pending = self._plic_pending_bits()
        for src in range(1, 32):
            if not (pending >> src) & 1:
                continue
            if not (self.plic_enable[ctx] >> src) & 1:
                continue
            if self.plic_priority[src] > best_pri:
                best, best_pri = src, self.plic_priority[src]
        return best

    def _plic_claim(self, ctx):
        src = self._plic_claim_candidate(ctx)
        if src:
            self.plic_claimed_by[src] = ctx
        return src

    def _plic_complete(self, ctx, src):
        # Completing a source this context does not hold is ignored
        # (no fault), as in the PLIC specification.
        if 1 <= src < 32 and self.plic_claimed_by[src] == ctx:
            self.plic_claimed_by[src] = None

    # -- Stage 6b SD-over-SPI (DECISIONS #19) --------------------------
    def _sd_status(self):
        st = 0
        if self.sd_done:
            st |= SD_ST_DONE
        if self.sd_error:
            st |= SD_ST_ERROR
        if self.sd_ready:
            st |= SD_ST_READY | SD_ST_CCS
        st |= (self.sd_err & 0xFF) << 8
        st |= (self.sd_r1 & 0xFF) << 16
        st |= (self.sd_last_cmd & 0xFF) << 24
        return st

    def _sd_command(self, cmd):
        """Execute a CONTROL command functionally (the RTL runs the
        real SPI sequence asynchronously against the testbench card
        model and lands in the same DONE/ERROR state).  A command
        store while BUSY is ignored in RTL; the model is never busy,
        so software must wait for DONE before the next command --
        exactly what the randomised SoC programs do (WFI settle)."""
        if cmd == SD_CMD_NOP:
            return
        self.sd_last_cmd = cmd
        self.sd_done = False
        self.sd_error = False
        self.sd_err = SD_ERR_NONE
        self.sd_r1 = 0xFF
        if cmd == SD_CMD_INIT:
            self.sd_ready = False
            if not self.sd_present:
                self.sd_error, self.sd_err = True, SD_ERR_TIMEOUT
            else:
                self.sd_ready = True
                self.sd_r1 = 0
        elif cmd in (SD_CMD_READ, SD_CMD_WRITE):
            if not self.sd_ready:
                self.sd_error, self.sd_err = True, SD_ERR_NOT_INIT
            elif self.sd_lba >= self.sd_blocks:
                # Card answers R1 with the address-error bit (0x20).
                self.sd_error, self.sd_err = True, SD_ERR_BAD_LBA
                self.sd_r1 = 0x20
            elif cmd == SD_CMD_READ:
                base = self.sd_lba * SD_BLOCK_SIZE
                self.sd_buf[:] = self.sd_card[base:base + SD_BLOCK_SIZE]
                self.sd_r1 = 0
            else:
                base = self.sd_lba * SD_BLOCK_SIZE
                self.sd_card[base:base + SD_BLOCK_SIZE] = self.sd_buf
                self.sd_r1 = 0
        else:
            self.sd_error, self.sd_err = True, SD_ERR_BAD_CMD
        self.sd_done = True

    def _soc_read(self, pa):
        """Full 64-bit register value for a readable MMIO address.
        Side effects (UART RX consume, PLIC claim) happen here, i.e.
        exactly when the load commits in the model / RTL."""
        if pa == UART_DATA:
            return self._uart_rx_pop()
        if pa == UART_STATUS:
            return self._uart_status()
        if BOOTROM_BASE <= pa < BOOTROM_BASE + BOOTROM_SIZE:
            off = pa - BOOTROM_BASE
            out = bytearray(8)
            for i in range(8):
                o = off + i
                if 0x48 <= o < 0x50:      # RAM size, config-spliced
                    out[i] = (self.mem_size >> (8 * (o - 0x48))) & 0xFF
                elif o < BOOTROM_IMAGE_SIZE:
                    out[i] = BOOTROM_IMAGE[o]
            return int.from_bytes(out, "little")
        if pa == DDR_STATUS:
            return DDR_STATUS_VALUE
        if pa == DDR_SIZE:
            return self.mem_size
        if pa == DDR_RAM_BASE:
            return RAM_BASE
        if pa == DISP_CTRL:
            return self.disp_ctrl
        if pa == DISP_STATUS:
            return self._disp_status()
        if pa == DISP_FB_BASE:
            return self.disp_fb_base
        if pa == DISP_WIDTH:
            return self.disp_width
        if pa == DISP_HEIGHT:
            return self.disp_height
        if pa == DISP_STRIDE:
            return self.disp_stride
        if pa == DISP_FORMAT:
            return self.disp_format
        if pa == DISP_PERIOD:
            return self.disp_period
        if pa == DISP_FRAME_COUNT:
            return self.disp_frame_count
        if pa == DISP_FRAME_HASH:
            return self.disp_frame_hash
        if pa == DISP_CAPS:
            return DISP_CAPS_VALUE
        if pa == ETH_CTRL:
            return self.eth_ctrl
        if pa == ETH_STATUS:
            return self._eth_status()
        if pa == ETH_IRQ_ENABLE:
            return self.eth_irq_enable
        if pa == ETH_MAC_LO:
            return int.from_bytes(self.eth_mac[:4], "little")
        if pa == ETH_MAC_HI:
            return int.from_bytes(self.eth_mac[4:], "little")
        if pa == ETH_TX_LEN:
            return self.eth_tx_len
        if pa == ETH_RX_LEN:
            return self.eth_rx_len
        if pa == ETH_LINK:
            return ETH_LINK_VALUE if self.eth_link_up else 0
        if pa == ETH_CAPS:
            return ETH_CAPS_VALUE
        if pa == ETH_TX_FRAMES:
            return self.eth_tx_frames
        if pa == ETH_RX_FRAMES:
            return self.eth_rx_frames
        if pa == ETH_TX_ERRORS:
            return self.eth_tx_errors
        if pa == ETH_RX_ERRORS:
            return self.eth_rx_errors
        if pa == ETH_RX_FILTERED:
            return self.eth_rx_filtered
        if pa == ETH_RX_OVERFLOW:
            return self.eth_rx_overflow
        if ETH_TX_BUF <= pa < ETH_TX_BUF + ETH_BUF_SIZE:
            off = pa - ETH_TX_BUF
            return int.from_bytes(
                bytes(self.eth_tx_buf[off:off + 8]).ljust(8, b"\0"),
                "little")
        if ETH_RX_BUF <= pa < ETH_RX_BUF + ETH_BUF_SIZE:
            off = pa - ETH_RX_BUF
            return int.from_bytes(
                bytes(self.eth_rx_buf[off:off + 8]).ljust(8, b"\0"),
                "little")
        if pa == AUDIO_CTRL:
            return AUDIO_CTRL_ENABLE if self.audio_running else 0
        if pa == AUDIO_STATUS:
            return self._audio_status()
        if pa == AUDIO_IRQ_ENABLE:
            return self.audio_irq_enable
        if pa == AUDIO_RATE:
            return self.audio_rate
        if pa == AUDIO_FORMAT:
            return self.audio_format
        if pa == AUDIO_TOTAL:
            return self.audio_total
        if pa == AUDIO_LEVEL:
            return self.audio_level
        if pa == AUDIO_WATERMARK:
            return self.audio_watermark
        if pa == AUDIO_CAPS:
            return AUDIO_CAPS_VALUE
        if pa == AUDIO_PLAYED:
            return self.audio_played
        if pa == AUDIO_UNDERRUNS:
            return self.audio_underruns
        if pa == AUDIO_ERRORS:
            return self.audio_errors
        if pa == AUDIO_HEAD:
            return self.audio_head
        if pa == AUDIO_TAIL:
            return self.audio_tail
        if AUDIO_BUF <= pa < AUDIO_BUF + AUDIO_BUF_SIZE:
            off = pa - AUDIO_BUF
            return int.from_bytes(
                bytes(self.audio_buf[off:off + 8]).ljust(8, b"\0"),
                "little")
        for i, base in enumerate(ACCEL_BASES):
            off = pa - base
            if off == ACCEL_CTRL:
                return self.accel[i]["ctrl"] & ~ACCEL_CTRL_START
            if off == ACCEL_STATUS:
                return self._accel_status(i)
            if off == ACCEL_CAPS:
                return ACCEL_CAPS_VALUE
            if off == ACCEL_RING_BASE:
                return self.accel[i]["ring_base"]
            if off == ACCEL_RING_SIZE:
                return self.accel[i]["ring_size"]
            if off == ACCEL_RING_HEAD:
                return self.accel[i]["ring_head"]
            if off == ACCEL_RING_TAIL:
                return self.accel[i]["ring_tail"]
            if off == ACCEL_COMPLETED:
                return self.accel[i]["completed"]
            if off == ACCEL_ERRORS:
                return self.accel[i]["errors"]
            if off in self.accel[i]["regs"]:
                return self.accel[i]["regs"][off]
            if base <= pa < base + 0x1000 and off in (
                    INF_A, INF_B, INF_C, INF_M, INF_K, INF_N, INF_CFG,
                    BLIT_SRC, BLIT_DST, BLIT_SSTRIDE, BLIT_DSTRIDE,
                    BLIT_WIDTH, BLIT_HEIGHT, BLIT_CFG, BLIT_COLOUR):
                return 0        # device register, reset value
        if pa == MTIME:
            return self.mtime
        if pa == MTIME_FREQ:
            return MTIME_FREQ_HZ
        if pa in MSIP:
            return self.msip[MSIP.index(pa)]
        if pa in MTIMECMP:
            return self.soc_mtimecmp[MTIMECMP.index(pa)]
        if pa == GPIO_OUT:
            return self.gpio_out
        if pa == GPIO_OE:
            return self.gpio_oe
        if pa == GPIO_IN:
            return self._gpio_pins()
        if pa == GPIO_IRQ_MASK:
            return self.gpio_irq_mask
        if pa == GPIO_IRQ_STATUS:
            return self._gpio_irq_status()
        if pa in PLIC_PRIORITY:
            return self.plic_priority[PLIC_PRIORITY.index(pa)]
        if pa == PLIC_PENDING:
            return self._plic_pending_bits()
        if pa in PLIC_ENABLE:
            return self.plic_enable[PLIC_ENABLE.index(pa)]
        if pa in PLIC_THRESHOLD:
            return self.plic_threshold[PLIC_THRESHOLD.index(pa)]
        if pa in PLIC_CLAIM:
            return self._plic_claim(PLIC_CLAIM.index(pa))
        if pa == SD_STATUS:
            return self._sd_status()
        if pa == SD_LBA:
            return self.sd_lba
        if pa == SD_IRQ_ENABLE:
            return self.sd_irq_enable
        if pa == SD_CAPACITY:
            return self.sd_blocks if self.sd_ready else 0
        if pa == SD_CLK_DIV:
            return self.sd_clk_div
        if SD_BUFFER <= pa < SD_BUFFER + SD_BLOCK_SIZE:
            off = pa - SD_BUFFER
            return int.from_bytes(
                bytes(self.sd_buf[off:off + 8]).ljust(8, b"\0"),
                "little")
        for i, port in enumerate(PS2_PORTS):
            if pa == port["data"]:
                return self.ps2_fifo[i].pop(0) if self.ps2_fifo[i] else 0
            if pa == port["status"]:
                return self._ps2_status(i)
            if pa == port["count"]:
                return len(self.ps2_fifo[i])
            if pa == port["irq_enable"]:
                return self.ps2_irq_enable[i]
            if pa == port["control"]:
                return self.ps2_enable[i]
        raise AssertionError(f"_soc_read undecodable {pa:#x}")

    def _soc_write(self, pa, size, value):
        """Store of `size` bytes to a writable MMIO register: the low
        bytes merge into the register (then mask to its width), so a
        byte store updates one byte.  UART data (low byte is TX) and
        GPIO set/clear (stored bits act) are the exceptions."""
        mask = (1 << (8 * size)) - 1
        value &= mask

        def merge(old):
            return (old & ~mask) | value

        if pa == UART_DATA:
            self.uart_out.append(value & 0xFF)
        elif pa == MTIME:
            self.mtime = merge(self.mtime) & MASK64
        elif pa in MSIP:
            h = MSIP.index(pa)
            self.msip[h] = merge(self.msip[h]) & 1
        elif pa in MTIMECMP:
            h = MTIMECMP.index(pa)
            self.soc_mtimecmp[h] = merge(self.soc_mtimecmp[h]) & MASK64
        elif pa == GPIO_OUT:
            self.gpio_out = merge(self.gpio_out) & 0xFFFFFFFF
        elif pa == GPIO_OE:
            self.gpio_oe = merge(self.gpio_oe) & 0xFFFFFFFF
        elif pa == GPIO_IRQ_MASK:
            self.gpio_irq_mask = merge(self.gpio_irq_mask) & 0xFFFFFFFF
        elif pa == GPIO_OUT_SET:
            self.gpio_out = (self.gpio_out | value) & 0xFFFFFFFF
        elif pa == GPIO_OUT_CLEAR:
            self.gpio_out = self.gpio_out & ~value & 0xFFFFFFFF
        elif pa in PLIC_PRIORITY:
            i = PLIC_PRIORITY.index(pa)
            self.plic_priority[i] = merge(self.plic_priority[i]) & 0x7
        elif pa in PLIC_ENABLE:
            c = PLIC_ENABLE.index(pa)
            self.plic_enable[c] = merge(self.plic_enable[c]) \
                & 0xFFFFFFFE
        elif pa in PLIC_THRESHOLD:
            c = PLIC_THRESHOLD.index(pa)
            self.plic_threshold[c] = merge(self.plic_threshold[c]) & 0x7
        elif pa in PLIC_CLAIM:
            self._plic_complete(PLIC_CLAIM.index(pa), value & 0xFFFFFFFF)
        elif pa == SD_CONTROL:
            self._sd_command(value & 0xFF)
        elif pa == SD_STATUS:
            # Write-1-to-clear DONE/ERROR; other bits are read-only.
            # Clearing ERROR also clears the error code (R1 stays).
            if value & SD_ST_DONE:
                self.sd_done = False
            if value & SD_ST_ERROR:
                self.sd_error = False
                self.sd_err = SD_ERR_NONE
        elif pa == SD_LBA:
            self.sd_lba = merge(self.sd_lba) & 0xFFFFFFFF
        elif pa == SD_IRQ_ENABLE:
            self.sd_irq_enable = merge(self.sd_irq_enable) & 1
        elif pa == SD_CLK_DIV:
            self.sd_clk_div = merge(self.sd_clk_div) & 0xFFFFFFFF
        elif SD_BUFFER <= pa < SD_BUFFER + SD_BLOCK_SIZE:
            off = pa - SD_BUFFER
            self.sd_buf[off:off + size] = value.to_bytes(size, "little")
        elif any(pa in port.values() for port in PS2_PORTS):
            for i, port in enumerate(PS2_PORTS):
                if pa == port["data"]:
                    self.ps2_out[i].append(value & 0xFF)
                elif pa == port["status"]:
                    if value & PS2_ST_OVERFLOW:
                        self.ps2_overflow[i] = False
                elif pa == port["irq_enable"]:
                    self.ps2_irq_enable[i] = merge(
                        self.ps2_irq_enable[i]) & 1
                elif pa == port["control"]:
                    self.ps2_enable[i] = value & 1
                    if (value & 2) or not self.ps2_enable[i]:
                        self.ps2_fifo[i] = []
                        self.ps2_overflow[i] = False
        elif pa == ETH_CTRL:
            self.eth_ctrl = merge(self.eth_ctrl) & 0x3
            if not self.eth_ctrl & ETH_CTRL_ENABLE:
                self.eth_rx_ready = False
                self.eth_rx_len = 0
        elif pa == ETH_STATUS:
            if value & ETH_ST_TX_DONE:
                self.eth_tx_done = False
            if value & ETH_ST_ERROR:
                self.eth_error = False
        elif pa == ETH_IRQ_ENABLE:
            self.eth_irq_enable = merge(self.eth_irq_enable) & 0x7
        elif pa == ETH_MAC_LO:
            v = merge(int.from_bytes(self.eth_mac[:4], "little"))
            self.eth_mac[:4] = (v & 0xFFFFFFFF).to_bytes(4, "little")
        elif pa == ETH_MAC_HI:
            v = merge(int.from_bytes(self.eth_mac[4:], "little"))
            self.eth_mac[4:] = (v & 0xFFFF).to_bytes(2, "little")
        elif pa == ETH_TX_LEN:
            self.eth_tx_len = merge(self.eth_tx_len) & 0xFFFFFFFF
        elif pa == ETH_TX_GO:
            if value & 1:
                self._eth_tx_go()
        elif pa == ETH_RX_ACK:
            if value & 1:
                self.eth_rx_ready = False
                self.eth_rx_len = 0
        elif ETH_TX_BUF <= pa < ETH_TX_BUF + ETH_BUF_SIZE:
            off = pa - ETH_TX_BUF
            self.eth_tx_buf[off:off + size] = value.to_bytes(size, "little")
        elif pa == AUDIO_CTRL:
            if value & AUDIO_CTRL_FLUSH:
                self._audio_flush()
            if value & AUDIO_CTRL_ENABLE:
                if not self.audio_running:
                    self._audio_start()
            else:
                self.audio_running = False
        elif pa == AUDIO_STATUS:
            if value & AUDIO_ST_DONE:
                self.audio_done = False
            if value & AUDIO_ST_UNDERRUN:
                self.audio_underrun = False
            if value & AUDIO_ST_ERROR:
                self.audio_error = False
        elif pa == AUDIO_IRQ_ENABLE:
            self.audio_irq_enable = merge(self.audio_irq_enable) & 0xF
        elif pa in (AUDIO_RATE, AUDIO_FORMAT, AUDIO_TOTAL,
                    AUDIO_WATERMARK):
            if self.audio_running:
                # Latched at start; mid-stream config is an error.
                self._audio_error_event()
            elif pa == AUDIO_RATE:
                self.audio_rate = merge(self.audio_rate) & 0xFFFFFFFF
            elif pa == AUDIO_FORMAT:
                new = merge(self.audio_format) & 0xFFFFFFFF
                if new != self.audio_format:
                    self.audio_format = new
                    self._audio_flush()
            elif pa == AUDIO_TOTAL:
                self.audio_total = merge(self.audio_total) & 0xFFFFFFFF
            else:
                self.audio_watermark = merge(
                    self.audio_watermark) & 0xFFFFFFFF
        elif pa == AUDIO_COMMIT:
            self._audio_commit(value & 0xFFFFFFFF)
        elif AUDIO_BUF <= pa < AUDIO_BUF + AUDIO_BUF_SIZE:
            off = pa - AUDIO_BUF
            self.audio_buf[off:off + size] = value.to_bytes(size, "little")
        elif any(base <= pa < base + 0x1000
                 for base in ACCEL_BASES):
            i = 0 if pa < BLIT_BASE else 1
            a = self.accel[i]
            off = pa - ACCEL_BASES[i]
            if off == ACCEL_CTRL:
                old = a["ctrl"]
                new = merge(old) & (ACCEL_CTRL_IRQ | ACCEL_CTRL_RING)
                a["ctrl"] = new
                if old & ACCEL_CTRL_RING \
                        and not new & ACCEL_CTRL_RING:
                    a["ring_head"] = a["ring_tail"] = 0
                if value & ACCEL_CTRL_START:
                    self._accel_direct_start(i)
                # Ring-enable rising kicks queued descriptors even
                # when the same write also started a direct job
                # (RTL: kick latched, drains after the direct job).
                if new & ACCEL_CTRL_RING \
                        and not old & ACCEL_CTRL_RING:
                    self._accel_drain_ring(i)
            elif off == ACCEL_STATUS:
                if value & ACCEL_ST_DONE:
                    a["done"] = False
                if value & ACCEL_ST_ERROR:
                    a["error"] = False
                    a["err"] = ACCEL_ERR_NONE
            elif off == ACCEL_RING_BASE:
                a["ring_base"] = merge(a["ring_base"]) & MASK64
            elif off == ACCEL_RING_SIZE:
                a["ring_size"] = merge(a["ring_size"]) & 0xFFFFFFFF
            elif off == ACCEL_RING_TAIL:
                tail = merge(a["ring_tail"]) & 0xFFFFFFFF
                if a["ring_size"] and tail >= a["ring_size"]:
                    a["done"] = True
                    a["error"] = True
                    a["err"] = ACCEL_ERR_RING
                    a["errors"] = (a["errors"] + 1) & MASK64
                else:
                    a["ring_tail"] = tail
                    self._accel_drain_ring(i)
            else:
                # Device register: width-masked merge (addrs/colour
                # 32-bit, dims/strides 16-bit, cfg as stored).
                width = 0xFFFFFFFF
                if off in (INF_M, INF_K, INF_N, BLIT_SSTRIDE,
                           BLIT_DSTRIDE, BLIT_WIDTH, BLIT_HEIGHT):
                    width = 0xFFFF
                a["regs"][off] = merge(a["regs"].get(off, 0)) & width
        elif pa == DISP_CTRL:
            old = self.disp_ctrl
            self.disp_ctrl = merge(old) & 0x3
            if self.disp_ctrl & DISP_CTRL_ENABLE \
                    and not old & DISP_CTRL_ENABLE:
                self._disp_latch()
            elif not self.disp_ctrl & DISP_CTRL_ENABLE:
                self.disp_active = False
        elif pa == DISP_STATUS:
            if value & DISP_ST_VSYNC:
                self.disp_vsync = False
            if value & DISP_ST_ERROR:
                self.disp_error = False
        elif pa == DISP_FB_BASE:
            self.disp_fb_base = merge(self.disp_fb_base) & MASK64
        elif pa == DISP_WIDTH:
            self.disp_width = merge(self.disp_width) & 0xFFFFFFFF
        elif pa == DISP_HEIGHT:
            self.disp_height = merge(self.disp_height) & 0xFFFFFFFF
        elif pa == DISP_STRIDE:
            self.disp_stride = merge(self.disp_stride) & 0xFFFFFFFF
        elif pa == DISP_FORMAT:
            self.disp_format = merge(self.disp_format) & 0xFFFFFFFF
        elif pa == DISP_PERIOD:
            self.disp_period = merge(self.disp_period) & 0xFFFFFFFF
        else:
            raise AssertionError(f"_soc_write undecodable {pa:#x}")

    # -- PMP ---------------------------------------------------------------
    def _pmp_region(self, addr):
        """Index of the first region matching addr, or None."""
        cfg = self.csrs["pmpcfg0"]
        for i in range(8):
            byte = (cfg >> (8 * i)) & 0xFF
            mode = (byte >> 3) & 0x3
            if mode == 0:
                continue                    # OFF
            pmpaddr = self.csrs[f"pmpaddr{i}"]
            if mode == 1:                   # TOR
                lo = (self.csrs[f"pmpaddr{i - 1}"] << 2) if i else 0
                hi = pmpaddr << 2
                if lo <= addr < hi:
                    return i
            elif mode == 3:                 # NAPOT (standard encoding)
                trailing = 0
                a = pmpaddr
                while a & 1:
                    trailing += 1
                    a >>= 1
                size = 1 << (trailing + 3)
                base = (pmpaddr >> (trailing + 1)) << (trailing + 3)
                if base <= addr < base + size:
                    return i
            # mode 2 is reserved in Stage 1: treated as no match.
        return None

    def _pmp_denied(self, addr, perm_bit, mode):
        """True if PMP denies one byte at physical addr for perm_bit
        (0=R, 1=W, 2=X) in the given mode ("S"/"U").  First matching
        region decides; U is always checked, in S only a locked
        region can deny; no match faults in U and passes in S."""
        i = self._pmp_region(addr)
        if i is None:
            return mode == "U"
        byte = (self.csrs["pmpcfg0"] >> (8 * i)) & 0xFF
        if mode == "S" and not (byte & 0x80):
            return False                # unlocked: S always allowed
        return not (byte >> perm_bit) & 1

    def _pmp_check(self, addr, size, kind, epc, tval=None):
        """PMP over every byte of a physical access.  tval defaults to
        addr; with paging the faulting virtual address is reported."""
        perm_bit = {"fetch": 2, "load": 0, "store": 1}[kind]  # X, R, W
        cause = {"fetch": CAUSE["FETCH_ACCESS"],
                 "load": CAUSE["LOAD_ACCESS"],
                 "store": CAUSE["STORE_ACCESS"]}[kind]
        for a in range(addr, addr + size):
            if self._pmp_denied(a, perm_bit, self.mode):
                raise Trap(cause, epc, addr if tval is None else tval)

    # -- paging / TLB (Stage 5, DECISIONS #16) -------------------------
    def _paging_on(self):
        return bool(self.csrs["ptbr"] & PTBR_MODE)

    def _tlb_flush(self):
        self.itlb = [None] * TLB_N
        self.dtlb = [None] * TLB_N
        self._itlb_rr = 0
        self._dtlb_rr = 0

    def _page_fault(self, kind, epc, va):
        cause = {"fetch": CAUSE["FETCH_PAGE_FAULT"],
                 "load": CAUSE["LOAD_PAGE_FAULT"],
                 "store": CAUSE["STORE_PAGE_FAULT"],
                 "cache": CAUSE["STORE_PAGE_FAULT"]}[kind]
        raise Trap(cause, epc, va)

    def _pte_perm_ok(self, flags, kind):
        """Permission + A/D check of a leaf PTE's low byte for kind
        in the current mode.  Fetch: X (or R under MXR), U pages are
        U-mode only.  Load: R (or X under MXR).  Store: W.  CACHE:
        R or W (or X under MXR), A required, D not.  U pages need
        U mode, or S with SUM for load/store/cache.  A clear always
        faults; D clear faults a store (fault-to-OS, DECISIONS #7)."""
        status = self.csrs["sstatus"]
        mxr = bool(status & SSTATUS["MXR"])
        if kind == "fetch":
            if not (flags & PTE["X"] or (mxr and flags & PTE["R"])):
                return False
            if flags & PTE["U"]:
                if self.mode != "U":
                    return False
            elif self.mode != "S":
                return False
        else:
            if kind == "load":
                if not (flags & PTE["R"] or (mxr and flags & PTE["X"])):
                    return False
            elif kind == "store":
                if not flags & PTE["W"]:
                    return False
            else:                       # cache maintenance
                if not (flags & (PTE["R"] | PTE["W"])
                        or (mxr and flags & PTE["X"])):
                    return False
            if flags & PTE["U"]:
                if self.mode == "S" and not (status & SSTATUS["SUM"]):
                    return False
            elif self.mode != "S":
                return False
        if not flags & PTE["A"]:
            return False
        if kind == "store" and not flags & PTE["D"]:
            return False
        return True

    def _translate(self, va, kind, epc):
        """Virtual -> physical for kind fetch/load/store/cache.
        Paging off is the identity in both modes (supervisor bypass
        retained from f00 as "paging off until enabled").  With
        paging on, S and U both translate.  A TLB hit is checked
        against the current mode/SUM/MXR; a miss walks the 3-level
        table in physical memory (PMP-checked as an S load; a
        denied/out-of-RAM page-table read is a page fault for the
        original access).  Only a successful translation installs a
        TLB entry, so an OS that fixes a PTE after a permission or
        A/D fault can retry without SFENCE.VMA; changing a PTE that
        is already cached needs SFENCE.VMA, as does a ptbr switch
        reusing an ASID (ptbr writes do not flush)."""
        va &= MASK64
        if not self._paging_on():
            return va
        # Canonical 39-bit VA: bits [63:39] must replicate bit 38.
        if (va >> 39) != (MASK64 >> 39 if va >> 38 & 1 else 0):
            self._page_fault(kind, epc, va)
        asid = (self.csrs["ptbr"] >> 44) & 0xFFFF
        tlb = self.itlb if kind == "fetch" else self.dtlb
        for ent in tlb:
            if ent is None:
                continue
            shift = 12 + 9 * ent["level"]
            if (va >> shift) != (ent["vpn"] >> (9 * ent["level"])):
                continue
            if not ent["flags"] & PTE["G"] and ent["asid"] != asid:
                continue
            if not self._pte_perm_ok(ent["flags"], kind):
                self._page_fault(kind, epc, va)
            return (ent["ppn"] << 12) | (va & ((1 << shift) - 1))
        # Walk: L2 (1 GiB) -> L1 (2 MiB) -> L0 (4 KiB).
        ppn = self.csrs["ptbr"] & ((1 << 44) - 1)
        for level in (2, 1, 0):
            if ppn >> 28:
                # Table/leaf physical address beyond the 40-bit PA
                # space (PPN fields are 44 bits wide; high bits
                # must be zero in this implementation).
                self._page_fault(kind, epc, va)
            idx = (va >> (12 + 9 * level)) & 0x1FF
            pte_pa = (ppn << 12) + idx * 8
            if pte_pa + 8 > self.mem_size or \
                    self._pmp_denied(pte_pa, 0, "S"):
                self._page_fault(kind, epc, va)
            pte = int.from_bytes(self.mem[pte_pa:pte_pa + 8], "little")
            flags = pte & 0xFF
            if not flags & PTE["V"] or pte & 0x300:
                self._page_fault(kind, epc, va)   # invalid / reserved
            if flags & PTE["W"] and not flags & PTE["R"]:
                self._page_fault(kind, epc, va)   # reserved encoding
            ppn = (pte >> 10) & ((1 << 44) - 1)
            if not flags & (PTE["R"] | PTE["W"] | PTE["X"]):
                if level == 0:
                    self._page_fault(kind, epc, va)  # pointer at L0
                continue                            # pointer PTE
            # Leaf (superpage at level 2/1): low PPN bits must be 0.
            if ppn & ((1 << (9 * level)) - 1):
                self._page_fault(kind, epc, va)
            if ppn >> 28:
                self._page_fault(kind, epc, va)
            if not self._pte_perm_ok(flags, kind):
                self._page_fault(kind, epc, va)
            ent = {"vpn": va >> 12, "level": level, "asid": asid,
                   "ppn": ppn, "flags": flags}
            if kind == "fetch":
                self.itlb[self._itlb_rr] = ent
                self._itlb_rr = (self._itlb_rr + 1) % TLB_N
            else:
                self.dtlb[self._dtlb_rr] = ent
                self._dtlb_rr = (self._dtlb_rr + 1) % TLB_N
            shift = 12 + 9 * level
            return (ppn << 12) | (va & ((1 << shift) - 1))
        self._page_fault(kind, epc, va)             # unreachable

    # -- memory ------------------------------------------------------------
    def load_program(self, words, base=0):
        for i, w in enumerate(words):
            self.mem[base + 4 * i: base + 4 * i + 4] = (w & 0xFFFFFFFF).to_bytes(4, "little")
        self.pc = base

    def _check(self, addr, size, kind, epc):
        """Alignment, then translation, then PMP on the physical
        address, then bus decode.  Returns the physical address.
        Fault stval is the virtual address throughout."""
        if addr % size:
            cause = {"load": CAUSE["MISALIGNED_LOAD"],
                     "store": CAUSE["MISALIGNED_STORE"],
                     "fetch": CAUSE["MISALIGNED_FETCH"]}[kind]
            raise Trap(cause, epc, addr)
        pa = self._translate(addr, kind, epc)
        self._pmp_check(pa, size, kind, epc, tval=addr)
        if kind in ("load", "store"):
            reg = soc_register(pa)
            if reg is not None:
                _, readable, writable = reg
                # No vector MMIO (DECISIONS #15): VLD/VST to any SoC
                # register access-faults like any other MMIO.
                if size > 8 or (kind == "load" and not readable) \
                        or (kind == "store" and not writable):
                    cause = (CAUSE["LOAD_ACCESS"] if kind == "load"
                             else CAUSE["STORE_ACCESS"])
                    raise Trap(cause, epc, addr)
                return pa
        if kind == "fetch" and BOOTROM_BASE <= pa \
                and pa + size <= BOOTROM_BASE + BOOTROM_SIZE:
            return pa
        if pa < 0 or pa + size > self.mem_size:
            # Includes undefined MMIO offsets and fetch from MMIO
            # (fetch from the boot-ROM window is allowed, #26).
            cause = {"load": CAUSE["LOAD_ACCESS"],
                     "store": CAUSE["STORE_ACCESS"],
                     "fetch": CAUSE["FETCH_ACCESS"]}[kind]
            raise Trap(cause, epc, addr)
        return pa

    def read_mem(self, addr, size, epc=0):
        pa = self._check(addr, size, "load", epc)
        if soc_register(pa) is not None:
            # Low `size` bytes of the register (claim/UART side
            # effects inside _soc_read).
            return self._soc_read(pa) & ((1 << (8 * size)) - 1)
        return int.from_bytes(self.mem[pa:pa + size], "little")

    def _drop_reservation(self, pa):
        """A committed store to the reserved physical line loses
        the reservation (DECISIONS #21) -- same-hart stores too,
        so LR; store same line; SC fails deterministically."""
        if self.reservation is not None \
                and pa & ~(CACHE_LINE - 1) == self.reservation:
            self.reservation = None

    def write_mem(self, addr, size, value, epc=0):
        pa = self._check(addr, size, "store", epc)
        if soc_register(pa) is not None:
            self._soc_write(pa, size, value)
            return
        self.mem[pa:pa + size] = (value & ((1 << (8 * size)) - 1)).to_bytes(size, "little")
        self._drop_reservation(pa)

    def _wr(self, rd, value, pc):
        value &= MASK64
        if rd != 0:
            self.regs[rd] = value
        self.trace.append((pc, rd, value if rd else 0))

    def _wr_fp(self, vd, low64, pc):
        # Scalar FP write: low 64 bits as given (f32 NaN-boxed by
        # the caller), upper 64 bits zeroed (DECISIONS #14).
        low64 &= MASK64
        self.vregs[vd] = low64
        self.trace.append((pc, 32 + vd, low64))

    def _fp_dirty(self, flags=0):
        if flags:
            self.csrs["fcsr"] |= flags & 0x1F
        # Any committed FP instruction marks FS Dirty (3).
        self.csrs["sstatus"] = (self.csrs["sstatus"] | SSTATUS["FS"]) \
            & SSTATUS_MASK

    def _wr_vec(self, vd, value128, pc):
        value128 &= MASK128
        self.vregs[vd] = value128
        self.trace.append((pc, 32 + vd, value128))

    def _wr_mask(self, kd, value, pc):
        value &= 0xFFFF
        if kd != 0:                   # k0 hardwired all-ones
            self.kregs[kd] = value
            self.trace.append((pc, 64 + kd, value))
        else:
            self.trace.append((pc, 64, 0))

    def _vec_dirty(self, flags=0, fp=False):
        if flags:
            self.csrs["fcsr"] |= flags & 0x1F
        # Any committed vector instruction marks VS Dirty; a vector
        # FP-arithmetic instruction also marks FS Dirty (it touches
        # fcsr), DECISIONS #15.
        bits = SSTATUS["VS"] | (SSTATUS["FS"] if fp else 0)
        self.csrs["sstatus"] = (self.csrs["sstatus"] | bits) \
            & SSTATUS_MASK

    # -- interrupts ----------------------------------------------------------
    def _hw_pending_bits(self):
        bits = 0
        for item in self.pending_interrupts:
            if isinstance(item, int):
                if item in IRQ.values():
                    bits |= 1 << item
            else:
                n = _IRQ_ALIASES.get(str(item).upper())
                if n is not None:
                    bits |= 1 << n
        if self.csrs["time"] >= self.csrs["stimecmp"]:
            bits |= 1 << IRQ["ST"]
        # Stage 6a SoC pins for hart 0 (DECISIONS #17): msip[0] is the
        # software/IPI line, mtime >= mtimecmp[0] the timer line, and
        # the PLIC context-0 claim candidate the external line.  The
        # CSR stimecmp/sip-SS paths above remain as before (ORed).
        if self.msip[0]:
            bits |= 1 << IRQ["SS"]
        if self.mtime >= self.soc_mtimecmp[0]:
            bits |= 1 << IRQ["ST"]
        if self._plic_claim_candidate(0):
            bits |= 1 << IRQ["SE"]
        return bits

    def _sip_read(self):
        # Stored sip holds only the software-writable SS bit; hardware
        # pending (timer/external/injected) is ORed in on read.
        return (self.csrs["sip"] & (1 << IRQ["SS"])) | self._hw_pending_bits()

    def _wfi_fast_forward(self):
        """WFI idle: advance time to the next enabled pending
        interrupt (timer compare or display vsync via PLIC), as the
        RTL idles cycles until sie & sip.  No event in reach (or
        sie=0) is a NOP, matching the old model behaviour; the
        advance is capped so a far compare cannot hang the model.
        mtime/time/cycle/display advance; instret does not (the WFI
        itself retires once, ticked by the caller)."""
        sie = self.csrs["sie"] & IRQ_MASK
        if not sie or sie & self._sip_read():
            return
        deltas = []
        if sie & (1 << IRQ["ST"]):
            for cmp_v, now in ((self.soc_mtimecmp[0], self.mtime),
                               (self.csrs["stimecmp"], self.csrs["time"])):
                if cmp_v > now:
                    deltas.append(cmp_v - now)
        if sie & (1 << IRQ["SE"]) and self.disp_active \
                and self.disp_ctrl & DISP_CTRL_IRQ \
                and not self.disp_vsync \
                and self.plic_claimed_by[PLIC_SRC_DISPLAY] is None \
                and (self.plic_enable[0] >> PLIC_SRC_DISPLAY) & 1 \
                and self.plic_priority[PLIC_SRC_DISPLAY] \
                > self.plic_threshold[0]:
            deltas.append(self._disp_latched["period"]
                          - self._disp_tick_in_frame)
        if sie & (1 << IRQ["SE"]) and self.audio_running \
                and self.plic_claimed_by[PLIC_SRC_AUDIO] is None \
                and (self.plic_enable[0] >> PLIC_SRC_AUDIO) & 1 \
                and self.plic_priority[PLIC_SRC_AUDIO] \
                > self.plic_threshold[0]:
            lat = self._audio_latched
            cand = []
            if self.audio_irq_enable & AUDIO_IRQ_LOW \
                    and not self._audio_low():
                cand.append(self.audio_level - lat["watermark"])
            if self.audio_irq_enable & AUDIO_IRQ_UNDERRUN \
                    and not self.audio_underrun \
                    and (not lat["total"]
                         or lat["remain"] > self.audio_level):
                cand.append(self.audio_level + 1)
            if self.audio_irq_enable & AUDIO_IRQ_DONE and lat["total"]:
                cand.append(lat["remain"])
            cand = [c for c in cand if c > 0]
            if cand:
                deltas.append(min(cand))
        if not deltas:
            return
        delta = min(min(deltas), 50_000_000)
        self.mtime = (self.mtime + delta) & MASK64
        if not (self.csrs["sstatus"] & SSTATUS["CFREEZE"]):
            self.csrs["cycle"] = (self.csrs["cycle"] + delta) & MASK64
            self.csrs["time"] = (self.csrs["time"] + delta) & MASK64
        self._disp_tick(delta)
        self._audio_tick(delta)

    def _take_interrupt(self):
        """At an instruction boundary: dispatch a pending enabled
        interrupt if dispatch is on and sstatus.SIE is set.
        Priority SE > ST > SS.  Returns True if one was taken."""
        if not self.dispatch_traps:
            return False
        if not (self.csrs["sstatus"] & SSTATUS["SIE"]):
            return False
        pending = self.csrs["sie"] & self._sip_read() & IRQ_MASK
        if not pending or self.csrs["stvec"] == 0:
            return False
        for name in ("SE", "ST", "SS"):
            if pending & (1 << IRQ[name]):
                cause = (1 << 63) | IRQ[name]
                self._dispatch(cause, self.pc, 0, IRQ[name])
                return True
        return False

    def _dispatch(self, cause, epc, tval, vector_index):
        # Trap/interrupt entry loses any LR reservation, so an
        # LR/SC pair spanning a handler fails its SC (DECISIONS
        # #21); the retry loop then makes progress.
        self.reservation = None
        self.trap_count += 1
        stvec = self.csrs["stvec"]
        self.csrs["sepc"] = epc & MASK64
        self.csrs["scause"] = cause & MASK64
        self.csrs["stval"] = tval & MASK64
        status = self.csrs["sstatus"]
        # SPP=1 iff previous mode was U (Stage 1 encoding, see above);
        # SPIE <- SIE; SIE <- 0; mode <- S.
        status &= ~(SSTATUS["SPP"] | SSTATUS["SPIE"] | SSTATUS["SIE"])
        if self.mode == "U":
            status |= SSTATUS["SPP"]
        if self.csrs["sstatus"] & SSTATUS["SIE"]:
            status |= SSTATUS["SPIE"]
        self.csrs["sstatus"] = status & SSTATUS_MASK
        self.mode = "S"
        base = stvec & ~0x3
        if (stvec & 0x3) == 1:              # vectored
            self.pc = (base + 4 * vector_index) & MASK64
        else:                               # direct
            self.pc = base

    # -- execution ---------------------------------------------------------
    def run(self, max_steps=1_000_000):
        """Run until EBREAK (returns 'ebreak'; with dispatch_traps and a
        non-zero stvec, EBREAK vectors to the handler instead), another
        trap propagates (dispatch off, or stvec == 0), or max_steps is
        exhausted (returns 'step-limit')."""
        for _ in range(max_steps):
            try:
                self.step()
            except Trap as t:
                if t.cause == CAUSE["BREAKPOINT"]:
                    return "ebreak"
                raise
        return "step-limit"

    def step(self):
        if self._take_interrupt():
            return
        try:
            self._step_inner()
        except Trap as t:
            if self.dispatch_traps and self.csrs["stvec"] != 0:
                self._dispatch(t.cause, t.epc, t.tval, t.cause)
                return
            raise

    def _step_inner(self):
        pc = self.pc
        pa = self._check(pc, 4, "fetch", pc)
        if BOOTROM_BASE <= pa < BOOTROM_BASE + BOOTROM_SIZE:
            off = pa - BOOTROM_BASE
            word = int.from_bytes(
                BOOTROM_IMAGE[off:off + 4].ljust(4, b"\0"), "little")
        else:
            word = int.from_bytes(self.mem[pa:pa + 4], "little")
        if word == 0:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        op = word >> 25
        rd = (word >> 20) & 0x1F
        rs1 = (word >> 15) & 0x1F
        rs2 = (word >> 10) & 0x1F
        funct = word & 0x3FF
        imm15 = _sext(word & 0x7FFF, 15)
        imm20 = word & 0xFFFFF
        a = self.regs[rs1]
        b = self.regs[rs2]
        npc = pc + 4

        if op == OP["ALU_R"]:
            self._wr(rd, self._alu_r(funct, a, b, rs2, pc, word), pc)
        elif op == OP["ALU_R3"]:
            rs3 = (word >> 5) & 0x1F
            c = self.regs[rs3]
            funct5 = word & 0x1F
            if funct5 == FUNCT_R3["ADDC"]:
                r = a + b + (c & 1)
            elif funct5 == FUNCT_R3["SUBB"]:
                r = a - b - (c & 1)
            elif funct5 == FUNCT_R3["MADD"]:
                r = a * b + c
            else:
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            self._wr(rd, r, pc)
        elif op in (OP["ADDI"], OP["ANDI"], OP["ORI"], OP["XORI"],
                    OP["SLTI"], OP["SLTIU"], OP["ADDIW"]):
            imm = imm15 & MASK64
            if op == OP["ADDI"]:
                r = a + imm15
            elif op == OP["ANDI"]:
                r = a & imm
            elif op == OP["ORI"]:
                r = a | imm
            elif op == OP["XORI"]:
                r = a ^ imm
            elif op == OP["SLTI"]:
                r = int(_s64(a) < imm15)
            elif op == OP["SLTIU"]:
                r = int(a < imm)
            else:  # ADDIW: 32-bit add, sign-extended result
                r = _s32((a & MASK32) + imm15)
            self._wr(rd, r, pc)
        elif op in (OP["SLLI"], OP["SRLI"], OP["SRAI"],
                    OP["SLLIW"], OP["SRLIW"], OP["SRAIW"]):
            if word & 0x7FC0:  # imm15 bits above shamt6 must be zero
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            sh = word & 0x3F
            if op == OP["SLLI"]:
                r = a << sh
            elif op == OP["SRLI"]:
                r = a >> sh
            elif op == OP["SRAI"]:
                r = _s64(a) >> sh
            elif op == OP["SLLIW"]:
                r = _s32((a & MASK32) << (sh & 31))
            elif op == OP["SRLIW"]:
                r = _s32((a & MASK32) >> (sh & 31))
            else:
                r = _s32(_s32(a) >> (sh & 31))
            self._wr(rd, r, pc)
        elif op == OP["LUI"]:
            self._wr(rd, _s32(imm20 << 12), pc)
        elif op == OP["AUIPC"]:
            self._wr(rd, pc + _s32(imm20 << 12), pc)
        elif op == OP["LI20"]:
            self._wr(rd, _sext(imm20, 20), pc)
        elif op in (OP["LB"], OP["LH"], OP["LW"], OP["LD"],
                    OP["LBU"], OP["LHU"], OP["LWU"]):
            size = {OP["LB"]: 1, OP["LBU"]: 1, OP["LH"]: 2, OP["LHU"]: 2,
                    OP["LW"]: 4, OP["LWU"]: 4, OP["LD"]: 8}[op]
            raw = self.read_mem((a + imm15) & MASK64, size, pc)
            if op in (OP["LB"], OP["LH"], OP["LW"]):
                raw = _sext(raw, 8 * size)
            self._wr(rd, raw, pc)
        elif op == OP["PREFETCH"]:
            pass  # hint only; rd field carries prefetch type, never traps
        elif op in (OP["SB"], OP["SH"], OP["SW"], OP["SD"]):
            size = {OP["SB"]: 1, OP["SH"]: 2, OP["SW"]: 4, OP["SD"]: 8}[op]
            self.write_mem((a + imm15) & MASK64, size, self.regs[rd], pc)
            self.trace.append((pc, -1, 0))  # store commit, no rd
        elif op in (OP["BEQ"], OP["BNE"], OP["BLT"], OP["BGE"],
                    OP["BLTU"], OP["BGEU"]):
            imm = _sext((((word >> 20) & 0x1F) << 10) | (word & 0x3FF), 15)
            taken = {
                OP["BEQ"]: a == b, OP["BNE"]: a != b,
                OP["BLT"]: _s64(a) < _s64(b), OP["BGE"]: _s64(a) >= _s64(b),
                OP["BLTU"]: a < b, OP["BGEU"]: a >= b,
            }[op]
            if taken:
                npc = pc + (imm << 2)
        elif op == OP["JAL"]:
            self._wr(rd, pc + 4, pc)
            npc = pc + (_sext(imm20, 20) << 2)
        elif op == OP["JALR"]:
            target = (a + imm15) & MASK64   # no bit-clearing: misaligned traps
            self._wr(rd, pc + 4, pc)
            npc = target
        elif op in (OP["FLW"], OP["FLD"], OP["FSW"], OP["FSD"],
                    OP["FP_R"], OP["FP_R3"], OP["FP_MV"]):
            self._fp(op, rd, rs1, rs2, funct, imm15, pc, word)
        elif op in (OP["VLD"], OP["VST"], OP["V_R"], OP["V_R2"],
                    OP["V_BCAST"], OP["V_I"]):
            self._vector(op, rd, rs1, rs2, funct, pc, word)
        elif op == OP["SYSTEM"]:
            npc = self._system(word & 0x7FFF, rd, rs1, pc, word)
        elif op in (OP["CSRRW"], OP["CSRRS"], OP["CSRRC"],
                    OP["CSRRWI"], OP["CSRRSI"], OP["CSRRCI"]):
            self._csr(op, rd, rs1, word & 0x7FFF, pc, word)
        elif op == OP["CACHE"]:
            # Flat-memory model: no cache state, but the PMP contract is
            # architectural (DECISIONS #12, Jeff 18 Dec 2026): CACHE
            # clean/invalidate/flush is PMP-checked like a store, so
            # U mode may only maintain lines inside its regions.
            # Violation traps STORE_ACCESS precisely; other selectors
            # remain NOPs.
            if (word & 0x7FFF) in (0, 1, 2):
                # Address is virtual with paging on: translate like
                # a cache-maintenance access (DECISIONS #16), then
                # PMP-check the physical address like a store.
                pa = self._translate(a, "cache", pc)
                self._pmp_check(pa, 1, "store", pc, tval=a)
                if (word & 0x7FFF) in (1, 2):
                    # Invalidate/flush of the reserved line loses
                    # the reservation; clean does not (#21).
                    self._drop_reservation(pa)
        elif op in (OP["LR"], OP["SC"], OP["AMO"]):
            self._atomic(op, rd, rs2, funct, a, b, pc, word)
        else:
            # STUB: XCRYPTO and all reserved opcodes trap illegal
            # until their stages land (F64-ISA.md).
            raise Trap(CAUSE["ILLEGAL"], pc, word)

        self.pc = npc & MASK64
        self.instret += 1
        self.csrs["instret"] = self.instret
        # Model timing: 1 cycle/instruction.  sstatus.CFREEZE (sampled at
        # commit) freezes cycle/time for deterministic runs; instret
        # still counts retired instructions.
        if not (self.csrs["sstatus"] & SSTATUS["CFREEZE"]):
            self.csrs["cycle"] = (self.csrs["cycle"] + 1) & MASK64
            self.csrs["time"] = (self.csrs["time"] + 1) & MASK64
        # SoC mtime always ticks (CFREEZE freezes core counters only).
        self.mtime = (self.mtime + 1) & MASK64
        self._disp_tick(1)
        self._audio_tick(1)

    def _atomic(self, op, rd, rs2_field, funct, addr, src, pc, word):
        """LR/SC/AMO (F64-ISA.md section 12, DECISIONS #21).

        funct[9:7] size (2=.W, 3=.D, else illegal), [6] acquire,
        [5] release, [4:0] operation.  The model is single-threaded
        and in-order, so aq/rl and plain-AMO seq-cst are trivially
        honoured; the RTL serialises atomics at commit, a full
        barrier, which is stronger still.  Checks, in order:
        encoding (illegal), natural alignment (misaligned load
        for LR, misaligned store for SC/AMO -- deterministic
        trap, never emulated), paging then PMP (LR: read; SC:
        write; AMO: read then write, so a read denial reports
        the load causes and a write/D denial the store causes),
        then bus decode: atomics are RAM-only, any MMIO/SoC or
        out-of-RAM address access-faults (load cause for LR,
        store cause for SC/AMO) with no side effect.  A failed
        SC still takes all of those faults; it writes rd=1 and
        stores nothing.  .W results sign-extend the old word;
        .W stores touch only the low 4 bytes.  Reservation is
        the physical 32-byte line; see _drop_reservation and
        _dispatch for the invalidation rules.  No spurious SC
        failure: an SC whose reservation survived always
        succeeds, which is the bounded forward-progress
        guarantee lock loops rely on."""
        size_code = (funct >> 7) & 0x7
        operation = funct & 0x1F
        if size_code not in (2, 3) \
                or (op == OP["LR"] and (operation or rs2_field)) \
                or (op == OP["SC"] and operation) \
                or (op == OP["AMO"] and operation > 8):
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        size = 4 if size_code == 2 else 8
        if addr % size:
            cause = (CAUSE["MISALIGNED_LOAD"] if op == OP["LR"]
                     else CAUSE["MISALIGNED_STORE"])
            raise Trap(cause, pc, addr)
        if op in (OP["LR"], OP["AMO"]):
            pa = self._translate(addr, "load", pc)
            self._pmp_check(pa, size, "load", pc, tval=addr)
        if op in (OP["SC"], OP["AMO"]):
            pa = self._translate(addr, "store", pc)
            self._pmp_check(pa, size, "store", pc, tval=addr)
        if soc_register(pa) is not None or pa + size > self.mem_size:
            cause = (CAUSE["LOAD_ACCESS"] if op == OP["LR"]
                     else CAUSE["STORE_ACCESS"])
            raise Trap(cause, pc, addr)
        old = int.from_bytes(self.mem[pa:pa + size], "little")
        if op == OP["LR"]:
            self.reservation = pa & ~(CACHE_LINE - 1)
            self._wr(rd, _sext(old, 8 * size), pc)
            return
        if op == OP["SC"]:
            success = self.reservation is not None \
                and pa & ~(CACHE_LINE - 1) == self.reservation
            self.reservation = None   # any SC attempt consumes it
            if success:
                self.mem[pa:pa + size] = \
                    (src & ((1 << (8 * size)) - 1)).to_bytes(size,
                                                             "little")
            self._wr(rd, 0 if success else 1, pc)
            return
        # AMO: operate on the low `size` bytes; MIN/MAX signed at
        # that width, MINU/MAXU unsigned.
        bits = 8 * size
        mask = (1 << bits) - 1
        operand = src & mask
        name = {v: k for k, v in FUNCT_AMO.items()}[operation]
        if name == "ADD":
            new = (old + operand) & mask
        elif name == "SWAP":
            new = operand
        elif name == "XOR":
            new = old ^ operand
        elif name == "AND":
            new = old & operand
        elif name == "OR":
            new = old | operand
        elif name == "MIN":
            new = old if _sext(old, bits) <= _sext(operand, bits) \
                else operand
        elif name == "MAX":
            new = old if _sext(old, bits) >= _sext(operand, bits) \
                else operand
        elif name == "MINU":
            new = min(old, operand)
        else:                                   # MAXU
            new = max(old, operand)
        self.mem[pa:pa + size] = new.to_bytes(size, "little")
        self._drop_reservation(pa)
        self._wr(rd, _sext(old, bits), pc)

    def _fp_rm(self, rm_field, pc, word):
        """Resolve a rounding-mode field; illegal encodings trap."""
        if rm_field == 7:
            rm_field = (self.csrs["fcsr"] >> 5) & 0x7
        if rm_field > 4:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        return rm_field

    def _fp(self, op, rd, rs1, rs2, funct, imm15, pc, word):
        """Scalar FP (Stage 4a).  Traps illegal when sstatus.FS = 0
        (lazy FP-state save, ISA section 7); a committed FP
        instruction sets FS = Dirty and ORs its exception flags
        into fcsr.  No partial state change on any trap."""
        if not (self.csrs["sstatus"] & SSTATUS["FS"]):
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        ftz = bool(self.csrs["fcsr"] & (1 << 8))
        a64 = self.vregs[rs1] & MASK64
        b64 = self.vregs[rs2] & MASK64

        if op in (OP["FLW"], OP["FLD"]):
            size = 4 if op == OP["FLW"] else 8
            raw = self.read_mem((self.regs[rs1] + imm15) & MASK64,
                                size, pc)
            self._wr_fp(rd, _fp_box(0, raw) if size == 4 else raw, pc)
            self._fp_dirty()
            return
        if op in (OP["FSW"], OP["FSD"]):
            size = 4 if op == OP["FSW"] else 8
            # Store data is the FP register named in the rd slot.
            self.write_mem((self.regs[rs1] + imm15) & MASK64, size,
                           self.vregs[rd] & ((1 << (8 * size)) - 1), pc)
            self.trace.append((pc, -1, 0))
            self._fp_dirty()
            return

        if op == OP["FP_R"]:
            fmt = (funct >> 7) & 0x7
            operation = funct & 0xF
            if fmt > 1 or operation > 12:
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            rm = self._fp_rm((funct >> 4) & 0x7, pc, word)
            name = {v: k for k, v in FUNCT_FP_R.items()}[operation]
            if name == "FSQRT" and rs2 != 0:
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            a = _fp_parse(fmt, a64)
            b = _fp_parse(fmt, b64)
            if name in ("FADD", "FSUB", "FMUL", "FDIV", "FSQRT"):
                a = _fp_flush_input(a, ftz)
                b = _fp_flush_input(b, ftz)
            if name == "FADD":
                result, flags = _fp_addsub(fmt, a, b, rm, ftz)
            elif name == "FSUB":
                result, flags = _fp_addsub(
                    fmt, a, dict(b, sign=b["sign"] ^ 1), rm, ftz)
            elif name == "FMUL":
                result, flags = _fp_mul(fmt, a, b, rm, ftz)
            elif name == "FDIV":
                result, flags = _fp_div(fmt, a, b, rm, ftz)
            elif name == "FSQRT":
                result, flags = _fp_sqrt(fmt, a, rm, ftz)
            elif name in ("FMIN", "FMAX"):
                result, flags = self._fp_minmax(fmt, a, b,
                                                name == "FMAX")
            elif name in ("FEQ", "FLT", "FLE"):
                cmp = _fp_compare(fmt, a, b)
                flags = 0
                if cmp is None:
                    snan = (a["kind"] == "nan" and not a["quiet"]) or \
                           (b["kind"] == "nan" and not b["quiet"])
                    if name != "FEQ" or snan:
                        flags = FP_FLAG["NV"]
                    value = 0
                else:
                    value = int(cmp == 0) if name == "FEQ" else \
                        int(cmp < 0) if name == "FLT" else int(cmp <= 0)
                self._wr(rd, value, pc)
                self._fp_dirty(flags)
                return
            else:  # FSGNJ / FSGNJN / FSGNJX: raw magnitude, new sign
                nbits = _FP_FMT[fmt][4]
                sign_b = (b64 >> (nbits - 1)) & 1
                if name == "FSGNJ":
                    sign = sign_b
                elif name == "FSGNJN":
                    sign = sign_b ^ 1
                else:
                    sign = ((a64 >> (nbits - 1)) & 1) ^ sign_b
                magnitude = a64 & ((1 << (nbits - 1)) - 1)
                result = _fp_box(fmt, (sign << (nbits - 1)) | magnitude)
                flags = 0
            self._wr_fp(rd, result, pc)
            self._fp_dirty(flags)
            return

        if op == OP["FP_R3"]:
            fmt = (funct >> 4) & 0x1
            variant = (funct >> 2) & 0x3
            if funct & 0x3:
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            rm = self._fp_rm(7, pc, word)      # always dynamic
            rs3 = (word >> 5) & 0x1F
            a = _fp_flush_input(_fp_parse(fmt, a64), ftz)
            b = _fp_flush_input(_fp_parse(fmt, b64), ftz)
            c = _fp_flush_input(
                _fp_parse(fmt, self.vregs[rs3] & MASK64), ftz)
            result, flags = _fp_fma(fmt, a, b, c, variant, rm, ftz)
            self._wr_fp(rd, result, pc)
            self._fp_dirty(flags)
            return

        # FP_MV: conversions and moves.
        operation = funct & 0x7F
        if rs2 != 0 or operation not in FUNCT_FP_MV.values():
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        rm = self._fp_rm((funct >> 7) & 0x7, pc, word)
        name = {v: k for k, v in FUNCT_FP_MV.items()}[operation]
        if name in ("FCVT.S.D", "FCVT.D.S"):
            src = 1 if name == "FCVT.S.D" else 0
            result, flags = _fp_convert(1 - src, src,
                                        _fp_parse(src, a64), rm, ftz)
            self._wr_fp(rd, result, pc)
        elif name.startswith("FCVT.") and name.split(".")[1] in \
                ("W", "WU", "L", "LU") and name.split(".")[2] in \
                ("S", "D"):
            fmt = FP_FMT[name.split(".")[2]]
            width = 32 if name.split(".")[1].startswith("W") else 64
            signed = not name.split(".")[1].endswith("U")
            value, flags = _fp_to_int(fmt, _fp_parse(fmt, a64),
                                      width, signed, rm, ftz)
            self._wr(rd, value, pc)
        elif name.startswith("FCVT."):
            fmt = FP_FMT[name.split(".")[1]]
            src = name.split(".")[2]
            gpr = self.regs[rs1]
            if src == "W":
                value = _s32(gpr)
            elif src == "WU":
                value = gpr & MASK32
            elif src == "L":
                value = _s64(gpr)
            else:
                value = gpr
            result, flags = _fp_from_int(fmt, value, rm, ftz)
            self._wr_fp(rd, result, pc)
        elif name == "FMV.X.W":
            self._wr(rd, _s32(a64), pc)
            flags = 0
        elif name == "FMV.W.X":
            self._wr_fp(rd, _fp_box(0, self.regs[rs1] & MASK32), pc)
            flags = 0
        elif name == "FMV.X.D":
            self._wr(rd, a64, pc)
            flags = 0
        elif name == "FMV.D.X":
            self._wr_fp(rd, self.regs[rs1], pc)
            flags = 0
        else:  # FCLASS.S / FCLASS.D
            fmt = FP_FMT[name.split(".")[1]]
            self._wr(rd, _fp_class(fmt, _fp_parse(fmt, a64)), pc)
            flags = 0
        self._fp_dirty(flags)

    @staticmethod
    def _fp_minmax(fmt, a, b, want_max):
        flags = 0
        for x in (a, b):
            if x["kind"] == "nan" and not x["quiet"]:
                flags |= FP_FLAG["NV"]
        if a["kind"] == "nan" and b["kind"] == "nan":
            return _fp_nan(fmt), flags
        if a["kind"] == "nan":
            return _fp_box(fmt, b["raw"]), flags
        if b["kind"] == "nan":
            return _fp_box(fmt, a["raw"]), flags
        cmp = _fp_compare(fmt, a, b)
        if cmp == 0:
            # Only -0/+0 can compare equal with different bits:
            # FMIN gives -0, FMAX gives +0.
            if a["kind"] == "zero" and a["sign"] != b["sign"]:
                return _fp_zero(fmt, 0 if want_max else 1), flags
            return _fp_box(fmt, a["raw"]), flags
        pick_a = cmp > 0 if want_max else cmp < 0
        return _fp_box(fmt, a["raw"] if pick_a else b["raw"]), flags

    # -- SIMD (Stage 4b, DECISIONS #15) ------------------------------------
    def _vector(self, op, rd, rs1, rs2, funct, pc, word):
        """128-bit SIMD.  Traps illegal while sstatus.VS = 0 (lazy
        vector-state save, mirroring FS); FP-width arithmetic also
        requires FS != 0 because it touches fcsr.  Masked-off lanes
        are undisturbed (compare-to-mask writes 0 there instead).
        No partial state change on any trap: results are computed
        fully before the single register write."""
        if not (self.csrs["sstatus"] & SSTATUS["VS"]):
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        ftz = bool(self.csrs["fcsr"] & (1 << 8))
        width = (funct >> 7) & 0x7
        operation = (funct >> 3) & 0xF
        mask_reg = funct & 0x7
        kmask = self.kregs[mask_reg]        # k0 reads all-ones

        def illegal():
            raise Trap(CAUSE["ILLEGAL"], pc, word)

        def fp_gate():
            if not (self.csrs["sstatus"] & SSTATUS["FS"]):
                illegal()
            rm = (self.csrs["fcsr"] >> 5) & 0x7
            if rm > 4:
                illegal()
            return rm

        # ---- VLD / VST ------------------------------------------------
        if op in (OP["VLD"], OP["VST"]):
            imm12 = _sext((word >> 3) & 0xFFF, 12)
            addr = (self.regs[rs1] + (imm12 << 4)) & MASK64
            active = [i for i in range(16) if (kmask >> i) & 1]
            pa = addr
            if active:
                if addr % 16:
                    cause = (CAUSE["MISALIGNED_LOAD"] if op == OP["VLD"]
                             else CAUSE["MISALIGNED_STORE"])
                    raise Trap(cause, pc, addr)
                kind = "load" if op == OP["VLD"] else "store"
                # One translation for the 16-byte access (it never
                # crosses a 4 KiB page); PMP/bus checks cover the
                # active bytes' physical addresses only.
                pa = self._translate(addr, kind, pc)
                for i in active:
                    self._pmp_check(pa + i, 1, kind, pc, tval=addr)
                    if pa + i >= self.mem_size:
                        # Includes all MMIO: no vector MMIO.
                        cause = (CAUSE["LOAD_ACCESS"]
                                 if op == OP["VLD"]
                                 else CAUSE["STORE_ACCESS"])
                        raise Trap(cause, pc, addr)
            if op == OP["VLD"]:
                result = self.vregs[rd]
                for i in active:
                    result = (result & ~(0xFF << (8 * i))) | \
                        (self.mem[pa + i] << (8 * i))
                self._wr_vec(rd, result, pc)
            else:
                data = self.vregs[rd]
                for i in active:
                    self.mem[pa + i] = (data >> (8 * i)) & 0xFF
                if active:
                    self._drop_reservation(pa)
                self.trace.append((pc, -1, 0))
            self._vec_dirty()
            return

        if width > 5:
            illegal()
        ebits = V_WIDTH_BITS[width]
        lanes = 128 // ebits
        emask = (1 << ebits) - 1
        is_fp_width = width >= 4
        fmt = width - 4                     # 0=f32, 1=f64 when FP

        def lane(val, i):
            return (val >> (i * ebits)) & emask

        def slane(val, i):
            return _sext(lane(val, i), ebits)

        def merge(old, new_lanes, lane_bits=None, count=None):
            """Undisturbed merge: active lanes from new_lanes (list
            of raw lane values), inactive keep old.  lane_bits /
            count default to the instruction width (widening and
            narrowing ops pass their destination geometry; their
            mask bits index destination lanes)."""
            lb = lane_bits or ebits
            n = count or lanes
            result = old
            for i in range(n):
                if (kmask >> i) & 1:
                    result = (result & ~(((1 << lb) - 1) << (i * lb))) \
                        | ((new_lanes[i] & ((1 << lb) - 1)) << (i * lb))
            return result

        def fp_lane(val, i):
            # Raw lane bits, no NaN-boxing inside a vector.
            return _fp_parse(fmt, _fp_box(fmt, lane(val, i)))

        a128 = self.vregs[rs1]
        b128 = self.vregs[rs2]
        old = self.vregs[rd]

        # ---- V_R ------------------------------------------------------
        if op == OP["V_R"]:
            name = {v: k for k, v in FUNCT_V_R.items()}[operation]
            flags = 0
            if name in ("VCMP_EQ", "VCMP_LT"):
                if rd >> 3:
                    illegal()
                if is_fp_width:
                    fp_gate()
                result = 0
                for i in range(lanes):
                    if not (kmask >> i) & 1:
                        continue            # inactive: writes 0
                    if is_fp_width:
                        fa, fb = fp_lane(a128, i), fp_lane(b128, i)
                        cmp = _fp_compare(fmt, fa, fb)
                        if cmp is None:
                            snan = (fa["kind"] == "nan"
                                    and not fa["quiet"]) or \
                                   (fb["kind"] == "nan"
                                    and not fb["quiet"])
                            if name == "VCMP_LT" or snan:
                                flags |= FP_FLAG["NV"]
                            hit = False
                        else:
                            hit = cmp == 0 if name == "VCMP_EQ" \
                                else cmp < 0
                    elif name == "VCMP_EQ":
                        hit = lane(a128, i) == lane(b128, i)
                    else:
                        hit = slane(a128, i) < slane(b128, i)
                    if hit:
                        result |= 1 << i
                self._wr_mask(rd, result, pc)
                self._vec_dirty(flags, fp=is_fp_width)
                return
            if name == "VSHUFFLE":
                if width != 0:
                    illegal()
                new = [(a128 >> (8 * (lane(b128, i) & 15))) & 0xFF
                       for i in range(16)]
                self._wr_vec(rd, merge(old, new), pc)
                self._vec_dirty()
                return
            if name == "VDOT":
                if width != 2:
                    illegal()
                new = []
                for i in range(4):
                    acc = _sext((old >> (32 * i)) & MASK32, 32)
                    for j in range(4):
                        acc += _sext((a128 >> (8 * (4 * i + j))) & 0xFF,
                                     8) * \
                            _sext((b128 >> (8 * (4 * i + j))) & 0xFF, 8)
                    new.append(acc & MASK32)
                self._wr_vec(rd, merge(old, new), pc)
                self._vec_dirty()
                return
            if name == "VFMA":
                if not is_fp_width:
                    illegal()
                rm = fp_gate()
                new = []
                for i in range(lanes):
                    if not (kmask >> i) & 1:
                        new.append(0)       # masked-off: no flags
                        continue
                    fa = _fp_flush_input(fp_lane(a128, i), ftz)
                    fb = _fp_flush_input(fp_lane(b128, i), ftz)
                    fc = _fp_flush_input(fp_lane(old, i), ftz)
                    bits, fl = _fp_fma(fmt, fa, fb, fc, 0, rm, ftz)
                    flags |= fl
                    new.append(bits & emask)
                self._wr_vec(rd, merge(old, new), pc)
                self._vec_dirty(flags, fp=True)
                return
            if name in ("VSLL", "VSRL", "VSRA") and is_fp_width:
                illegal()
            fp_arith = is_fp_width and name in (
                "VADD", "VSUB", "VMUL", "VMIN", "VMAX")
            rm = fp_gate() if fp_arith else 0
            new = []
            for i in range(lanes):
                if fp_arith and not (kmask >> i) & 1:
                    new.append(0)           # masked-off: no flags
                    continue
                x, y = lane(a128, i), lane(b128, i)
                sx, sy = _sext(x, ebits), _sext(y, ebits)
                if fp_arith:
                    fa, fb = fp_lane(a128, i), fp_lane(b128, i)
                    if name in ("VADD", "VSUB", "VMUL"):
                        fa = _fp_flush_input(fa, ftz)
                        fb = _fp_flush_input(fb, ftz)
                    if name == "VADD":
                        bits, fl = _fp_addsub(fmt, fa, fb, rm, ftz)
                    elif name == "VSUB":
                        bits, fl = _fp_addsub(
                            fmt, fa, dict(fb, sign=fb["sign"] ^ 1),
                            rm, ftz)
                    elif name == "VMUL":
                        bits, fl = _fp_mul(fmt, fa, fb, rm, ftz)
                    else:
                        bits, fl = self._fp_minmax(
                            fmt, fa, fb, name == "VMAX")
                    flags |= fl
                    new.append(bits & emask)
                elif name == "VADD":
                    new.append(x + y)
                elif name == "VSUB":
                    new.append(x - y)
                elif name == "VMUL":
                    new.append(x * y)
                elif name == "VMIN":
                    new.append(min(sx, sy))
                elif name == "VMAX":
                    new.append(max(sx, sy))
                elif name == "VAND":
                    new.append(x & y)
                elif name == "VOR":
                    new.append(x | y)
                elif name == "VXOR":
                    new.append(x ^ y)
                elif name == "VSLL":
                    new.append(x << (y & (ebits - 1)))
                elif name == "VSRL":
                    new.append(x >> (y & (ebits - 1)))
                else:                       # VSRA
                    new.append(sx >> (y & (ebits - 1)))
            self._wr_vec(rd, merge(old, new), pc)
            self._vec_dirty(flags, fp=fp_arith)
            return

        # ---- V_R2 -----------------------------------------------------
        if op == OP["V_R2"]:
            inv = {v: k for k, v in FUNCT_V_R2.items()}
            if operation not in inv:
                illegal()
            name = inv[operation]
            if name in ("VADD_SAT", "VSUB_SAT"):
                if is_fp_width:
                    illegal()
                lo, hi = -(1 << (ebits - 1)), (1 << (ebits - 1)) - 1
                new = []
                for i in range(lanes):
                    v = slane(a128, i) + slane(b128, i) \
                        if name == "VADD_SAT" else \
                        slane(a128, i) - slane(b128, i)
                    new.append(max(lo, min(hi, v)))
                self._wr_vec(rd, merge(old, new), pc)
            elif name == "VMUL_WIDE":
                if width > 1:
                    illegal()
                # Low half of each source widens to the full vector.
                new = [_sext((a128 >> (i * ebits)) & emask, ebits) *
                       _sext((b128 >> (i * ebits)) & emask, ebits)
                       for i in range(lanes // 2)]
                self._wr_vec(rd, merge(old, new, lane_bits=ebits * 2,
                                       count=lanes // 2), pc)
            elif name == "VQMOVN":
                if width != 0:
                    illegal()
                # i32x4 -> i8 in bytes 0..3 (upper bytes
                # undisturbed); per-lane rounding shift from vs2.
                new = []
                for i in range(4):
                    v = _sext((a128 >> (32 * i)) & MASK32, 32)
                    sh = ((b128 >> (32 * i)) & MASK32) & 31
                    if sh:
                        v = (v + (1 << (sh - 1))) >> sh
                    new.append(max(-128, min(127, v)))
                self._wr_vec(rd, merge(old, new, lane_bits=8,
                                       count=4), pc)
            elif name == "VDOT_U8S8":
                if width != 2:
                    illegal()
                new = []
                for i in range(4):
                    acc = _sext((old >> (32 * i)) & MASK32, 32)
                    for j in range(4):
                        acc += ((a128 >> (8 * (4 * i + j))) & 0xFF) * \
                            _sext((b128 >> (8 * (4 * i + j))) & 0xFF, 8)
                    new.append(acc & MASK32)
                self._wr_vec(rd, merge(old, new), pc)
            elif name in ("VABS", "VNOT", "VDEINTERLEAVE"):
                if rs2 != 0:
                    illegal()
                if name == "VABS":
                    if is_fp_width:
                        new = [lane(a128, i) & (emask >> 1)
                               for i in range(lanes)]
                    else:
                        new = [abs(slane(a128, i))
                               if slane(a128, i) != -(1 << (ebits - 1))
                               else slane(a128, i)
                               for i in range(lanes)]
                    self._wr_vec(rd, merge(old, new), pc)
                elif name == "VNOT":
                    new = [~lane(a128, i) for i in range(lanes)]
                    self._wr_vec(rd, merge(old, new), pc)
                else:
                    # Even elements to the low half, odd to the high.
                    new = [lane(a128, 2 * i) for i in range(lanes // 2)] \
                        + [lane(a128, 2 * i + 1)
                           for i in range(lanes // 2)]
                    self._wr_vec(rd, merge(old, new), pc)
            else:                           # VINTERLEAVE
                new = []
                for i in range(lanes // 2):
                    new.append(lane(a128, i))
                    new.append(lane(b128, i))
                self._wr_vec(rd, merge(old, new), pc)
            self._vec_dirty()
            return

        # ---- V_BCAST --------------------------------------------------
        if op == OP["V_BCAST"]:
            if operation > 2:
                illegal()
            if operation == 0:              # GPR low bits
                elem = self.regs[rs1] & emask
                if rs2 != 0:
                    illegal()
            elif operation == 1:            # FP scalar low bits (raw)
                elem = a128 & emask
                if rs2 != 0:
                    illegal()
            else:                           # vector element
                if rs2 >> 4:
                    illegal()
                elem = lane(a128, (rs2 & 0xF) & (lanes - 1))
            self._wr_vec(rd, merge(old, [elem] * lanes), pc)
            self._vec_dirty()
            return

        # ---- V_I ------------------------------------------------------
        inv = {v: k for k, v in FUNCT_V_I.items()}
        if operation not in inv:
            illegal()
        name = inv[operation]
        imm5 = rs2                          # imm5 lives in vs2 field
        if name in ("KAND", "KOR", "KXOR", "KNOT",
                    "KMOV_K_X", "KMOV_X_K"):
            if width != 0 or mask_reg != 0:
                illegal()
            if name == "KMOV_X_K":
                if rs1 >> 3:
                    illegal()
                self._wr(rd, self.kregs[rs1], pc)
                self._vec_dirty()
                return
            if rd >> 3:
                illegal()
            if name == "KMOV_K_X":
                self._wr_mask(rd, self.regs[rs1] & 0xFFFF, pc)
            elif name == "KNOT":
                if rs1 >> 3 or imm5 != 0:
                    illegal()
                self._wr_mask(rd, ~self.kregs[rs1], pc)
            else:
                if rs1 >> 3 or imm5 >> 3:
                    illegal()
                x, y = self.kregs[rs1], self.kregs[imm5]
                self._wr_mask(rd, {"KAND": x & y, "KOR": x | y,
                                   "KXOR": x ^ y}[name], pc)
            self._vec_dirty()
            return
        if name == "VSPLAT":
            if rs1 != 0 or is_fp_width:
                illegal()
            elem = _sext(imm5, 5) & emask
            self._wr_vec(rd, merge(old, [elem] * lanes), pc)
        else:                               # shift by immediate
            if is_fp_width:
                illegal()
            sh = imm5 & (ebits - 1)
            new = []
            for i in range(lanes):
                x = lane(a128, i)
                if name == "VSLL_I":
                    new.append(x << sh)
                elif name == "VSRL_I":
                    new.append(x >> sh)
                else:
                    new.append(_sext(x, ebits) >> sh)
            self._wr_vec(rd, merge(old, new), pc)
        self._vec_dirty()

    def _system(self, funct15, rd, rs1, pc, word):
        """Returns next PC (ERET redirects; others fall through)."""
        if rd or rs1:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        if funct15 == SYS_FUNCT["ECALL"]:
            cause = CAUSE["ECALL_S"] if self.mode == "S" else CAUSE["ECALL_U"]
            raise Trap(cause, pc)
        if funct15 == SYS_FUNCT["EBREAK"]:
            raise Trap(CAUSE["BREAKPOINT"], pc)
        if funct15 == SYS_FUNCT["ERET"]:
            if self.mode == "U":
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            status = self.csrs["sstatus"]
            # SPP=1 -> return to U, SPP=0 -> S; SIE <- SPIE; SPIE <- 1.
            self.mode = "U" if status & SSTATUS["SPP"] else "S"
            status &= ~SSTATUS["SIE"]
            if status & SSTATUS["SPIE"]:
                status |= SSTATUS["SIE"]
            status |= SSTATUS["SPIE"]
            self.csrs["sstatus"] = status & SSTATUS_MASK
            self.reservation = None   # ERET loses it too (#21)
            return self.csrs["sepc"] & MASK64
        if funct15 == SYS_FUNCT["WFI"]:
            if self.mode == "U":
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            self._wfi_fast_forward()
            return pc + 4
        if funct15 == SYS_FUNCT["SFENCE_VMA"]:
            if self.mode == "U":
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            self._tlb_flush()   # flush all I/D TLB entries (ISA s.10)
            return pc + 4
        if funct15 in (SYS_FUNCT["FENCE"], SYS_FUNCT["FENCE_I"]):
            return pc + 4  # no architectural state change in the model
        raise Trap(CAUSE["ILLEGAL"], pc, word)

    def _csr_read(self, name):
        if name == "sip":
            return self._sip_read()
        return self.csrs[name]

    def _csr_write(self, name, value):
        value &= MASK64
        if name == "sstatus":
            value &= SSTATUS_MASK
        elif name in ("sie", "sip"):
            # sip: only SS is software-writable; ST/SE are hardware bits.
            value &= (1 << IRQ["SS"]) if name == "sip" else IRQ_MASK
        elif name == "fcsr":
            value &= 0x1FF      # flags[4:0], rounding[7:5], FTZ[8]
        elif name == "sepc":
            value &= ~0x3
        elif name == "ptbr":
            value &= PTBR_MASK  # bits [62:60] reserved, read zero
        elif name == "pmpcfg0":
            old = self.csrs["pmpcfg0"]
            out = old
            for i in range(8):
                if (old >> (8 * i)) & 0x80:
                    continue    # locked region: cfg byte write ignored
                byte = (value >> (8 * i)) & 0x9F  # R/W/X, mode[4:3], lock
                out = (out & ~(0xFF << (8 * i))) | (byte << (8 * i))
            value = out
        elif name.startswith("pmpaddr"):
            i = int(name[-1])
            if (self.csrs["pmpcfg0"] >> (8 * i)) & 0x80:
                return          # locked region: addr write ignored
        self.csrs[name] = value

    def _csr(self, op, rd, rs1, csr_num, pc, word):
        name = CSR_BY_NUM.get(csr_num)
        if name is None:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        if self.mode == "U" and name not in CSR_U_ACCESSIBLE:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        if name == "fcsr" and not (self.csrs["sstatus"] & SSTATUS["FS"]):
            # FP state is off: fcsr access traps like an FP
            # instruction (lazy-save coherence, DECISIONS #14).
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        old = self._csr_read(name)
        src = rs1 if op >= OP["CSRRWI"] else self.regs[rs1]  # imm5 forms
        writes = not (op in (OP["CSRRS"], OP["CSRRC"],
                             OP["CSRRSI"], OP["CSRRCI"]) and rs1 == 0)
        if writes:
            if name in CSR_READ_ONLY:
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            if op in (OP["CSRRW"], OP["CSRRWI"]):
                new = src
            elif op in (OP["CSRRS"], OP["CSRRSI"]):
                new = old | src
            else:
                new = old & ~src
            self._csr_write(name, new)
            if name == "fcsr":
                self._fp_dirty()
        self._wr(rd, old, pc)

    def _alu_r(self, funct, a, b, rs2_field, pc, word):
        inv = {v: k for k, v in FUNCT_ALU.items()}
        name = inv.get(funct)
        if name is None:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        if name in UNARY_ALU and rs2_field != 0:
            raise Trap(CAUSE["ILLEGAL"], pc, word)
        sa, sb = _s64(a), _s64(b)
        if name == "ADD": return a + b
        if name == "SUB": return a - b
        if name == "AND": return a & b
        if name == "OR": return a | b
        if name == "XOR": return a ^ b
        if name == "SLL": return a << (b & 63)
        if name == "SRL": return a >> (b & 63)
        if name == "SRA": return sa >> (b & 63)
        if name == "SLT": return int(sa < sb)
        if name == "SLTU": return int(a < b)
        if name == "MUL": return a * b
        if name == "MULH": return (sa * sb) >> 64
        if name == "MULHSU": return (sa * b) >> 64
        if name == "MULHU": return (a * b) >> 64
        if name in ("DIV", "REM"):
            if sb == 0:
                return MASK64 if name == "DIV" else a
            if sa == -(1 << 63) and sb == -1:
                return sa if name == "DIV" else 0
            q = abs(sa) // abs(sb)
            if (sa < 0) != (sb < 0):
                q = -q
            return q if name == "DIV" else sa - q * sb
        if name in ("DIVU", "REMU"):
            if b == 0:
                return MASK64 if name == "DIVU" else a
            return a // b if name == "DIVU" else a % b
        if name == "ROL":
            s = b & 63
            return (a << s) | (a >> ((64 - s) & 63)) if s else a
        if name == "ROR":
            s = b & 63
            return (a >> s) | (a << ((64 - s) & 63)) if s else a
        if name == "CLZ": return 64 - a.bit_length() if a else 64
        if name == "CTZ": return (a & -a).bit_length() - 1 if a else 64
        if name == "POPCNT": return bin(a).count("1")
        if name == "MIN": return sa if sa < sb else sb
        if name == "MAX": return sa if sa > sb else sb
        if name == "MINU": return a if a < b else b
        if name == "MAXU": return a if a > b else b
        if name == "REV8": return int.from_bytes(a.to_bytes(8, "little"), "big")
        # 32-bit W ops: operate on low 32 bits, sign-extend result.
        a32, b32 = a & MASK32, b & MASK32
        if name == "ADDW": return _s32(a32 + b32)
        if name == "SUBW": return _s32(a32 - b32)
        if name == "SLLW": return _s32(a32 << (b & 31))
        if name == "SRLW": return _s32(a32 >> (b & 31))
        if name == "SRAW": return _s32(_s32(a) >> (b & 31))
        if name == "MULW": return _s32(a32 * b32)
        if name in ("DIVW", "REMW"):
            sa32, sb32 = _s32(a), _s32(b)
            if sb32 == 0:
                return -1 if name == "DIVW" else sa32
            if sa32 == -(1 << 31) and sb32 == -1:
                return sa32 if name == "DIVW" else 0
            q = abs(sa32) // abs(sb32)
            if (sa32 < 0) != (sb32 < 0):
                q = -q
            return q if name == "DIVW" else sa32 - q * sb32
        if name in ("DIVUW", "REMUW"):
            if b32 == 0:
                return -1 if name == "DIVUW" else _s32(a)
            return _s32(a32 // b32) if name == "DIVUW" else _s32(a32 % b32)
        if name == "SEXT_B": return _sext(a, 8)
        if name == "SEXT_H": return _sext(a, 16)
        if name == "SEXT_W": return _s32(a)
        raise Trap(CAUSE["ILLEGAL"], pc, word)  # unreachable


# --------------------------------------------------------------------------
# Self-tests: python3 f64_model.py  ->  prints PASS count, exits non-zero
# on any failure.
# --------------------------------------------------------------------------

def _run_words(words, mem_size=1 << 20):
    cpu = F64(mem_size=mem_size)
    cpu.load_program(words + [enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])])
    assert cpu.run() == "ebreak"
    return cpu


def self_test():
    n = 0

    def check(cond, label):
        nonlocal n
        assert cond, f"FAIL: {label}"
        n += 1

    # ALU register ops
    cpu = _run_words([
        enc_u("LI20", 1, 100), enc_u("LI20", 2, -7 & 0xFFFFF),
        enc_alu_r("ADD", 3, 1, 2), enc_alu_r("SUB", 4, 1, 2),
        enc_alu_r("MUL", 5, 1, 2), enc_alu_r("DIV", 6, 1, 2),
        enc_alu_r("REM", 7, 1, 2), enc_alu_r("SLT", 8, 2, 1),
        enc_alu_r("SLTU", 9, 2, 1), enc_alu_r("AND", 10, 1, 2),
        enc_alu_r("OR", 11, 1, 2), enc_alu_r("XOR", 12, 1, 2),
    ])
    check(cpu.regs[3] == 93, "ADD")
    check(cpu.regs[4] == 107, "SUB")
    check(cpu.regs[5] == (-700) & MASK64, "MUL")
    check(cpu.regs[6] == (-14) & MASK64, "DIV truncates toward zero")
    check(cpu.regs[7] == 2, "REM sign of dividend")
    check(cpu.regs[8] == 1 and cpu.regs[9] == 0, "SLT/SLTU")
    check(cpu.regs[10] == (100 & ((-7) & MASK64)), "AND")
    check(cpu.regs[11] == (100 | ((-7) & MASK64)), "OR")
    check(cpu.regs[12] == (100 ^ ((-7) & MASK64)), "XOR")

    # r0 hardwired zero
    cpu = _run_words([enc_i("ADDI", 0, 0, 5), enc_alu_r("ADD", 1, 0, 0)])
    check(cpu.regs[0] == 0 and cpu.regs[1] == 0, "r0 zero")

    # Immediates: sign extension, LUI/AUIPC/LI20, shifts
    cpu = _run_words([
        enc_i("ADDI", 1, 0, -1),
        enc_u("LUI", 2, 0x12345),
        enc_u("AUIPC", 3, 0),                 # at pc=8
        enc_u("LI20", 4, (-123456) & 0xFFFFF),
        enc_i("SLLI", 5, 4, 4),
        enc_i("SRAI", 6, 1, 63),
        enc_i("SRLI", 7, 1, 63),
        enc_i("SLTI", 8, 1, 0),
        enc_i("SLTIU", 9, 1, 0),
    ])
    check(cpu.regs[1] == MASK64, "ADDI sign-extends")
    check(cpu.regs[2] == 0x12345000, "LUI")
    check(cpu.regs[3] == 8, "AUIPC")
    check(cpu.regs[4] == (-123456) & MASK64, "LI20 sign-extends 20 bits")
    check(cpu.regs[5] == ((-123456 << 4)) & MASK64, "SLLI")
    check(cpu.regs[6] == MASK64 and cpu.regs[7] == 1, "SRAI/SRLI")
    check(cpu.regs[8] == 1 and cpu.regs[9] == 0, "SLTI/SLTIU")

    # Mul-high, div-by-zero, overflow corner (deterministic, no trap)
    cpu = _run_words([
        enc_u("LI20", 1, -1 & 0xFFFFF), enc_u("LI20", 2, 2),
        enc_alu_r("MULHU", 3, 1, 2), enc_alu_r("MULH", 4, 1, 2),
        enc_alu_r("DIV", 5, 1, 0), enc_alu_r("REM", 6, 1, 0),
        enc_alu_r("DIVU", 7, 1, 0),
        enc_i("SLLI", 8, 2, 62),              # INT64_MIN via 2<<62
        enc_alu_r("DIV", 9, 8, 1),            # INT_MIN / -1
        enc_alu_r("REM", 10, 8, 1),
    ])
    check(cpu.regs[3] == 1, "MULHU")
    check(cpu.regs[4] == MASK64, "MULH (-1*2)>>64 = -1")
    check(cpu.regs[5] == MASK64 and cpu.regs[6] == MASK64, "DIV/REM by zero")
    check(cpu.regs[7] == MASK64, "DIVU by zero")
    check(cpu.regs[9] == (1 << 63) and cpu.regs[10] == 0, "INT_MIN/-1")

    # Rotates, bit tricks, min/max, rev8, sext
    cpu = _run_words([
        enc_u("LUI", 1, 0x80000),             # 0xFFFFFFFF80000000
        enc_i("ADDI", 2, 0, 1),
        enc_alu_r("ROL", 3, 2, 2),            # rol(1,1)=2 -- placeholder fixed below
        enc_alu_r("CLZ", 4, 2), enc_alu_r("CTZ", 5, 0),
        enc_alu_r("POPCNT", 6, 1),
        enc_alu_r("MIN", 7, 1, 2), enc_alu_r("MAXU", 8, 1, 2),
        enc_i("ADDI", 9, 0, 0x7F), enc_i("SLLI", 9, 9, 8),
        enc_i("ORI", 9, 9, 0x01),             # r9 = 0x7F01
        enc_alu_r("REV8", 10, 9),
        enc_i("ADDI", 11, 0, -128), enc_alu_r("SEXT_B", 12, 11),
        enc_alu_r("SEXT_W", 13, 1),
    ])
    check(cpu.regs[3] == 2, "ROL")
    check(cpu.regs[4] == 63 and cpu.regs[5] == 64, "CLZ/CTZ")
    check(cpu.regs[6] == 33, "POPCNT")
    check(cpu.regs[7] == cpu.regs[1] and cpu.regs[8] == cpu.regs[1], "MIN/MAXU")
    check(cpu.regs[10] == 0x017F000000000000, "REV8")
    check(cpu.regs[12] == (-128) & MASK64, "SEXT_B")
    check(cpu.regs[13] == 0xFFFFFFFF80000000, "SEXT_W")

    # 32-bit W ops (JS int32 path)
    cpu = _run_words([
        enc_u("LUI", 1, 0x7FFFF), enc_i("ORI", 1, 1, 0x7FF),  # 0x7FFFF7FF... approx
        enc_i("ADDIW", 2, 1, 0x7FF),
        enc_u("LI20", 3, -1 & 0xFFFFF),
        enc_alu_r("ADDW", 4, 3, 3),           # (-1 + -1) as i32 = -2
        enc_i("SLLIW", 5, 3, 31),             # 0x80000000 -> sext
        enc_i("SRLIW", 6, 5, 31),
    ])
    check(cpu.regs[4] == (-2) & MASK64, "ADDW")
    check(cpu.regs[5] == 0xFFFFFFFF80000000, "SLLIW sign-extends")
    check(cpu.regs[6] == 1, "SRLIW")

    # Loads/stores, all widths, sign/zero extension, offsets
    cpu = F64(mem_size=1 << 20)
    prog = [
        enc_u("LI20", 1, 0x1000),         # base
        enc_u("LUI", 2, 0xDEADC), enc_i("ORI", 2, 2, 0x6EF & 0x7FF),
        enc_s("SD", 2, 1, 16),
        enc_i("LD", 3, 1, 16), enc_i("LW", 4, 1, 16), enc_i("LWU", 5, 1, 16),
        enc_i("LH", 6, 1, 16), enc_i("LHU", 7, 1, 16),
        enc_i("LB", 8, 1, 16), enc_i("LBU", 9, 1, 16),
        enc_s("SB", 0, 1, 16),                # zero low byte
        enc_i("LD", 10, 1, 16),
        enc_s("SW", 2, 1, -4),                # negative offset
        enc_i("LWU", 11, 1, -4),
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"]),
    ]
    cpu.load_program(prog)
    check(cpu.run() == "ebreak", "load/store program runs")
    val = cpu.regs[2]
    check(cpu.regs[3] == val, "LD")
    check(cpu.regs[4] == _s32(val) & MASK64, "LW sign-extends")
    check(cpu.regs[5] == val & MASK32, "LWU zero-extends")
    check(cpu.regs[6] == _sext(val, 16) & MASK64, "LH")
    check(cpu.regs[7] == val & 0xFFFF, "LHU")
    check(cpu.regs[8] == _sext(val, 8) & MASK64, "LB")
    check(cpu.regs[9] == val & 0xFF, "LBU")
    check(cpu.regs[10] == val & ~0xFF, "SB")
    check(cpu.regs[11] == val & MASK32, "SW negative offset")

    # Branches + JAL/JALR: sum 1..10 = 55, with a call
    #  0: li20 r1,0        sum
    #  4: li20 r2,1        i
    #  8: li20 r3,11       limit
    # 12: loop: add r1,r1,r2
    # 16: addi r2,r2,1
    # 20: blt r2,r3,loop   (-8)
    # 24: jal r31,+8       call double at 32
    # 28: ebreak           (appended by _run_words? no -- explicit below)
    # 32: add r1,r1,r1
    # 36: jalr r0,0(r31)
    cpu = F64(mem_size=1 << 20)
    cpu.load_program([
        enc_u("LI20", 1, 0), enc_u("LI20", 2, 1), enc_u("LI20", 3, 11),
        enc_alu_r("ADD", 1, 1, 2),
        enc_i("ADDI", 2, 2, 1),
        enc_b("BLT", 2, 3, -8),
        enc_j(31, 8),
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"]),
        enc_alu_r("ADD", 1, 1, 1),
        enc_i("JALR", 0, 31, 0),
    ])
    check(cpu.run() == "ebreak", "branch/call program runs")
    check(cpu.regs[1] == 110, "sum 1..10 doubled = 110")
    check(cpu.regs[31] == 28, "JAL link register")

    # All branch conditions, taken and not
    for name, x, y, taken in [
            ("BEQ", 5, 5, True), ("BEQ", 5, 6, False),
            ("BNE", 5, 6, True), ("BLT", -1, 1, True),
            ("BGE", -1, 1, False), ("BLTU", -1, 1, False),
            ("BGEU", -1, 1, True)]:
        cpu = _run_words([
            enc_u("LI20", 1, x & 0xFFFFF), enc_u("LI20", 2, y & 0xFFFFF),
            enc_b(name, 1, 2, 8),
            enc_i("ADDI", 3, 0, 1),           # skipped if taken
            enc_i("ADDI", 4, 0, 2),
        ])
        check((cpu.regs[3] == 0) == taken and cpu.regs[4] == 2,
              f"{name} {x},{y} taken={taken}")

    # CSR stub: write/read/set/clear, counters, read-only trap
    cpu = _run_words([
        enc_u("LI20", 1, 0x123),
        enc_i("CSRRW", 2, 1, CSR["sscratch"]),
        enc_i("CSRRS", 3, 0, CSR["sscratch"]),   # read-only use (rs1=r0)
        enc_i("CSRRSI", 4, 0x10, CSR["sscratch"]),
        enc_i("CSRRC", 5, 1, CSR["sscratch"]),
        enc_i("CSRRS", 6, 0, CSR["instret"]),
    ])
    check(cpu.regs[2] == 0 and cpu.regs[3] == 0x123, "CSRRW/CSRRS")
    check(cpu.regs[4] == 0x123 and cpu.regs[5] == 0x133, "CSRRSI old value")
    check(cpu.csrs["sscratch"] == 0x010, "CSRRC cleared bits")
    check(cpu.regs[6] > 0, "instret counter readable")

    # Traps: illegal (zero word, reserved opcode, FP stub), misaligned,
    # access fault, ecall, read-only CSR write, bad shift encoding
    def expect_trap(words, cause, label, poke=None):
        cpu = F64(mem_size=1 << 20)
        cpu.load_program(words)
        if poke:
            poke(cpu)
        try:
            cpu.run(max_steps=100)
        except Trap as t:
            check(t.cause == cause, f"{label} (cause {t.cause})")
            return t
        raise AssertionError(f"FAIL: {label} -- no trap")

    expect_trap([0], CAUSE["ILLEGAL"], "zero word illegal")
    expect_trap([(0x7F << 25)], CAUSE["ILLEGAL"], "reserved opcode illegal")
    expect_trap([enc_r("FP_R", 1, 2, 3, 0)], CAUSE["ILLEGAL"],
                "FP traps illegal while sstatus.FS = 0 (reset)")
    expect_trap([enc_r("V_R", 1, 2, 3, 0)], CAUSE["ILLEGAL"],
                "V_R is a stub -> illegal for now")
    expect_trap([enc_r("AMO", 1, 2, 3, 0)], CAUSE["ILLEGAL"],
                "AMO size code 0 illegal")
    expect_trap([enc_u("LI20", 1, 0x1002), enc_i("LD", 2, 1, 0)],
                CAUSE["MISALIGNED_LOAD"], "misaligned LD traps")
    expect_trap([enc_u("LI20", 1, 0x1001), enc_s("SW", 2, 1, 0)],
                CAUSE["MISALIGNED_STORE"], "misaligned SW traps")
    expect_trap([enc_u("LUI", 1, 0xFFFFF), enc_i("LD", 2, 1, 0)],
                CAUSE["LOAD_ACCESS"], "out-of-range LD traps")
    t = expect_trap([enc_i("SYSTEM", 0, 0, SYS_FUNCT["ECALL"])],
                    CAUSE["ECALL_S"], "ECALL traps with epc")
    check(t.epc == 0, "ECALL epc")
    expect_trap([enc_i("CSRRW", 1, 2, CSR["cycle"])],
                CAUSE["ILLEGAL"], "write to read-only CSR traps")
    expect_trap([enc_i("CSRRW", 1, 2, 0x777)],
                CAUSE["ILLEGAL"], "unknown CSR traps")
    expect_trap([(OP["SLLI"] << 25) | (1 << 20) | (2 << 15) | (1 << 10)],
                CAUSE["ILLEGAL"], "shift-imm reserved bits must be zero")
    expect_trap([enc_alu_r("CLZ", 1, 2, 3)],
                CAUSE["ILLEGAL"], "unary op with rs2!=0 traps")
    expect_trap([enc_u("LI20", 1, 6), enc_i("JALR", 0, 1, 0)],
                CAUSE["MISALIGNED_FETCH"], "jump to misaligned pc traps")

    # WFI/FENCE/PREFETCH/CACHE are model NOPs; NOP encoding is ADDI r0,r0,0
    cpu = _run_words([
        NOP,
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]),
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["FENCE"]),
        enc_i("PREFETCH", 1, 0, 64),
        enc_i("CACHE", 0, 0, 0),
        enc_i("ADDI", 1, 0, 42),
    ])
    check(cpu.regs[1] == 42, "hint/fence instructions are NOPs in model")
    check(NOP == 0x02000000, "NOP encoding")

    # ---- Stage 1: R3, UART, dispatch/ERET, PMP, interrupts, new CSRs ----
    cpu = _run_words([
        enc_u("LI20", 1, 100), enc_u("LI20", 2, 23), enc_u("LI20", 3, 1),
        enc_r3("ADDC", 4, 1, 2, 3),          # 100+23+1
        enc_r3("SUBB", 5, 1, 2, 3),          # 100-23-1
        enc_r3("MADD", 6, 1, 2, 3),          # 100*23+1
        enc_u("LI20", 3, 2),                 # carry/borrow use bit0 only
        enc_r3("ADDC", 7, 1, 2, 3),
    ])
    check(cpu.regs[4] == 124, "ADDC")
    check(cpu.regs[5] == 76, "SUBB")
    check(cpu.regs[6] == 2301, "MADD")
    check(cpu.regs[7] == 123, "ADDC uses rs3[0] only")
    expect_trap([(OP["ALU_R3"] << 25) | 3], CAUSE["ILLEGAL"],
                "ALU_R3 reserved funct illegal")

    # UART: TX capture, RX consume/empty, status bits, other MMIO faults
    cpu = F64(mem_size=1 << 20, uart_in=b"Hi")
    cpu.load_program([
        enc_u("LI20", 1, 0),                  # build UART base below
        enc_i("ADDI", 1, 0, 1), enc_i("SLLI", 1, 1, 28),   # 0x10000000
        enc_i("LBU", 2, 1, 8),                # status: RX ready + TX ready
        enc_i("LBU", 3, 1, 0),                # 'H', consumed
        enc_i("LBU", 4, 1, 0),                # 'i', consumed
        enc_i("LBU", 5, 1, 8),                # status: TX ready only
        enc_i("LBU", 6, 1, 0),                # empty RX reads 0
        enc_i("ADDI", 7, 0, 0x41), enc_s("SB", 7, 1, 0),
        enc_i("ADDI", 7, 0, 0x142), enc_s("SW", 7, 1, 0),  # low byte 'B'
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"]),
    ])
    check(cpu.run() == "ebreak", "UART program runs")
    check(cpu.regs[2] == 0b11 and cpu.regs[5] == 0b10, "UART status bits")
    check(cpu.regs[3] == 0x48 and cpu.regs[4] == 0x69, "UART RX consume")
    check(cpu.regs[6] == 0, "UART RX empty reads 0")
    check(bytes(cpu.uart_out) == b"AB", "UART TX capture, low byte stored")
    cpu.uart_in = [0x5A]                      # list queue also accepted
    check(cpu.read_mem(UART_DATA, 1) == 0x5A, "UART RX from list queue")
    expect_trap([enc_i("ADDI", 1, 0, 1), enc_i("SLLI", 1, 1, 28),
                 enc_i("LBU", 2, 1, 4)],
                CAUSE["LOAD_ACCESS"], "other MMIO load faults")
    expect_trap([enc_i("ADDI", 1, 0, 1), enc_i("SLLI", 1, 1, 28),
                 enc_s("SB", 2, 1, 8)],
                CAUSE["STORE_ACCESS"], "UART status store faults")

    # Trap dispatch + ERET round trip through U mode.  PMP region 0 is a
    # NAPOT RWX window over 0..16MiB so U-mode fetch/data are allowed.
    #  0: set pmpaddr0/pmpcfg0, stvec=handler, sepc=user, SPP=1, eret
    #  user: addi a0,a0,7 ; ecall ; (return here) ebreak
    #  handler: record scause, sepc += 4, eret
    handler = 0x100
    prog = [NOP] * (handler // 4 + 16)
    prog[0] = enc_u("LI20", 1, 0x1FFFFF)      # NAPOT 16MiB at 0
    prog[1] = enc_i("CSRRW", 0, 1, CSR["pmpaddr0"])
    prog[2] = enc_i("ADDI", 1, 0, (3 << 3) | 0b111)   # NAPOT, R|W|X
    prog[3] = enc_i("CSRRW", 0, 1, CSR["pmpcfg0"])
    prog[4] = enc_u("LI20", 1, handler)
    prog[5] = enc_i("CSRRW", 0, 1, CSR["stvec"])
    prog[6] = enc_u("LI20", 1, 0x80)          # user code at 0x80
    prog[7] = enc_i("CSRRW", 0, 1, CSR["sepc"])
    prog[8] = enc_i("ADDI", 1, 0, SSTATUS["SPP"])     # SPP=1 -> U
    prog[9] = enc_i("CSRRW", 0, 1, CSR["sstatus"])
    prog[10] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    prog[0x80 // 4] = enc_i("ADDI", 10, 10, 7)
    prog[0x80 // 4 + 1] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ECALL"])
    prog[0x80 // 4 + 2] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    h = handler // 4
    prog[h] = enc_i("CSRRS", 20, 0, CSR["scause"])
    prog[h + 1] = enc_i("CSRRS", 21, 0, CSR["sepc"])
    prog[h + 2] = enc_i("ADDI", 21, 21, 4)
    prog[h + 3] = enc_i("CSRRW", 0, 21, CSR["sepc"])
    prog[h + 4] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(prog)
    # EBREAK in U with stvec set would dispatch; make the final ebreak
    # halt by clearing stvec in the handler is complex -- instead run
    # bounded steps and inspect state after the round trip.
    for _ in range(40):
        cpu.step()
        if cpu.pc == 0x80 + 8 and cpu.mode == "U":
            break
    check(cpu.regs[10] == 7, "ERET to U, ECALL dispatched, returned")
    check(cpu.regs[20] == CAUSE["ECALL_U"], "scause = ECALL from U")
    check(cpu.mode == "U", "ERET restored U mode (SPP=1)")

    # EBREAK with dispatch on but stvec==0 still halts/raises.
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program([enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])])
    check(cpu.run() == "ebreak", "EBREAK, dispatch on, stvec=0 halts")

    # Vectored dispatch: illegal at 0 -> handler at base+4*2.
    prog = [NOP] * 0x40
    prog[0] = enc_u("LI20", 1, 0x81)          # base 0x80, vectored
    prog[1] = enc_i("CSRRW", 0, 1, CSR["stvec"])
    prog[2] = 0                               # illegal word
    prog[(0x80 + 8) // 4] = enc_i("ADDI", 10, 0, 99)
    prog[(0x80 + 8) // 4 + 1] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    # EBREAK would dispatch to base+12; point that at a second ebreak
    # with stvec cleared first.
    prog[(0x80 + 12) // 4] = enc_i("CSRRW", 0, 0, CSR["stvec"])
    prog[(0x80 + 12) // 4 + 1] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(prog)
    check(cpu.run() == "ebreak" and cpu.regs[10] == 99,
          "vectored stvec dispatch base+4*cause")
    check(cpu.csrs["scause"] == CAUSE["ILLEGAL"], "scause from illegal")

    # PMP: U-mode no-match faults; locked region denies S; lock is sticky.
    cpu = F64(mem_size=1 << 20)
    cpu.mode = "U"
    cpu.load_program([NOP])
    try:
        cpu.step(); check(False, "U fetch with no PMP match faults")
    except Trap as t:
        check(t.cause == CAUSE["FETCH_ACCESS"], "U no-match fetch fault")
    cpu = F64(mem_size=1 << 20)
    cpu.load_program([
        enc_u("LI20", 1, 0x1FFFFF),
        enc_i("CSRRW", 0, 1, CSR["pmpaddr0"]),
        # locked NAPOT, R|X but no W: S-mode store must fault
        enc_i("ADDI", 1, 0, 0x80 | (3 << 3) | 0b101),
        enc_i("CSRRW", 0, 1, CSR["pmpcfg0"]),
        enc_i("ADDI", 1, 0, 0),               # try to unlock/clear cfg
        enc_i("CSRRW", 0, 1, CSR["pmpcfg0"]), # ignored (locked)
        enc_i("CSRRS", 10, 0, CSR["pmpcfg0"]),
        enc_u("LI20", 2, 0x2000),
        enc_s("SD", 0, 2, 0),                 # denied by locked region
    ])
    try:
        cpu.run(max_steps=100); check(False, "locked PMP denies S store")
    except Trap as t:
        check(t.cause == CAUSE["STORE_ACCESS"], "locked PMP store fault")
    check(cpu.regs[10] & 0xFF == (0x80 | (3 << 3) | 0b101),
          "locked pmpcfg write ignored")
    # TOR region: [0, 0x2000) RWX for U; store at 0x2000 faults (no match).
    cpu = F64(mem_size=1 << 20)
    cpu.load_program([
        enc_u("LI20", 1, 0x2000 >> 2),
        enc_i("CSRRW", 0, 1, CSR["pmpaddr0"]),
        enc_i("ADDI", 1, 0, (1 << 3) | 0b111),        # TOR RWX
        enc_i("CSRRW", 0, 1, CSR["pmpcfg0"]),
    ])
    cpu.run(max_steps=4)
    cpu.mode = "U"; cpu.pc = 0x2000
    cpu.mem[0x2000:0x2004] = NOP.to_bytes(4, "little")
    try:
        cpu.step(); check(False, "TOR boundary fetch faults in U")
    except Trap as t:
        check(t.cause == CAUSE["FETCH_ACCESS"], "TOR hi bound exclusive")

    # Interrupts: timer (time>=stimecmp) and priority SE>ST>SS, sip bits.
    prog = [NOP] * 0x60
    prog[0] = enc_u("LI20", 1, 0x100)
    prog[1] = enc_i("CSRRW", 0, 1, CSR["stvec"])
    prog[2] = enc_i("ADDI", 1, 0, 3)
    prog[3] = enc_i("CSRRW", 0, 1, CSR["stimecmp"])   # fires soon
    prog[4] = enc_i("ADDI", 1, 0, 1 << IRQ["ST"])
    # sie value 32 does not fit ADDI? it does (imm15).
    prog[5] = enc_i("CSRRW", 0, 1, CSR["sie"])
    prog[6] = enc_i("ADDI", 1, 0, SSTATUS["SIE"])
    prog[7] = enc_i("CSRRW", 0, 1, CSR["sstatus"])
    prog[8] = enc_i("ADDI", 10, 0, 1)         # interrupted before/around here
    prog[9] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    h = 0x100 // 4
    prog[h] = enc_i("CSRRS", 20, 0, CSR["scause"])
    prog[h + 1] = enc_u("LI20", 1, 0x7FFFF)   # push stimecmp far away
    prog[h + 2] = enc_i("CSRRW", 0, 1, CSR["stimecmp"])
    prog[h + 3] = enc_i("CSRRW", 0, 0, CSR["stvec"])  # final ebreak halts
    prog[h + 4] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    check(cpu.csrs["stimecmp"] == MASK64, "stimecmp resets to 2^64-1")
    cpu.load_program(prog)
    check(cpu.run(max_steps=200) == "ebreak", "timer interrupt program halts")
    check(cpu.regs[20] == (1 << 63) | IRQ["ST"], "timer cause (1<<63)|5")
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.pending_interrupts = {"SS", "timer", "external"}
    check(cpu._sip_read() == IRQ_MASK, "sip ORs hardware pending")
    cpu.csrs["sie"] = IRQ_MASK
    cpu.csrs["sstatus"] = SSTATUS["SIE"]
    cpu.csrs["stvec"] = 0x100
    cpu.step()
    check(cpu.csrs["scause"] == (1 << 63) | IRQ["SE"],
          "interrupt priority SE>ST>SS")
    check(cpu.csrs["sepc"] == BOOTROM_BASE, "interrupt sepc = reset pc")
    # sip software write: only SS sticks.
    cpu = _run_words([
        enc_u("LI20", 1, IRQ_MASK),
        enc_i("CSRRW", 0, 1, CSR["sip"]),
        enc_i("CSRRS", 10, 0, CSR["sip"]),
    ])
    check(cpu.regs[10] == (1 << IRQ["SS"]), "sip writable bit is SS only")

    # New CSRs: sarch read-only, U-mode CSR rules, CFREEZE.
    cpu = _run_words([enc_i("CSRRS", 10, 0, CSR["sarch"]),
                      enc_i("CSRRS", 11, 0, CSR["hartid"])])
    check(cpu.regs[10] == SARCH,
          "sarch reports FP+SIMD+atomics+paging, VLEN 16")
    check(cpu.regs[11] == 0, "hartid=0")
    expect_trap([enc_i("CSRRW", 1, 2, CSR["sarch"])],
                CAUSE["ILLEGAL"], "sarch is read-only")
    # Perf counters (#38): present, read zero in the model,
    # read-only.  Boundary CSR numbers 0xC03/0xC0A included.
    cpu = _run_words([enc_i("CSRRS", 10 + i, 0, 0xC03 + i)
                      for i in range(8)])
    check(all(cpu.regs[10 + i] == 0 for i in range(8)),
          "perf counters read zero in golden model")
    expect_trap([enc_i("CSRRW", 1, 2, CSR["perf_rob_full"])],
                CAUSE["ILLEGAL"], "perf_rob_full is read-only")
    expect_trap([enc_i("CSRRW", 1, 2, CSR["perf_slow_busy"])],
                CAUSE["ILLEGAL"], "perf_slow_busy is read-only")
    expect_trap([enc_i("CSRRS", 1, 0, 0xC0B)],
                CAUSE["ILLEGAL"], "CSR 0xC0B unknown (above perf range)")
    cpu = F64(mem_size=1 << 20)
    cpu.mode = "U"
    cpu.load_program([enc_i("CSRRS", 10, 0, CSR["sstatus"])])
    cpu.mem[0:4] = cpu.mem[0:4]  # (fetch PMP would fault first in U)
    cpu.csrs["pmpaddr0"] = 0x1FFFFF
    cpu.csrs["pmpcfg0"] = (3 << 3) | 0b111
    try:
        cpu.step(); check(False, "U-mode sstatus access traps")
    except Trap as t:
        check(t.cause == CAUSE["ILLEGAL"], "U-mode s* CSR illegal")
    cpu = _run_words([
        enc_i("ADDI", 1, 0, SSTATUS["CFREEZE"]),
        enc_i("CSRRW", 0, 1, CSR["sstatus"]),
        enc_i("CSRRS", 10, 0, CSR["time"]),
        NOP, NOP, NOP,
        enc_i("CSRRS", 11, 0, CSR["time"]),
        enc_i("CSRRS", 12, 0, CSR["cycle"]),
        enc_i("CSRRW", 0, 0, CSR["sstatus"]),  # unfreeze
        NOP, NOP,
        enc_i("CSRRS", 13, 0, CSR["time"]),
    ])
    check(cpu.regs[10] == cpu.regs[11] == cpu.regs[12],
          "CFREEZE freezes cycle/time")
    check(cpu.regs[13] > cpu.regs[11], "counters resume after CFREEZE clear")

    # ---- Stage 4a: scalar FP -------------------------------------------
    import random as _random
    import struct as _struct

    def d2b(x):
        return _struct.unpack("<Q", _struct.pack("<d", x))[0]

    def s2b(x):
        return _struct.unpack("<I", _struct.pack("<f", x))[0]

    def fp_run(words, vregs=None, fcsr=0, mem=None):
        cpu = F64(mem_size=1 << 20)
        cpu.csrs["sstatus"] = SSTATUS["FS"]       # FS = Initial (1)
        cpu.csrs["fcsr"] = fcsr
        for i, v in (vregs or {}).items():
            cpu.vregs[i] = v
        cpu.load_program(words
                         + [enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])])
        if mem:
            for addr, val, size in mem:
                cpu.mem[addr:addr + size] = val.to_bytes(size, "little")
        assert cpu.run() == "ebreak"
        return cpu

    # Basic f64 arithmetic, exact results, FS goes Dirty.
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 2),
                  enc_fp_r("FMUL", 4, 1, 2),
                  enc_fp_r("FSUB", 5, 2, 1),
                  enc_fp_r("FDIV", 6, 2, 1),
                  enc_fp_r("FSQRT", 7, 2, 0)],
                 {1: d2b(1.5), 2: d2b(2.25)})
    check(cpu.vregs[3] == d2b(3.75), "FADD.D 1.5+2.25")
    check(cpu.vregs[4] == d2b(3.375), "FMUL.D 1.5*2.25")
    check(cpu.vregs[5] == d2b(0.75), "FSUB.D 2.25-1.5")
    check(cpu.vregs[6] == d2b(1.5), "FDIV.D 2.25/1.5")
    check(cpu.vregs[7] == d2b(1.5), "FSQRT.D 2.25")
    check(cpu.csrs["fcsr"] == 0, "exact FP ops set no flags")
    check(cpu.csrs["sstatus"] & SSTATUS["FS"] == SSTATUS["FS"],
          "FP instruction sets FS Dirty")

    # Rounding modes on an exact tie: 1 + 2**-53.
    tie = {1: d2b(1.0), 2: d2b(2.0 ** -53)}
    for rm, want in (("RNE", d2b(1.0)), ("RMM", d2b(1.0) + 1),
                     ("RTZ", d2b(1.0)), ("RUP", d2b(1.0) + 1),
                     ("RDN", d2b(1.0))):
        cpu = fp_run([enc_fp_r("FADD", 3, 1, 2, rm=rm)], tie)
        check(cpu.vregs[3] == want, f"FADD.D tie rounding {rm}")
        check(cpu.csrs["fcsr"] == FP_FLAG["NX"], f"tie {rm} sets NX")
    # Dynamic rounding from fcsr (RUP), static field overrides it.
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 2)], tie, fcsr=3 << 5)
    check(cpu.vregs[3] == d2b(1.0) + 1, "dynamic rounding from fcsr")
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 2, rm="RTZ")], tie,
                 fcsr=3 << 5)
    check(cpu.vregs[3] == d2b(1.0), "static rounding overrides fcsr")

    # Invalid / divide-by-zero / canonical NaN.
    cpu = fp_run([enc_fp_r("FDIV", 3, 1, 2),
                  enc_fp_r("FDIV", 4, 2, 2),
                  enc_fp_r("FSQRT", 5, 6, 0),
                  enc_fp_r("FMUL", 7, 8, 2)],
                 {1: d2b(1.0), 2: 0, 6: d2b(-1.0),
                  8: 0x7FF0000000000000})
    check(cpu.vregs[3] == 0x7FF0000000000000, "1/0 = +inf")
    check(cpu.vregs[4] == 0x7FF8000000000000, "0/0 = canonical qNaN")
    check(cpu.vregs[5] == 0x7FF8000000000000, "sqrt(-1) = canonical qNaN")
    check(cpu.vregs[7] == 0x7FF8000000000000, "inf*0 = canonical qNaN")
    check(cpu.csrs["fcsr"] == FP_FLAG["DZ"] | FP_FLAG["NV"],
          "DZ and NV flags accumulate")

    # Subnormals exact by default; underflow tininess after rounding;
    # FTZ flushes inputs and outputs only when opted in.
    minsub = 1
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 1)], {1: minsub})
    check(cpu.vregs[3] == 2 and cpu.csrs["fcsr"] == 0,
          "subnormal + subnormal exact, no flags")
    cpu = fp_run([enc_fp_r("FDIV", 3, 1, 2)], {1: minsub, 2: d2b(2.0)})
    check(cpu.vregs[3] == 0
          and cpu.csrs["fcsr"] == FP_FLAG["UF"] | FP_FLAG["NX"],
          "minsub/2 rounds to zero, UF|NX")
    cpu = fp_run([enc_fp_r("FDIV", 3, 1, 2, rm="RUP")],
                 {1: minsub, 2: d2b(2.0)})
    check(cpu.vregs[3] == minsub
          and cpu.csrs["fcsr"] == FP_FLAG["UF"] | FP_FLAG["NX"],
          "minsub/2 RUP rounds to minsub, UF|NX")
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 1)], {1: minsub},
                 fcsr=1 << 8)
    check(cpu.vregs[3] == 0 and cpu.csrs["fcsr"] == (1 << 8),
          "FTZ flushes subnormal inputs to zero")
    cpu = fp_run([enc_fp_r("FDIV", 3, 1, 2)],
                 {1: 0x0010000000000000, 2: d2b(2.0)}, fcsr=1 << 8)
    check(cpu.vregs[3] == 0
          and cpu.csrs["fcsr"] == (1 << 8) | FP_FLAG["UF"]
          | FP_FLAG["NX"], "FTZ flushes subnormal output, UF|NX")

    # Overflow: RNE to inf, RTZ to largest finite, OF|NX either way.
    maxfin = 0x7FEFFFFFFFFFFFFF
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 1)], {1: maxfin})
    check(cpu.vregs[3] == 0x7FF0000000000000
          and cpu.csrs["fcsr"] == FP_FLAG["OF"] | FP_FLAG["NX"],
          "overflow RNE -> inf, OF|NX")
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 1, rm="RTZ")], {1: maxfin})
    check(cpu.vregs[3] == maxfin
          and cpu.csrs["fcsr"] == FP_FLAG["OF"] | FP_FLAG["NX"],
          "overflow RTZ -> max finite, OF|NX")

    # FMA family, exact single rounding, invalid product.
    cpu = fp_run([enc_fp_r3("FMADD", 4, 1, 2, 3),
                  enc_fp_r3("FMSUB", 5, 1, 2, 3),
                  enc_fp_r3("FNMADD", 6, 1, 2, 3),
                  enc_fp_r3("FNMSUB", 7, 1, 2, 3)],
                 {1: d2b(1.5), 2: d2b(2.0), 3: d2b(0.25)})
    check(cpu.vregs[4] == d2b(3.25), "FMADD 1.5*2+0.25")
    check(cpu.vregs[5] == d2b(2.75), "FMSUB 1.5*2-0.25")
    check(cpu.vregs[6] == d2b(-2.75), "FNMADD -(1.5*2)+0.25")
    check(cpu.vregs[7] == d2b(-3.25), "FNMSUB -(1.5*2)-0.25")
    # (1+2**-52)*1 - 2**-54 = 1 + 3*2**-54 exactly, which rounds
    # up to 1+2**-52 with NX: the addend is not pre-rounded.
    cpu = fp_run([enc_fp_r3("FMSUB", 4, 1, 2, 3)],
                 {1: d2b(1.0) + 1, 2: d2b(1.0), 3: d2b(2.0 ** -54)})
    check(cpu.vregs[4] == d2b(1.0) + 1
          and cpu.csrs["fcsr"] == FP_FLAG["NX"],
          "FMA single rounding (inexact, rounds up)")

    # f32 NaN-boxing, unboxed operand reads as canonical qNaN.
    cpu = fp_run([enc_fp_r("FADD", 3, 1, 2, fmt="S"),
                  enc_fp_r("FADD", 4, 5, 2, fmt="S")],
                 {1: _fp_box(0, s2b(1.5)), 2: _fp_box(0, s2b(2.25)),
                  5: s2b(1.5)})          # not boxed: upper bits zero
    check(cpu.vregs[3] == _fp_box(0, s2b(3.75)), "FADD.S NaN-boxed")
    check(cpu.vregs[4] == _fp_box(0, 0x7FC00000),
          "unboxed f32 operand reads as canonical qNaN")

    # Conversions: saturating, NaN, rounding, int->fp.
    cpu = fp_run([enc_fp_mv("FCVT.L.D", 10, 1),
                  enc_fp_mv("FCVT.L.D", 11, 2),
                  enc_fp_mv("FCVT.W.D", 12, 3),
                  enc_fp_mv("FCVT.LU.D", 13, 4),
                  enc_fp_mv("FCVT.D.L", 5, 14),
                  enc_fp_mv("FCVT.S.D", 6, 1),
                  enc_fp_mv("FCVT.D.S", 7, 6)],
                 {1: d2b(1e300), 2: 0x7FF8000000000000, 3: d2b(-2.5),
                  4: d2b(-1.0)})
    cpu.regs[14] = 0                   # (set after run; see below)
    check(cpu.regs[10] == (1 << 63) - 1, "FCVT.L.D saturates high")
    check(cpu.regs[11] == (1 << 63) - 1, "FCVT.L.D NaN -> max")
    check(cpu.regs[12] == (-2) & MASK64, "FCVT.W.D -2.5 RNE ties-even")
    check(cpu.regs[13] == 0, "FCVT.LU.D -1 saturates low")
    check(cpu.csrs["fcsr"] == FP_FLAG["NV"] | FP_FLAG["NX"]
          | FP_FLAG["OF"], "conversion NV/NX/OF flags")
    check(cpu.vregs[6] == _fp_box(0, 0x7F800000),
          "FCVT.S.D 1e300 overflows to f32 inf")
    cpu = fp_run([enc_u("LI20", 14, -12345),
                  enc_fp_mv("FCVT.D.L", 5, 14),
                  enc_fp_mv("FCVT.S.W", 6, 14)])
    check(cpu.vregs[5] == d2b(-12345.0), "FCVT.D.L")
    check(cpu.vregs[6] == _fp_box(0, s2b(-12345.0)), "FCVT.S.W")

    # Compare / min / max / sign-inject / class / bit moves.
    cpu = fp_run([enc_fp_r("FEQ", 10, 1, 2),
                  enc_fp_r("FLT", 11, 1, 2),
                  enc_fp_r("FLE", 12, 2, 1),
                  enc_fp_r("FMIN", 3, 4, 5),
                  enc_fp_r("FMAX", 6, 4, 5),
                  enc_fp_r("FSGNJN", 7, 1, 2),
                  enc_fp_mv("FCLASS.D", 13, 4),
                  enc_fp_mv("FMV.X.D", 14, 1),
                  enc_fp_mv("FMV.D.X", 8, 14),
                  enc_fp_mv("FMV.X.W", 15, 9)],
                 {1: d2b(1.5), 2: d2b(-2.5), 4: 1 << 63, 5: 0,
                  9: _fp_box(0, 0xBF800000)})
    check(cpu.regs[10] == 0 and cpu.regs[11] == 0
          and cpu.regs[12] == 1, "FEQ/FLT/FLE")
    check(cpu.vregs[3] == 1 << 63, "FMIN(-0,+0) = -0")
    check(cpu.vregs[6] == 0, "FMAX(-0,+0) = +0")
    check(cpu.vregs[7] == d2b(1.5), "FSGNJN flips sign bit")
    check(cpu.regs[13] == 1 << 3, "FCLASS.D -0")
    check(cpu.regs[14] == d2b(1.5) and cpu.vregs[8] == d2b(1.5),
          "FMV.X.D / FMV.D.X round trip")
    check(cpu.regs[15] == (-1082130432) & MASK64,
          "FMV.X.W sign-extends")

    # FP loads/stores and addressing traps.
    cpu = fp_run([enc_u("LI20", 10, 0x4000),
                  enc_i("FLD", 1, 10, 0),
                  enc_i("FLW", 2, 10, 8),
                  enc_s("FSD", 1, 10, 16),
                  enc_s("FSW", 2, 10, 24)],
                 mem=[(0x4000, d2b(3.25), 8), (0x4008, s2b(-0.5), 4)])
    check(cpu.vregs[1] == d2b(3.25), "FLD")
    check(cpu.vregs[2] == _fp_box(0, s2b(-0.5)), "FLW NaN-boxes")
    check(int.from_bytes(cpu.mem[0x4010:0x4018], "little") == d2b(3.25),
          "FSD stores low 64 bits")
    check(int.from_bytes(cpu.mem[0x4018:0x401C], "little") == s2b(-0.5),
          "FSW stores low 32 bits")
    expect_trap([enc_u("LI20", 1, SSTATUS["FS"]),
                 enc_i("CSRRW", 0, 1, CSR["sstatus"]),
                 enc_u("LI20", 10, 0x4004),
                 enc_i("FLD", 1, 10, 0)],
                CAUSE["MISALIGNED_LOAD"], "misaligned FLD traps")
    expect_trap([enc_i("CSRRS", 10, 0, CSR["fcsr"])],
                CAUSE["ILLEGAL"], "fcsr access traps while FS = 0")

    # Random cross-check vs Python float (f64 RNE) and struct f32.
    # Python's float arithmetic is IEEE binary64 RNE on this
    # platform, an independent oracle for the basic operations.
    rng = _random.Random(0xF64)
    def rand_finite(fmt):
        while True:
            bits = rng.getrandbits(64 if fmt else 32)
            p, emin, emax, bias, nbits = _FP_FMT[fmt]
            efield = (bits >> (p - 1)) & ((1 << (nbits - p)) - 1)
            if efield not in (0, (1 << (nbits - p)) - 1):
                return bits
    for trial in range(240):
        fmt = trial % 2
        ab, bb = rand_finite(fmt), rand_finite(fmt)
        name = ("FADD", "FSUB", "FMUL", "FDIV")[trial % 4]
        cpu = fp_run([enc_fp_r(name, 3, 1, 2,
                               fmt="D" if fmt else "S")],
                     {1: _fp_box(fmt, ab), 2: _fp_box(fmt, bb)})
        if fmt:
            x = _struct.unpack("<d", _struct.pack("<Q", ab))[0]
            y = _struct.unpack("<d", _struct.pack("<Q", bb))[0]
            want = {"FADD": x + y, "FSUB": x - y,
                    "FMUL": x * y, "FDIV": x / y}[name]
            want_bits = d2b(want)
            got = cpu.vregs[3]
        else:
            x = _struct.unpack("<f", _struct.pack("<I", ab))[0]
            y = _struct.unpack("<f", _struct.pack("<I", bb))[0]
            want = {"FADD": x + y, "FSUB": x - y,
                    "FMUL": x * y, "FDIV": x / y}[name]
            try:
                want_bits = _fp_box(0, s2b(want))
            except OverflowError:      # rounds to f32 infinity
                want_bits = _fp_box(0, 0x7F800000
                                    | (0x80000000 if want < 0 else 0))
            got = cpu.vregs[3]
        check(got == want_bits,
              f"random {name}.{'D' if fmt else 'S'} #{trial}")

    # ---- Stage 4b: 128-bit SIMD ----------------------------------------
    def vec_run(words, vregs=None, kregs=None, sstatus=None, mem=None):
        cpu = F64(mem_size=1 << 20)
        cpu.csrs["sstatus"] = (SSTATUS["FS"] | SSTATUS["VS"]) \
            if sstatus is None else sstatus
        for i, v in (vregs or {}).items():
            cpu.vregs[i] = v & MASK128
        for i, v in (kregs or {}).items():
            cpu.kregs[i] = v & 0xFFFF
        cpu.load_program(words
                         + [enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])])
        if mem:
            for addr, val in mem:
                cpu.mem[addr:addr + 16] = val.to_bytes(16, "little")
        assert cpu.run() == "ebreak"
        return cpu

    def pack_lanes(vals, bits):
        out = 0
        for i, v in enumerate(vals):
            out |= (v & ((1 << bits) - 1)) << (i * bits)
        return out

    # Lane arithmetic at every integer width + shifts + logic.
    cpu = vec_run([
        enc_v("V_R", "VADD", 3, 1, 2, width="I8"),
        enc_v("V_R", "VSUB", 4, 1, 2, width="I16"),
        enc_v("V_R", "VMUL", 5, 1, 2, width="I32"),
        enc_v("V_R", "VMIN", 6, 1, 2, width="I64"),
        enc_v("V_R", "VMAX", 7, 1, 2, width="I8"),
        enc_v("V_R", "VSLL", 8, 1, 2, width="I32"),
        enc_v("V_R", "VSRA", 9, 1, 2, width="I16"),
        enc_v("V_R", "VSRL", 10, 1, 2, width="I64"),
        enc_v("V_R", "VAND", 11, 1, 2, width="I64"),
        enc_v("V_R", "VXOR", 12, 1, 2, width="I64"),
    ], {1: pack_lanes([100, -5, 127, -128] * 4, 8),
        2: pack_lanes([50, 5, 1, -1] * 4, 8)})
    check(cpu.vregs[3] == pack_lanes([150, 0, 128, -129] * 4, 8),
          "VADD.I8 wraps per lane")
    check(cpu.vregs[7] == pack_lanes([100, 5, 127, -1] * 4, 8),
          "VMAX.I8 signed")
    check(cpu.csrs["sstatus"] & SSTATUS["VS"] == SSTATUS["VS"],
          "vector instruction sets VS Dirty")
    cpu = vec_run([enc_v("V_R", "VSLL", 3, 1, 2, width="I8"),
                   enc_v("V_R", "VSRA", 4, 1, 2, width="I8")],
                  {1: pack_lanes([-16] * 16, 8),
                   2: pack_lanes([10] * 16, 8)})   # shift 10 & 7 = 2
    check(cpu.vregs[3] == pack_lanes([-64] * 16, 8),
          "VSLL.I8 shift amount masked to lane width")
    check(cpu.vregs[4] == pack_lanes([-4] * 16, 8), "VSRA.I8")

    # Saturating / widening / narrowing / abs / not / zip / unzip.
    cpu = vec_run([
        enc_v("V_R2", "VADD_SAT", 3, 1, 2, width="I8"),
        enc_v("V_R2", "VSUB_SAT", 4, 1, 2, width="I16"),
        enc_v("V_R2", "VMUL_WIDE", 5, 1, 2, width="I8"),
        enc_v("V_R2", "VMUL_WIDE", 6, 1, 2, width="I16"),
        enc_v("V_R2", "VABS", 7, 1, 0, width="I8"),
        enc_v("V_R2", "VNOT", 8, 1, 0, width="I64"),
        enc_v("V_R2", "VINTERLEAVE", 9, 1, 2, width="I16"),
        enc_v("V_R2", "VDEINTERLEAVE", 10, 1, 0, width="I16"),
    ], {1: pack_lanes([100, -100, 127, -128] * 4, 8),
        2: pack_lanes([100, -100, 2, -2] * 4, 8)})
    check(cpu.vregs[3] == pack_lanes([127, -128, 127, -128] * 4, 8),
          "VADD_SAT.I8 clamps")
    check(cpu.vregs[5] == pack_lanes(
        [10000, 10000, 254, 256, 10000, 10000, 254, 256], 16),
        "VMUL_WIDE.I8 low half widens")
    check(cpu.vregs[7] == pack_lanes([100, 100, 127, -128] * 4, 8),
          "VABS.I8 INT_MIN stays INT_MIN")
    a16 = [pack_lanes([100, -100, 127, -128] * 4, 8) >> (16 * i)
           & 0xFFFF for i in range(8)]
    b16 = [pack_lanes([100, -100, 2, -2] * 4, 8) >> (16 * i)
           & 0xFFFF for i in range(8)]
    check(cpu.vregs[9] == pack_lanes(
        [a16[0], b16[0], a16[1], b16[1], a16[2], b16[2], a16[3],
         b16[3]], 16), "VINTERLEAVE.I16 low halves")
    check(cpu.vregs[10] == pack_lanes(
        [a16[0], a16[2], a16[4], a16[6], a16[1], a16[3], a16[5],
         a16[7]], 16), "VDEINTERLEAVE.I16 even/odd")
    cpu = vec_run([enc_v("V_R2", "VQMOVN", 3, 1, 2, width="I8")],
                  {1: pack_lanes([1000, -1000, 30000, 127], 32),
                   2: pack_lanes([3, 3, 8, 0], 32),
                   3: pack_lanes([0xAB] * 16, 8)})
    # (1000+4)>>3=125, (-1000+4)>>3=-125 (floor), (30000+128)>>8=117,
    # 127>>0=127; upper bytes undisturbed.
    check(cpu.vregs[3] == pack_lanes(
        [125, -125, 117, 127] + [0xAB] * 12, 8),
        "VQMOVN rounding shift + clamp, upper bytes undisturbed")

    # VDOT / VDOT_U8S8 accumulation (the inference instruction).
    cpu = vec_run([
        enc_v("V_R", "VDOT", 3, 1, 2, width="I32"),
        enc_v("V_R", "VDOT", 3, 1, 2, width="I32"),
        enc_v("V_R2", "VDOT_U8S8", 4, 1, 2, width="I32"),
    ], {1: pack_lanes([1, 2, 3, 4] * 4, 8),
        2: pack_lanes([10, -10, 10, -10] * 4, 8),
        3: pack_lanes([100, 200, 300, 400], 32)})
    # per i32 lane: 10-20+30-40 = -20, twice, plus seed.
    check(cpu.vregs[3] == pack_lanes([60, 160, 260, 360], 32),
          "VDOT.S8 accumulates into vd")
    check(cpu.vregs[4] == pack_lanes([-20] * 4, 32),
          "VDOT.U8S8 unsigned activations")
    cpu = vec_run([enc_v("V_R2", "VDOT_U8S8", 3, 1, 2, width="I32")],
                  {1: pack_lanes([255] * 16, 8),
                   2: pack_lanes([-1] * 16, 8)})
    check(cpu.vregs[3] == pack_lanes([-1020] * 4, 32),
          "VDOT.U8S8 255 x -1 x 4")

    # Shuffle, broadcast, splat, shift-immediate.
    cpu = vec_run([
        enc_v("V_R", "VSHUFFLE", 3, 1, 2, width="I8"),
        enc_vbcast(4, 10, kind="GPR", width="I16"),
        enc_vbcast(5, 1, kind="ELEM", width="I32", index=2),
        enc_vbcast(6, 1, kind="FP", width="F32"),
        enc_vi("VSPLAT", 7, 0, 29, width="I8"),     # imm5 -3
        enc_vi("VSLL_I", 8, 1, 4, width="I16"),
        enc_vi("VSRA_I", 9, 1, 2, width="I32"),
    ], {1: pack_lanes(list(range(16)), 8),
        2: pack_lanes(list(range(15, -1, -1)), 8)})
    cpu.regs[10] = 0      # GPR was 0 at run time; redo below
    check(cpu.vregs[3] == pack_lanes(list(range(15, -1, -1)), 8),
          "VSHUFFLE byte permute")
    check(cpu.vregs[5] == pack_lanes([0x0B0A0908] * 4, 32),
          "VBCAST element")
    check(cpu.vregs[7] == pack_lanes([-3] * 16, 8), "VSPLAT.I8 -3")
    cpu = vec_run([enc_u("LI20", 10, -12345 & 0xFFFFF),
                   enc_vbcast(4, 10, kind="GPR", width="I16")])
    check(cpu.vregs[4] == pack_lanes([-12345] * 8, 16),
          "VBCAST GPR low bits")

    # Masked execution: undisturbed lanes, compare-to-mask, k logic.
    cpu = vec_run([
        enc_v("V_R", "VCMP_LT", 1, 1, 2, width="I8"),   # -> k1
        enc_v("V_R", "VADD", 3, 1, 2, width="I8", mask=1),
        enc_k("KNOT", 2, 1),
        enc_k("KAND", 3, 1, 2),
        enc_k("KMOV_X_K", 10, 1),
        enc_u("LI20", 11, 0x0F0F),
        enc_k("KMOV_K_X", 4, 11),
        enc_k("KOR", 5, 4, 1),
        enc_k("KXOR", 6, 5, 5),
        enc_v("V_R", "VCMP_EQ", 0, 1, 1, width="I8"),   # k0: discard
    ], {1: pack_lanes([1, 5, 3, 9] * 4, 8),
        2: pack_lanes([2, 5, 4, 0] * 4, 8),
        3: pack_lanes([0x77] * 16, 8)})
    check(cpu.kregs[1] == 0b0101_0101_0101_0101, "VCMP_LT.I8 to k1")
    check(cpu.vregs[3] == pack_lanes(
        [3, 0x77, 7, 0x77] * 4, 8), "masked VADD undisturbed lanes")
    check(cpu.kregs[2] == (~0b0101_0101_0101_0101) & 0xFFFF, "KNOT")
    check(cpu.kregs[3] == 0 and cpu.regs[10] == cpu.kregs[1],
          "KAND / KMOV.X.K")
    check(cpu.kregs[4] == 0x0F0F and cpu.kregs[6] == 0,
          "KMOV.K.X / KOR / KXOR")
    check(cpu.kregs[0] == 0xFFFF, "k0 hardwired all-ones")

    # FP SIMD: VADD.F32, VFMA.F64 accumulate, VCMP.F32, flags.
    cpu = vec_run([
        enc_v("V_R", "VADD", 3, 1, 2, width="F32"),
        enc_v("V_R", "VFMA", 4, 1, 2, width="F32"),
        enc_v("V_R", "VMUL", 5, 6, 7, width="F64"),
        enc_v("V_R", "VFMA", 8, 6, 7, width="F64"),
        enc_v("V_R", "VCMP_LT", 1, 1, 2, width="F32"),
        enc_v("V_R2", "VABS", 9, 2, 0, width="F32"),
        enc_v("V_R", "VMIN", 10, 1, 2, width="F32"),
    ], {1: pack_lanes([s2b(1.5), s2b(-2.0), s2b(0.5), s2b(4.0)], 32),
        2: pack_lanes([s2b(2.0), s2b(2.0), s2b(-0.5), s2b(0.25)], 32),
        4: pack_lanes([s2b(1.0)] * 4, 32),
        6: pack_lanes([d2b(1.5), d2b(-3.0)], 64),
        7: pack_lanes([d2b(2.0), d2b(0.5)], 64),
        8: pack_lanes([d2b(0.25), d2b(1.0)], 64)})
    check(cpu.vregs[3] == pack_lanes(
        [s2b(3.5), s2b(0.0), s2b(0.0), s2b(4.25)], 32), "VADD.F32")
    check(cpu.vregs[4] == pack_lanes(
        [s2b(4.0), s2b(-3.0), s2b(0.75), s2b(2.0)], 32),
        "VFMA.F32 accumulates into vd")
    check(cpu.vregs[5] == pack_lanes([d2b(3.0), d2b(-1.5)], 64),
          "VMUL.F64")
    check(cpu.vregs[8] == pack_lanes([d2b(3.25), d2b(-0.5)], 64),
          "VFMA.F64")
    check(cpu.kregs[1] == 0b0011, "VCMP_LT.F32")
    check(cpu.vregs[9] == pack_lanes(
        [s2b(2.0), s2b(2.0), s2b(0.5), s2b(0.25)], 32), "VABS.F32")

    # VLD/VST, masked byte lanes, masked-off lanes do not fault.
    data = pack_lanes(list(range(16)), 8)
    cpu = vec_run([
        enc_u("LI20", 10, 0x4000),
        enc_vld(1, 10, 0),
        enc_vld(2, 10, 16, mask=1),
        enc_vst(1, 10, 32),
        enc_vst(2, 10, 48, mask=1),
    ], {2: pack_lanes([0xEE] * 16, 8)}, kregs={1: 0x00FF},
        mem=[(0x4000, data), (0x4010, pack_lanes([0x55] * 16, 8)),
             (0x4030, pack_lanes([0x99] * 16, 8))])
    check(cpu.vregs[1] == data, "VLD 128-bit")
    check(cpu.vregs[2] == pack_lanes([0x55] * 8 + [0xEE] * 8, 8),
          "masked VLD undisturbed bytes")
    check(int.from_bytes(cpu.mem[0x4020:0x4030], "little") == data,
          "VST 128-bit")
    check(int.from_bytes(cpu.mem[0x4030:0x4040], "little")
          == pack_lanes([0x55] * 8 + [0x99] * 8, 8),
          "masked VST writes active bytes only")
    # Mask = 0: no fault even at a misaligned MMIO address.
    cpu = vec_run([enc_u("LI20", 10, 0x10000001),
                   enc_vld(1, 10, 0, mask=1),
                   enc_vst(1, 10, 0, mask=1)],
                  {1: data}, kregs={1: 0})
    check(cpu.vregs[1] == data, "VLD/VST mask=0 never faults")

    # VS gating and illegal encodings.
    for words, label in (
            ([enc_vi("VSPLAT", 1, 0, 1, width="I8")],
             "vector op with VS=0 traps illegal"),
            ([enc_k("KAND", 1, 1, 1)],
             "mask op with VS=0 traps illegal")):
        cpu = F64(mem_size=1 << 20)
        cpu.load_program(words)
        try:
            cpu.step(); check(False, label)
        except Trap as t:
            check(t.cause == CAUSE["ILLEGAL"], label)
    # FP-width vector arithmetic also needs FS (fcsr state).
    cpu = F64(mem_size=1 << 20)
    cpu.csrs["sstatus"] = SSTATUS["VS"]
    cpu.load_program([enc_v("V_R", "VADD", 3, 1, 2, width="F32")])
    try:
        cpu.step(); check(False, "VADD.F32 with FS=0 traps")
    except Trap as t:
        check(t.cause == CAUSE["ILLEGAL"], "VADD.F32 with FS=0 traps")
    for word, label in (
            (enc_v("V_R", "VDOT", 3, 1, 2, width="I8"),
             "VDOT width must be I32"),
            (enc_v("V_R", "VSHUFFLE", 3, 1, 2, width="I16"),
             "VSHUFFLE width must be I8"),
            (enc_v("V_R", "VFMA", 3, 1, 2, width="I32"),
             "VFMA integer width illegal"),
            (enc_v("V_R", "VSLL", 3, 1, 2, width="F32"),
             "VSLL FP width illegal"),
            (enc_r("V_R", 3, 1, 2, (6 << 7) | (0 << 3)),
             "width code 6 illegal"),
            (enc_r("V_R2", 3, 1, 2, (2 << 7) | (9 << 3)),
             "V_R2 reserved op illegal"),
            (enc_v("V_R", "VCMP_EQ", 9, 1, 2, width="I8"),
             "VCMP kd field high bits illegal")):
        cpu = F64(mem_size=1 << 20)
        cpu.csrs["sstatus"] = SSTATUS["FS"] | SSTATUS["VS"]
        cpu.load_program([word])
        try:
            cpu.step(); check(False, label)
        except Trap as t:
            check(t.cause == CAUSE["ILLEGAL"], label)
    expect_trap([enc_u("LI20", 28, SSTATUS["VS"]),
                 enc_i("CSRRW", 0, 28, CSR["sstatus"]),
                 enc_u("LI20", 10, 0x4008),
                 enc_vld(1, 10, 0)],
                CAUSE["MISALIGNED_LOAD"], "misaligned VLD traps")
    expect_trap([enc_u("LI20", 28, SSTATUS["VS"]),
                 enc_i("CSRRW", 0, 28, CSR["sstatus"]),
                 enc_u("LUI", 10, 0x10000),
                 enc_vst(1, 10, 0)],
                CAUSE["STORE_ACCESS"], "VST to MMIO faults")

    # ---- Stage 5: paging / TLB (DECISIONS #16) -----------------------
    def pte(pa, flags):
        return ((pa >> 12) << 10) | flags

    def paging_cpu(asid=0):
        cpu = F64(mem_size=1 << 20, dispatch_traps=True)
        root, l1, l0 = 0x80000, 0x81000, 0x82000
        def put(addr, val):
            cpu.mem[addr:addr + 8] = val.to_bytes(8, "little")
        RWXAD = PTE["V"] | PTE["R"] | PTE["W"] | PTE["X"] | PTE["A"] | PTE["D"]
        put(root, pte(0, RWXAD))                    # VA 0: 1 GiB identity
        put(root + 8, pte(l1, PTE["V"]))            # VA 0x40000000 -> L1
        put(l1, pte(l0, PTE["V"]))                  # -> L0
        put(l0 + 0 * 8, pte(0x10000, RWXAD & ~PTE["X"]))   # RW data
        put(l0 + 1 * 8, pte(0x11000, PTE["V"] | PTE["R"] | PTE["A"]))
        put(l0 + 2 * 8, pte(0x12000, RWXAD & ~PTE["X"] | PTE["U"]))
        put(l0 + 3 * 8, pte(0x13000, PTE["V"] | PTE["X"] | PTE["A"]))
        put(l0 + 4 * 8, pte(0x14000, RWXAD & ~PTE["X"] & ~PTE["A"]))
        put(l0 + 5 * 8, pte(0x15000, RWXAD & ~PTE["X"] & ~PTE["D"]))
        put(l0 + 6 * 8, pte(0x16000, PTE["V"] | PTE["W"] | PTE["A"]
                            | PTE["D"]))            # W without R: reserved
        put(l0 + 7 * 8, pte(0x17000, RWXAD) | (1 << 8))   # reserved bit
        put(l0 + 8 * 8, pte(UART_DATA, RWXAD & ~PTE["X"]))
        put(root + 2 * 8, pte(0, RWXAD))            # VA 0x80000000 alias
        put(root + 256 * 8, pte(0, RWXAD))          # canonical high VA
        cpu.csrs["ptbr"] = PTBR_MODE | (asid << 44) | (root >> 12)
        # PMP allows everything (8 MiB NAPOT RWX at 0) unless a test
        # overrides region 0: paging and PMP are separate checks.
        cpu.csrs["pmpaddr0"] = (1 << 20) - 1
        cpu.csrs["pmpcfg0"] = (3 << 3) | 0b111
        cpu.mem[0x10000:0x10008] = (0x1122334455667788).to_bytes(8, "little")
        return cpu

    def expect_page_fault(cpu, fn, cause, label):
        try:
            fn(); check(False, label)
        except Trap as t:
            check(t.cause == cause, label)

    cpu = paging_cpu()
    check(cpu.read_mem(0x40000000, 8) == 0x1122334455667788,
          "paging: 4 KiB leaf load translates")
    cpu.write_mem(0x40000008, 8, 0xDEADBEEF)
    check(int.from_bytes(cpu.mem[0x10008:0x10010], "little") == 0xDEADBEEF,
          "paging: store lands at physical address")
    check(cpu.read_mem(0x80001000, 8)
          == int.from_bytes(cpu.mem[0x1000:0x1008], "little"),
          "paging: 1 GiB superpage alias")
    check(cpu._translate(0xFFFFFFC000001000, "load", 0) == 0x1000,
          "paging: canonical high VA (bit38=1)")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x0000800000000000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: non-canonical VA faults")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40009000, 8),
                      CAUSE["LOAD_PAGE_FAULT"], "paging: invalid PTE faults")
    expect_page_fault(cpu, lambda: cpu.write_mem(0x40001000, 8, 1),
                      CAUSE["STORE_PAGE_FAULT"], "paging: RO page store faults")
    check(cpu.read_mem(0x40001000, 8) == 0, "paging: RO page load ok")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40002000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: S load of U page faults without SUM")
    cpu.csrs["sstatus"] |= SSTATUS["SUM"]
    check(cpu.read_mem(0x40002000, 8) == 0, "paging: SUM lets S read U page")
    cpu.csrs["sstatus"] &= ~SSTATUS["SUM"]
    cpu.mode = "U"
    check(cpu.read_mem(0x40002000, 8) == 0, "paging: U load of U page ok")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40000000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: U load of S page faults")
    cpu.mode = "S"
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40003000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: X-only page load faults without MXR")
    cpu.csrs["sstatus"] |= SSTATUS["MXR"]
    check(cpu.read_mem(0x40003000, 8) == 0, "paging: MXR lets load read X page")
    check(cpu._translate(0x40001000, "fetch", 0) == 0x11000,
          "paging: MXR lets fetch use R page")
    cpu.csrs["sstatus"] &= ~SSTATUS["MXR"]
    expect_page_fault(cpu, lambda: cpu._translate(0x40001000, "fetch", 0),
                      CAUSE["FETCH_PAGE_FAULT"],
                      "paging: fetch of R-only page faults")
    expect_page_fault(cpu, lambda: cpu._translate(0x40002000, "fetch", 0),
                      CAUSE["FETCH_PAGE_FAULT"],
                      "paging: S fetch of U page faults even with X")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40004000, 8),
                      CAUSE["LOAD_PAGE_FAULT"], "paging: A=0 faults (fault-to-OS)")
    # Fixing A after the fault retries cleanly: no TLB install on fault.
    cpu.mem[0x82000 + 4 * 8] |= PTE["A"]
    check(cpu.read_mem(0x40004000, 8) == 0,
          "paging: A-bit fix + retry without SFENCE")
    check(cpu.read_mem(0x40005000, 8) == 0, "paging: D=0 load ok")
    expect_page_fault(cpu, lambda: cpu.write_mem(0x40005000, 8, 1),
                      CAUSE["STORE_PAGE_FAULT"], "paging: D=0 store faults")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40006000, 8),
                      CAUSE["LOAD_PAGE_FAULT"], "paging: W-without-R PTE faults")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40007000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: PTE reserved bits fault")
    cpu.write_mem(0x40008000, 1, 0x51)
    check(bytes(cpu.uart_out) == b"Q", "paging: UART mapped through page")
    # TLB staleness: remap L0[0] to another page; cached entry governs
    # until SFENCE.VMA.  (Write the PTE physically, bypassing the TLB.)
    cpu.mem[0x82000:0x82008] = pte(0x11000, PTE["V"] | PTE["R"]
                                   | PTE["W"] | PTE["A"] | PTE["D"]
                                   ).to_bytes(8, "little")
    check(cpu.read_mem(0x40000000, 8) == 0x1122334455667788,
          "paging: stale DTLB entry until SFENCE.VMA")
    cpu.load_program([enc_i("SYSTEM", 0, 0, SYS_FUNCT["SFENCE_VMA"])])
    cpu.step()
    check(cpu.read_mem(0x40000000, 8) == 0,
          "paging: SFENCE.VMA flushes DTLB")
    cpu.mode = "U"
    cpu.csrs["ptbr"] = 0            # fetch identity; SFENCE itself traps
    cpu.load_program([enc_i("SYSTEM", 0, 0, SYS_FUNCT["SFENCE_VMA"])])
    try:
        cpu.step(); check(False, "SFENCE.VMA in U traps illegal")
    except Trap as t:
        check(t.cause == CAUSE["ILLEGAL"], "SFENCE.VMA in U traps illegal")
    cpu.mode = "S"
    # ASID: a non-global entry does not match another ASID; G does.
    cpu = paging_cpu(asid=7)
    cpu.read_mem(0x40000000, 8)
    cpu.mem[0x82000:0x82008] = pte(0x11000, PTE["V"] | PTE["R"]
                                   | PTE["A"]).to_bytes(8, "little")
    cpu.csrs["ptbr"] = PTBR_MODE | (8 << 44) | (0x80000 >> 12)
    check(cpu.read_mem(0x40000000, 8) == 0,
          "paging: ASID mismatch misses TLB and re-walks")
    # ptbr reserved bits read zero; paging off is identity in U too.
    cpu = _run_words([enc_u("LI20", 1, -1 & 0xFFFFF),
                      enc_i("SRLI", 1, 1, 1),       # all ones, mode = 0
                      enc_i("CSRRW", 0, 1, CSR["ptbr"]),
                      enc_i("CSRRS", 2, 0, CSR["ptbr"])])
    check(cpu.regs[2] == (PTBR_MASK & ~PTBR_MODE),
          "ptbr bits [62:60] read zero")
    cpu = paging_cpu()
    cpu.csrs["ptbr"] = 0
    cpu.mode = "U"
    cpu.csrs["pmpaddr0"] = 0x1FFFFF
    cpu.csrs["pmpcfg0"] = (3 << 3) | 0b111
    check(cpu.read_mem(0x10000, 8) == 0x1122334455667788,
          "paging off: identity translation in U (PMP still applies)")
    # PMP applies to the physical address after translation, and to
    # page-table reads (as S loads; denial is a page fault).
    cpu = paging_cpu()
    cpu.csrs["pmpaddr0"] = (0x10000 >> 2) | 0x1FF   # NAPOT 8 KiB @0x10000
    cpu.csrs["pmpcfg0"] = 0x80 | (3 << 3) | 0b110   # locked, W|X, no R
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40000000, 8),
                      CAUSE["LOAD_ACCESS"],
                      "paging: PMP denies translated PA (access fault)")
    cpu = paging_cpu()
    cpu.csrs["pmpaddr0"] = (0x80000 >> 2) | 0x1FF   # NAPOT 8 KiB @0x80000
    cpu.csrs["pmpcfg0"] = 0x80 | (3 << 3) | 0b110   # locked, no R
    expect_page_fault(cpu, lambda: cpu.read_mem(0x40000000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: PMP-denied page-table read is a page fault")
    # Misaligned superpage PPN and PPN beyond the 40-bit PA space.
    cpu = paging_cpu()
    cpu.mem[0x80000 + 16:0x80000 + 24] = pte(
        0x1000, PTE["V"] | PTE["R"] | PTE["A"]).to_bytes(8, "little")
    expect_page_fault(cpu, lambda: cpu.read_mem(0x80000000, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: misaligned 1 GiB superpage PPN faults")
    cpu = paging_cpu()
    cpu.csrs["ptbr"] = PTBR_MODE | (1 << 28)        # root beyond 40-bit PA
    expect_page_fault(cpu, lambda: cpu.read_mem(0x0, 8),
                      CAUSE["LOAD_PAGE_FAULT"],
                      "paging: root PPN beyond PA space faults")
    # Whole-program: enable paging mid-run, jump to an alias VA, run
    # there, fault to a handler (identity-mapped), return, disable.
    cpu = paging_cpu()
    cpu.csrs["ptbr"] = 0                            # start paging-off
    prog = [
        enc_u("LI20", 1, 0x80000 >> 12),            # root PPN
        enc_i("ADDI", 2, 0, 1), enc_i("SLLI", 2, 2, 63),
        enc_alu_r("OR", 1, 1, 2),                   # mode bit
        enc_i("CSRRW", 0, 1, CSR["ptbr"]),
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["SFENCE_VMA"]),
        enc_u("LI20", 3, 0x40000), enc_i("SLLI", 3, 3, 12),  # 0x40000000
        enc_i("LD", 4, 3, 0),                       # translated load
        enc_i("CSRRW", 0, 0, CSR["ptbr"]),          # paging off again
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"]),
    ]
    cpu.load_program(prog)
    check(cpu.run() == "ebreak" and cpu.regs[4] == 0x1122334455667788,
          "paging: enable/use/disable in a running program")

    # ---- Stage 6a SoC: timer/GPIO/PLIC/boot-ROM (DECISIONS #17) ----
    def expect_access(cpu, fn, cause, label):
        try:
            fn(); check(False, label)
        except Trap as t:
            check(t.cause == cause, label)

    cpu = F64(mem_size=1 << 20, uart_in=b"Q", gpio_in=0xA5)
    # Boot ROM (#26): reset vector + header v2, read-only, fetchable.
    check(cpu.pc == BOOTROM_BASE, "boot: reset PC is ROM base")
    check(cpu.read_mem(BOOTROM_BASE + 8, 8) == BOOTROM_MAGIC,
          "soc: bootrom magic")
    check(cpu.read_mem(BOOTROM_BASE + 0x10, 8) == BOOTROM_VERSION,
          "soc: bootrom version 2")
    check(cpu.read_mem(BOOTROM_BASE + 0x30, 8) == SOC_BASE,
          "soc: bootrom soc_base")
    check(cpu.read_mem(BOOTROM_BASE + 0x38, 8) == 1
          and cpu.read_mem(BOOTROM_BASE + 0x40, 8) == 4,
          "soc: bootrom wired/shaped harts")
    check(cpu.read_mem(BOOTROM_BASE + 0x48, 8) == 1 << 20,
          "soc: bootrom ram size = configured mem_size")
    check(cpu.read_mem(BOOTROM_BASE + 0x50, 8) == BOOTROM_ENTRY
          and cpu.read_mem(BOOTROM_BASE + 0x58, 8) == BOOT_IMAGE_LBA
          and cpu.read_mem(BOOTROM_BASE + 0x60, 8)
          == BOOT_IMAGE_LOAD_DEFAULT
          and cpu.read_mem(BOOTROM_BASE + 0x78, 8)
          == BOOTROM_IMAGE_SIZE,
          "soc: bootrom entry/image-load info")
    check(cpu.read_mem(BOOTROM_BASE + 0x8000, 8) == 0,
          "soc: bootrom past image reads zero")
    expect_access(cpu, lambda: cpu.write_mem(BOOTROM_BASE, 8, 1),
                  CAUSE["STORE_ACCESS"], "soc: bootrom store faults")
    expect_access(
        cpu, lambda: cpu.read_mem(BOOTROM_BASE + BOOTROM_SIZE, 8),
        CAUSE["LOAD_ACCESS"], "soc: past bootrom window faults")
    # DDR stub (#24): discovery reflects the configured size.
    check(cpu.read_mem(DDR_STATUS, 8) == DDR_STATUS_VALUE
          and cpu.read_mem(DDR_SIZE, 8) == 1 << 20
          and cpu.read_mem(DDR_RAM_BASE, 8) == 0,
          "ddr: status/size/base discovery")
    expect_access(cpu, lambda: cpu.write_mem(DDR_STATUS, 8, 0),
                  CAUSE["STORE_ACCESS"], "ddr: status store faults (RO)")
    expect_access(cpu, lambda: cpu.read_mem(DDR_BASE + 0x18, 8),
                  CAUSE["LOAD_ACCESS"], "ddr: undefined offset faults")
    # Default config is the full 256 MiB, sparse: heap/stack/top.
    big = F64()
    check(big.mem_size == RAM_SIZE_DEFAULT
          and big.read_mem(DDR_SIZE, 8) == RAM_SIZE_DEFAULT,
          "ddr: default RAM 256 MiB")
    for addr, val in ((0x200000, 0x1122334455667788),
                      (0x3F0000 - 8, 0xDEADBEEFBEEF005A),
                      (RAM_SIZE_DEFAULT - 8, 0xA5A5A5A55A5A5A5A)):
        big.write_mem(addr, 8, val)
        check(big.read_mem(addr, 8) == val,
              f"ddr: RAM write/read at {addr:#x}")
    check(big.read_mem(0x8000000, 8) == 0, "ddr: unwritten RAM is 0")
    expect_access(big, lambda: big.read_mem(0x30000000, 8),
                  CAUSE["LOAD_ACCESS"], "ddr: past RAM+MMIO faults")
    check(cpu._check(BOOTROM_BASE, 4, "fetch", BOOTROM_BASE)
          == BOOTROM_BASE, "boot: ROM fetch allowed")
    # Boot ROM end-to-end (#26): valid SD image loads + jumps,
    # bad magic / bad checksum / no card park with a code in a0.
    # Payload: print "K\n", s0=0xB007, ebreak; padded past one
    # sector with a pattern so the checksum covers 2 sectors and
    # a partial-sector tail.  Fallback parks in WFI, so run a
    # bounded number of steps and check UART + code + ROM PC.
    _payload = b"".join(w.to_bytes(4, "little") for w in (
        enc_u("LUI", 5, UART_DATA >> 12), enc_u("LI20", 10, 75),
        enc_s("SB", 10, 5, 0), enc_u("LI20", 10, 10),
        enc_s("SB", 10, 5, 0), enc_u("LI20", 8, 0xB007),
        enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])))
    _payload += bytes(range(200))
    _boot = F64(mem_size=262144,
                sd_card=make_sd_image(_payload, 0x10000))
    check(_boot.run(max_steps=100000) == "ebreak"
          and bytes(_boot.uart_out) == b"f64 boot\nK\n"
          and _boot.regs[8] == 0xB007
          and _boot.regs[11] == BOOTROM_BASE
          and _boot.regs[12] == 262144
          and _boot.regs[13] == 0x10000,
          "boot: SD image loads, jumps, boot args a1/a2/a3")
    for _card, _present, _code, _label in (
            (None, True, 2, "pattern card bad magic"),
            (make_sd_image(_payload, 0x10000, checksum=123),
             True, 4, "checksum mismatch"),
            (make_sd_image(_payload, 0x800), True, 3,
             "load address below reserve"),
            (None, False, 1, "no card")):
        _cpu = F64(mem_size=262144, sd_card=_card,
                   sd_present=_present)
        _cpu.run(max_steps=20000)
        check(bytes(_cpu.uart_out)
              == b"f64 boot\nno valid image (%d)\n" % _code
              and _cpu.regs[10] == _code
              and BOOTROM_BASE <= _cpu.pc
              < BOOTROM_BASE + BOOTROM_SIZE,
              f"boot: fallback {_label} parks in ROM")
    # Timer: freq, compare reset/readback, partial-store merge, expiry.
    check(cpu.read_mem(MTIME_FREQ, 8) == MTIME_FREQ_HZ, "soc: mtime_freq")
    check(cpu.read_mem(MTIMECMP[0], 8) == MASK64, "soc: mtimecmp reset ~0")
    check(not (cpu._sip_read() >> IRQ["ST"]) & 1, "soc: no timer pend reset")
    cpu.write_mem(MTIMECMP[0], 8, 0)          # already expired
    check((cpu._sip_read() >> IRQ["ST"]) & 1, "soc: mtimecmp expiry pends ST")
    cpu.write_mem(MTIMECMP[0], 1, 0xFF)       # byte merge into low byte
    check(cpu.read_mem(MTIMECMP[0], 8) == 0xFF, "soc: partial store merges")
    cpu.write_mem(MTIMECMP[0], 8, MASK64)
    cpu.write_mem(MTIME, 8, 1000)
    check(cpu.read_mem(MTIME, 8) == 1000, "soc: mtime writable")
    check(cpu.read_mem(MTIME, 2) == 1000 & 0xFFFF, "soc: load truncates")
    expect_access(cpu, lambda: cpu.write_mem(MTIME_FREQ, 8, 1),
                  CAUSE["STORE_ACCESS"], "soc: mtime_freq read-only")
    expect_access(cpu, lambda: cpu.read_mem(TIMER_BASE + 0x60, 8),
                  CAUSE["LOAD_ACCESS"], "soc: timer undefined offset faults")
    # msip: hart0 pends SS, other harts shaped but not wired.
    cpu.write_mem(MSIP[1], 8, 1)
    check(not (cpu._sip_read() >> IRQ["SS"]) & 1, "soc: msip1 not wired")
    cpu.write_mem(MSIP[0], 8, 3)
    check(cpu.read_mem(MSIP[0], 8) == 1, "soc: msip bit0 only")
    check((cpu._sip_read() >> IRQ["SS"]) & 1, "soc: msip0 pends SS")
    cpu.write_mem(MSIP[0], 8, 0)
    # GPIO: inputs, output loopback via OE, set/clear, IRQ status.
    check(cpu.read_mem(GPIO_IN, 8) == 0xA5, "soc: gpio inputs")
    cpu.write_mem(GPIO_OUT, 8, 0x0F)
    cpu.write_mem(GPIO_OE, 8, 0xFF)
    check(cpu.read_mem(GPIO_IN, 8) == 0x0F, "soc: gpio OE drives pins")
    cpu.write_mem(GPIO_OUT_SET, 8, 0xF0)
    check(cpu.read_mem(GPIO_OUT, 8) == 0xFF, "soc: gpio out_set")
    cpu.write_mem(GPIO_OUT_CLEAR, 1, 0x0F)
    check(cpu.read_mem(GPIO_OUT, 8) == 0xF0, "soc: gpio out_clear byte")
    cpu.write_mem(GPIO_IRQ_MASK, 8, 0x80)
    check(cpu.read_mem(GPIO_IRQ_STATUS, 8) == 0x80, "soc: gpio irq status")
    expect_access(cpu, lambda: cpu.write_mem(GPIO_IN, 8, 0),
                  CAUSE["STORE_ACCESS"], "soc: gpio_in read-only")
    expect_access(cpu, lambda: cpu.read_mem(GPIO_OUT_SET, 8),
                  CAUSE["LOAD_ACCESS"], "soc: gpio out_set write-only")
    # PLIC: UART (src1) + GPIO (src2) both pending; priority, enable,
    # threshold, claim gateway, complete, wrong-context complete.
    check(cpu.read_mem(PLIC_PENDING, 8) == (1 << 1) | (1 << 2),
          "soc: plic pending uart+gpio")
    cpu.write_mem(PLIC_PRIORITY[1], 8, 3)
    cpu.write_mem(PLIC_PRIORITY[2], 8, 5)
    check(cpu.read_mem(PLIC_PRIORITY[2], 8) == 5, "soc: plic priority rw")
    cpu.write_mem(PLIC_PRIORITY[3], 8, 0xFF)
    check(cpu.read_mem(PLIC_PRIORITY[3], 8) == 7,
          "soc: plic priority 3-bit, reserved source storage")
    check(cpu.read_mem(PLIC_CLAIM[0], 8) == 0,
          "soc: plic claim with enables off returns 0")
    cpu.write_mem(PLIC_ENABLE[0], 8, (1 << 1) | (1 << 2) | 1)
    check(cpu.read_mem(PLIC_ENABLE[0], 8) == (1 << 1) | (1 << 2),
          "soc: plic enable bit0 reads 0")
    check((cpu._sip_read() >> IRQ["SE"]) & 1, "soc: plic pends SE")
    cpu.write_mem(PLIC_THRESHOLD[0], 8, 5)
    check(cpu.read_mem(PLIC_CLAIM[0], 8) == 0,
          "soc: plic threshold blocks priority <= threshold")
    cpu.write_mem(PLIC_THRESHOLD[0], 8, 0)
    check(cpu.read_mem(PLIC_CLAIM[0], 8) == 2,
          "soc: plic claim highest priority first")
    check(cpu.read_mem(PLIC_PENDING, 8) == (1 << 1),
          "soc: claimed source stops pending (gateway)")
    check(cpu.read_mem(PLIC_CLAIM[0], 8) == 1, "soc: plic claim next")
    cpu.write_mem(PLIC_CLAIM[1], 8, 2)        # wrong context: ignored
    check(cpu.read_mem(PLIC_PENDING, 8) == 0,
          "soc: plic complete by wrong context ignored")
    cpu.write_mem(PLIC_CLAIM[0], 8, 2)
    cpu.write_mem(PLIC_CLAIM[0], 8, 1)
    check(cpu.read_mem(PLIC_PENDING, 8) == (1 << 1) | (1 << 2),
          "soc: plic complete re-pends level sources")
    expect_access(cpu, lambda: cpu.write_mem(PLIC_PENDING, 8, 0),
                  CAUSE["STORE_ACCESS"], "soc: plic pending read-only")
    expect_access(cpu, lambda: cpu.write_mem(PLIC_PRIORITY[0], 8, 1),
                  CAUSE["STORE_ACCESS"], "soc: plic priority0 read-only")
    # Priority 0 never interrupts, even enabled+pending.
    cpu.write_mem(PLIC_PRIORITY[1], 8, 0)
    cpu.write_mem(PLIC_PRIORITY[2], 8, 0)
    check(not (cpu._sip_read() >> IRQ["SE"]) & 1,
          "soc: plic priority 0 never pends SE")
    # Program-level: PLIC external interrupt into a handler that
    # claims, silences GPIO, completes and returns; then MMIO timer.
    handler = 0x200
    prog = [NOP] * (handler // 4 + 40)
    prog[0] = enc_u("LUI", 10, GPIO_BASE >> 12)
    prog[1] = enc_u("LI20", 1, 0xFF)
    prog[2] = enc_s("SD", 1, 10, GPIO_OUT - GPIO_BASE)
    prog[3] = enc_s("SD", 1, 10, GPIO_OE - GPIO_BASE)
    prog[4] = enc_u("LI20", 1, 0x80)
    prog[5] = enc_s("SD", 1, 10, GPIO_IRQ_MASK - GPIO_BASE)
    prog[6] = enc_u("LUI", 11, PLIC_BASE >> 12)
    prog[7] = enc_u("LI20", 1, 4)
    prog[8] = enc_s("SD", 1, 11, PLIC_PRIORITY[2] - PLIC_BASE)
    prog[9] = enc_u("LI20", 1, 1 << 2)
    prog[10] = enc_s("SD", 1, 11, PLIC_ENABLE[0] - PLIC_BASE)
    prog[11] = enc_u("LI20", 1, handler)
    prog[12] = enc_i("CSRRW", 0, 1, CSR["stvec"])
    prog[13] = enc_u("LI20", 1, 1 << 9)
    prog[14] = enc_i("CSRRW", 0, 1, CSR["sie"])
    prog[15] = enc_u("LI20", 1, 1)
    prog[16] = enc_i("CSRRW", 0, 1, CSR["sstatus"])   # SIE
    prog[17] = enc_i("ADDI", 22, 22, 1)               # spin until r20
    prog[18] = enc_b("BEQ", 20, 0, -4)
    prog[19] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    h = handler // 4
    prog[h] = enc_i("CSRRS", 21, 0, CSR["scause"])
    prog[h + 1] = enc_u("LI20", 6, 3)
    prog[h + 2] = enc_b("BEQ", 21, 6, 36)             # EBREAK -> h+11
    prog[h + 3] = enc_u("LUI", 11, PLIC_BASE >> 12)
    prog[h + 4] = enc_i("LD", 23, 11, PLIC_CLAIM[0] - PLIC_BASE)
    prog[h + 5] = enc_u("LUI", 10, GPIO_BASE >> 12)
    prog[h + 6] = enc_s("SD", 0, 10, GPIO_IRQ_MASK - GPIO_BASE)
    prog[h + 7] = enc_s("SD", 23, 11, PLIC_CLAIM[0] - PLIC_BASE)
    prog[h + 8] = enc_i("ADDI", 20, 0, 1)
    prog[h + 9] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    prog[h + 11] = enc_i("CSRRW", 0, 0, CSR["stvec"])
    prog[h + 12] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(prog)
    check(cpu.run(max_steps=10000) == "ebreak"
          and cpu.regs[20] == 1 and cpu.regs[23] == 2
          and cpu.regs[21] == 3,
          "soc: plic external interrupt claim/complete program")
    # MMIO timer interrupt: arm mtimecmp a few ticks out, spin, disarm.
    prog = [NOP] * (handler // 4 + 24)
    prog[0] = enc_u("LUI", 10, TIMER_BASE >> 12)
    prog[1] = enc_i("LD", 1, 10, MTIME - TIMER_BASE)
    prog[2] = enc_i("ADDI", 1, 1, 30)
    prog[3] = enc_s("SD", 1, 10, MTIMECMP[0] - TIMER_BASE)
    prog[4] = enc_u("LI20", 1, handler)
    prog[5] = enc_i("CSRRW", 0, 1, CSR["stvec"])
    prog[6] = enc_u("LI20", 1, 1 << 5)
    prog[7] = enc_i("CSRRW", 0, 1, CSR["sie"])
    prog[8] = enc_u("LI20", 1, 1)
    prog[9] = enc_i("CSRRW", 0, 1, CSR["sstatus"])
    prog[10] = enc_i("ADDI", 22, 22, 1)
    prog[11] = enc_b("BEQ", 20, 0, -4)
    prog[12] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    h = handler // 4
    prog[h] = enc_i("CSRRS", 21, 0, CSR["scause"])
    prog[h + 1] = enc_u("LI20", 6, 3)
    prog[h + 2] = enc_b("BEQ", 21, 6, 24)             # EBREAK -> h+8
    prog[h + 3] = enc_u("LUI", 10, TIMER_BASE >> 12)
    prog[h + 4] = enc_u("LI20", 1, -1 & 0xFFFFF)
    prog[h + 5] = enc_s("SD", 1, 10, MTIMECMP[0] - TIMER_BASE)
    prog[h + 6] = enc_i("ADDI", 20, 0, 1)
    prog[h + 7] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    prog[h + 8] = enc_i("CSRRW", 0, 0, CSR["stvec"])
    prog[h + 9] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(prog)
    check(cpu.run(max_steps=10000) == "ebreak" and cpu.regs[20] == 1,
          "soc: mmio timer interrupt program")

    # ---- Stage 6e display framebuffer (DECISIONS #25) ----
    cpu = F64(mem_size=1 << 20)
    check(cpu.read_mem(DISP_WIDTH, 8) == 1280
          and cpu.read_mem(DISP_HEIGHT, 8) == 720
          and cpu.read_mem(DISP_STRIDE, 8) == 5120
          and cpu.read_mem(DISP_FORMAT, 8) == DISP_FMT_XRGB8888
          and cpu.read_mem(DISP_CAPS, 8) == DISP_CAPS_VALUE,
          "disp: reset default mode 1280x720 XRGB8888 + caps")
    check(cpu.read_mem(DISP_STATUS, 8) == 0,
          "disp: default FB outside 1MiB config -> not valid/active")
    check(F64().read_mem(DISP_STATUS, 8) == DISP_ST_VALID,
          "disp: default mode valid in 256MiB config")
    expect_access(cpu, lambda: cpu.write_mem(DISP_FRAME_COUNT, 8, 0),
                  CAUSE["STORE_ACCESS"], "disp: frame_count read-only")
    expect_access(cpu, lambda: cpu.read_mem(DISP_BASE + 0x58, 8),
                  CAUSE["LOAD_ACCESS"], "disp: undefined offset faults")
    # Small test mode 64x48, stride 288 (32B padding/row), pattern FB.
    fb, stride = 0x80000, 288
    for off in range(stride * 48):
        cpu.mem[fb + off] = (off * 7 + (off >> 3)) & 0xFF
    for reg, val in ((DISP_FB_BASE, fb), (DISP_WIDTH, 64),
                     (DISP_HEIGHT, 48), (DISP_STRIDE, stride),
                     (DISP_FORMAT, 0), (DISP_PERIOD, 0)):
        cpu.write_mem(reg, 8, val)
    check(cpu.read_mem(DISP_STATUS, 8) == DISP_ST_VALID,
          "disp: test mode valid")
    cpu.write_mem(DISP_CTRL, 8, DISP_CTRL_ENABLE | DISP_CTRL_IRQ)
    check(cpu.read_mem(DISP_STATUS, 8) == DISP_ST_ACTIVE | DISP_ST_VALID,
          "disp: active after enable")
    cpu._disp_tick(64 * 4 * 48)          # auto period = visible bytes
    visible = b"".join(bytes(cpu.mem[fb + r * stride:
                                     fb + r * stride + 256])
                       for r in range(48))
    check(cpu.read_mem(DISP_FRAME_COUNT, 8) == 1
          and cpu.read_mem(DISP_FRAME_HASH, 8) == fnv1a32(visible)
          and cpu._disp_frame_bytes() == visible,
          "disp: frame count + FNV hash of visible bytes (padding skipped)")
    check(cpu.read_mem(DISP_STATUS, 8)
          == DISP_ST_ACTIVE | DISP_ST_VSYNC | DISP_ST_VALID,
          "disp: vsync sticky at frame end")
    check(cpu.read_mem(PLIC_PENDING, 8) == (1 << PLIC_SRC_DISPLAY),
          "disp: vsync pends PLIC source 6")
    cpu.write_mem(DISP_STATUS, 8, DISP_ST_VSYNC)   # W1C
    check(cpu.read_mem(PLIC_PENDING, 8) == 0
          and not cpu.read_mem(DISP_STATUS, 8) & DISP_ST_VSYNC,
          "disp: W1C clears vsync + PLIC level")
    # Shadowed config: mid-frame width change applies next frame.
    cpu.write_mem(DISP_WIDTH, 8, 32)
    cpu._disp_tick(64 * 4 * 48)
    check(cpu.read_mem(DISP_FRAME_COUNT, 8) == 2
          and cpu.read_mem(DISP_FRAME_HASH, 8) == fnv1a32(visible),
          "disp: shadow config, current frame unchanged")
    cpu._disp_tick(32 * 4 * 48)
    visible32 = b"".join(bytes(cpu.mem[fb + r * stride:
                                       fb + r * stride + 128])
                         for r in range(48))
    check(cpu.read_mem(DISP_FRAME_HASH, 8) == fnv1a32(visible32),
          "disp: new width latched at frame boundary")
    cpu.write_mem(DISP_CTRL, 8, 0)
    cpu._disp_tick(100000)
    check(cpu.read_mem(DISP_FRAME_COUNT, 8) == 3
          and not cpu.read_mem(DISP_STATUS, 8) & DISP_ST_ACTIVE,
          "disp: disable stops scanout")
    # Invalid mode + underrun + RGB565.
    cpu.write_mem(DISP_STRIDE, 8, 64)    # < width*bpp
    cpu.write_mem(DISP_STATUS, 8, DISP_ST_VSYNC | DISP_ST_ERROR)
    cpu.write_mem(DISP_CTRL, 8, DISP_CTRL_ENABLE)
    check(cpu.read_mem(DISP_STATUS, 8) == DISP_ST_ERROR,
          "disp: invalid mode enable -> error, not active/valid")
    cpu.write_mem(DISP_CTRL, 8, 0)
    cpu.write_mem(DISP_FORMAT, 8, DISP_FMT_RGB565)
    cpu.write_mem(DISP_WIDTH, 8, 64)
    cpu.write_mem(DISP_STRIDE, 8, 128)
    cpu.write_mem(DISP_PERIOD, 8, 100)   # << visible 6144: underrun
    cpu.write_mem(DISP_STATUS, 8, DISP_ST_ERROR)
    cpu.write_mem(DISP_CTRL, 8, DISP_CTRL_ENABLE)
    old_hash = cpu.read_mem(DISP_FRAME_HASH, 8)
    cpu._disp_tick(100)
    check(cpu.read_mem(DISP_FRAME_COUNT, 8) == 4
          and cpu.read_mem(DISP_FRAME_HASH, 8) == old_hash
          and cpu.read_mem(DISP_STATUS, 8) & DISP_ST_ERROR,
          "disp: short period underruns, hash stale, error sticky")
    cpu.write_mem(DISP_CTRL, 8, 0)

    # ---- Stage 6g Ethernet MAC (DECISIONS #27) ----
    _peer = bytes([0x02, 0x66, 0x34, 0, 0, 2])
    _rxf = ETH_DEFAULT_MAC + _peer + b"\x08\x00" + bytes(range(46))
    cpu = F64(mem_size=1 << 20, eth_rx_frames=[eth_wire(_rxf)])
    check(cpu.read_mem(ETH_CTRL, 8) == ETH_CTRL_ENABLE
          and cpu.read_mem(ETH_LINK, 8) == ETH_LINK_VALUE
          and cpu.read_mem(ETH_CAPS, 8) == ETH_CAPS_VALUE
          and cpu.read_mem(ETH_MAC_LO, 8) == 0x00346602
          and cpu.read_mem(ETH_MAC_HI, 8) == 0x0100,
          "eth: reset enable/link/caps/default MAC")
    check(cpu.read_mem(ETH_STATUS, 8) == ETH_ST_LINK | ETH_ST_RX_READY
          and cpu.read_mem(ETH_RX_LEN, 8) == 60
          and cpu.read_mem(ETH_RX_FRAMES, 8) == 1
          and bytes(cpu.eth_rx_buf[:60]) == _rxf,
          "eth: injected frame delivered, FCS stripped")
    check(cpu.read_mem(ETH_RX_BUF, 8)
          == int.from_bytes(_rxf[:8], "little"),
          "eth: RX window readback")
    expect_access(cpu, lambda: cpu.write_mem(ETH_RX_BUF, 8, 0),
                  CAUSE["STORE_ACCESS"], "eth: RX window read-only")
    expect_access(cpu, lambda: cpu.read_mem(ETH_TX_GO, 8),
                  CAUSE["LOAD_ACCESS"], "eth: TX_GO write-only")
    expect_access(cpu, lambda: cpu.write_mem(ETH_RX_LEN, 8, 0),
                  CAUSE["STORE_ACCESS"], "eth: RX_LEN read-only")
    expect_access(cpu, lambda: cpu.read_mem(ETH_BASE + 0x88, 8),
                  CAUSE["LOAD_ACCESS"], "eth: undefined offset faults")
    expect_access(cpu, lambda: cpu.read_mem(ETH_RX_BUF + ETH_BUF_SIZE, 8),
                  CAUSE["LOAD_ACCESS"], "eth: past RX window faults")
    # Occupied RX: second frame overflows, buffer untouched.
    cpu.eth_inject(eth_wire(_peer + _peer + b"\x08\x06" + bytes(46)))
    check(cpu.read_mem(ETH_RX_OVERFLOW, 8) == 1
          and cpu.read_mem(ETH_STATUS, 8) & ETH_ST_ERROR
          and bytes(cpu.eth_rx_buf[:60]) == _rxf,
          "eth: occupied RX overflows, frame kept")
    cpu.write_mem(ETH_STATUS, 8, ETH_ST_ERROR)          # W1C
    cpu.write_mem(ETH_RX_ACK, 8, 1)
    check(cpu.read_mem(ETH_RX_LEN, 8) == 0
          and not cpu.read_mem(ETH_STATUS, 8)
          & (ETH_ST_RX_READY | ETH_ST_ERROR),
          "eth: RX_ACK + W1C clear ready/error")
    # Filter: other-unicast dropped, promiscuous accepts, broadcast ok.
    _other = bytes([0x02, 0, 0, 0, 0, 9]) + _peer + b"\x08\x00" + bytes(46)
    cpu.eth_inject(eth_wire(_other))
    check(cpu.read_mem(ETH_RX_FILTERED, 8) == 1
          and not cpu.read_mem(ETH_STATUS, 8) & ETH_ST_RX_READY,
          "eth: other-unicast filtered")
    cpu.write_mem(ETH_CTRL, 8, ETH_CTRL_ENABLE | ETH_CTRL_PROMISC)
    cpu.eth_inject(eth_wire(_other))
    check(cpu.read_mem(ETH_RX_LEN, 8) == 60, "eth: promiscuous accepts")
    cpu.write_mem(ETH_RX_ACK, 8, 1)
    cpu.write_mem(ETH_CTRL, 8, ETH_CTRL_ENABLE)
    cpu.eth_inject(eth_wire(b"\xff" * 6 + _peer + b"\x08\x06" + bytes(46)))
    check(cpu.read_mem(ETH_RX_LEN, 8) == 60, "eth: broadcast accepted")
    cpu.write_mem(ETH_RX_ACK, 8, 1)
    # Bad FCS / runt / oversize: rx_errors + error sticky, no delivery.
    _bad = bytearray(eth_wire(_rxf)); _bad[-1] ^= 0xFF
    cpu.eth_inject(bytes(_bad))
    cpu.eth_inject(eth_wire(_rxf)[:40])                 # runt wire
    cpu.eth_inject(eth_wire(_rxf + bytes(ETH_MAX_FRAME)))  # oversize
    check(cpu.read_mem(ETH_RX_ERRORS, 8) == 3
          and cpu.read_mem(ETH_STATUS, 8) & ETH_ST_ERROR
          and not cpu.read_mem(ETH_STATUS, 8) & ETH_ST_RX_READY,
          "eth: bad FCS/runt/oversize counted, not delivered")
    # PLIC source 7: error IRQ enable pends; claim/complete.
    cpu.write_mem(ETH_IRQ_ENABLE, 8, ETH_IRQ_ERROR)
    cpu.write_mem(PLIC_PRIORITY[PLIC_SRC_ETH], 8, 5)
    cpu.write_mem(PLIC_ENABLE[0], 8, 1 << PLIC_SRC_ETH)
    check(cpu.read_mem(PLIC_PENDING, 8) == 1 << PLIC_SRC_ETH
          and cpu.read_mem(PLIC_CLAIM[0], 8) == PLIC_SRC_ETH,
          "eth: error pends PLIC source 7, claim=7")
    cpu.write_mem(PLIC_CLAIM[0], 8, PLIC_SRC_ETH)
    cpu.write_mem(ETH_STATUS, 8, ETH_ST_ERROR)
    check(cpu.read_mem(PLIC_PENDING, 8) == 0, "eth: W1C drops PLIC level")
    # TX: short frame padded to 60 + FCS on the wire, exact bytes.
    _txf = _peer + ETH_DEFAULT_MAC + b"\x88\xb5" + b"hello f64"
    for i, b in enumerate(_txf):
        cpu.write_mem(ETH_TX_BUF + i, 1, b)
    cpu.write_mem(ETH_TX_LEN, 8, len(_txf))
    cpu.write_mem(ETH_TX_GO, 8, 1)
    check(cpu.eth_out == [eth_wire(_txf)] and len(cpu.eth_out[0]) == 64
          and cpu.read_mem(ETH_TX_FRAMES, 8) == 1
          and cpu.read_mem(ETH_STATUS, 8) & ETH_ST_TX_DONE,
          "eth: TX padded+FCS wire frame captured exact")
    cpu.write_mem(ETH_STATUS, 8, ETH_ST_TX_DONE)
    # TX bad lengths / disabled / link-down complete with error.
    for _len in (13, ETH_MAX_FRAME + 1):
        cpu.write_mem(ETH_TX_LEN, 8, _len)
        cpu.write_mem(ETH_TX_GO, 8, 1)
    check(cpu.read_mem(ETH_TX_ERRORS, 8) == 2 and len(cpu.eth_out) == 1
          and cpu.read_mem(ETH_STATUS, 8)
          & (ETH_ST_TX_DONE | ETH_ST_ERROR),
          "eth: bad TX lengths error-complete, no frame")
    cpu.write_mem(ETH_CTRL, 8, 0)
    cpu.write_mem(ETH_TX_LEN, 8, 60)
    cpu.write_mem(ETH_TX_GO, 8, 1)
    cpu.eth_inject(eth_wire(_rxf))
    check(cpu.read_mem(ETH_TX_ERRORS, 8) == 3
          and cpu.read_mem(ETH_RX_OVERFLOW, 8) == 2,
          "eth: disabled TX errors, RX overflows")
    cpu = F64(mem_size=1 << 20, eth_link_up=False,
              eth_rx_frames=[eth_wire(_rxf)])
    check(cpu.read_mem(ETH_LINK, 8) == 0
          and not cpu.read_mem(ETH_STATUS, 8) & ETH_ST_LINK
          and cpu.read_mem(ETH_RX_OVERFLOW, 8) == 1,
          "eth: link down reported, RX dropped")
    cpu.write_mem(ETH_TX_LEN, 8, 60)
    cpu.write_mem(ETH_TX_GO, 8, 1)
    check(cpu.read_mem(ETH_TX_ERRORS, 8) == 1 and not cpu.eth_out,
          "eth: link-down TX error-completes")
    # MAC reprogram: filter follows the new address.
    cpu = F64(mem_size=1 << 20)
    cpu.write_mem(ETH_MAC_LO, 8, 0x44332211)
    cpu.write_mem(ETH_MAC_HI, 8, 0x6655)
    cpu.eth_inject(eth_wire(bytes([0x11, 0x22, 0x33, 0x44, 0x55, 0x66])
                            + _peer + b"\x08\x00" + bytes(46)))
    check(cpu.read_mem(ETH_RX_LEN, 8) == 60
          and cpu.read_mem(ETH_MAC_LO, 8) == 0x44332211,
          "eth: MAC reprogram + filter follows")


    # ---- Stage 6h audio I2S/PCM (DECISIONS #28) ----
    cpu = F64(mem_size=1 << 20)
    check(cpu.read_mem(AUDIO_CTRL, 8) == 0
          and cpu.read_mem(AUDIO_RATE, 8) == 48000
          and cpu.read_mem(AUDIO_FORMAT, 8) == 0
          and cpu.read_mem(AUDIO_CAPS, 8) == AUDIO_CAPS_VALUE
          and cpu.read_mem(AUDIO_STATUS, 8) == AUDIO_ST_VALID
          and cpu.read_mem(AUDIO_LEVEL, 8) == 0,
          "audio: reset stopped 48k S16 stereo, caps, valid")
    expect_access(cpu, lambda: cpu.read_mem(AUDIO_COMMIT, 8),
                  CAUSE["LOAD_ACCESS"], "audio: commit write-only")
    expect_access(cpu, lambda: cpu.write_mem(AUDIO_LEVEL, 8, 0),
                  CAUSE["STORE_ACCESS"], "audio: level read-only")
    expect_access(cpu, lambda: cpu.read_mem(AUDIO_BASE + 0x78, 8),
                  CAUSE["LOAD_ACCESS"], "audio: undefined offset faults")
    # AUDIO_BUF + AUDIO_BUF_SIZE is now the inference page (#35);
    # an undefined audio register offset still faults.
    expect_access(cpu, lambda: cpu.read_mem(AUDIO_BASE + 0x7F8, 8),
                  CAUSE["LOAD_ACCESS"], "audio: undefined offset faults")
    # Play 4 pattern frames, total 6: 2 silence underruns, exact.
    _pcm = b"".join((0x11111111 * (i + 1)).to_bytes(4, "little")
                    for i in range(4))
    for off in range(0, len(_pcm), 8):
        cpu.write_mem(AUDIO_BUF + off, 8,
                      int.from_bytes(_pcm[off:off + 8].ljust(8, b"\0"),
                                     "little"))
    check(cpu.read_mem(AUDIO_BUF, 8)
          == int.from_bytes(_pcm[:8], "little"),
          "audio: buffer window readback")
    cpu.write_mem(AUDIO_COMMIT, 8, 513)        # > 512-frame capacity
    check(cpu.read_mem(AUDIO_LEVEL, 8) == 0
          and cpu.read_mem(AUDIO_ERRORS, 8) == 1
          and cpu.read_mem(AUDIO_STATUS, 8) & AUDIO_ST_ERROR,
          "audio: overcommit rejected whole + error")
    cpu.write_mem(AUDIO_STATUS, 8, AUDIO_ST_ERROR)
    cpu.write_mem(AUDIO_COMMIT, 8, 4)
    cpu.write_mem(AUDIO_TOTAL, 8, 6)
    cpu.write_mem(AUDIO_WATERMARK, 8, 2)
    cpu.write_mem(AUDIO_IRQ_ENABLE, 8,
                  AUDIO_IRQ_LOW | AUDIO_IRQ_DONE | AUDIO_IRQ_UNDERRUN)
    cpu.write_mem(PLIC_PRIORITY[PLIC_SRC_AUDIO], 8, 5)
    cpu.write_mem(PLIC_ENABLE[0], 8, 1 << PLIC_SRC_AUDIO)
    cpu.write_mem(AUDIO_CTRL, 8, AUDIO_CTRL_ENABLE)
    check(cpu.read_mem(AUDIO_STATUS, 8)
          == AUDIO_ST_RUNNING | AUDIO_ST_VALID
          and cpu.read_mem(PLIC_PENDING, 8) == 0,
          "audio: running, level above watermark, no IRQ yet")
    cpu.write_mem(AUDIO_RATE, 8, 44100)        # while running: error
    check(cpu.read_mem(AUDIO_RATE, 8) == 48000
          and cpu.read_mem(AUDIO_ERRORS, 8) == 2,
          "audio: config write while running ignored + error")
    cpu._audio_tick(2)                          # level 4 -> 2 = low
    check(cpu.read_mem(AUDIO_STATUS, 8) & AUDIO_ST_LOW
          and cpu.read_mem(PLIC_PENDING, 8) == 1 << PLIC_SRC_AUDIO
          and cpu.read_mem(PLIC_CLAIM[0], 8) == PLIC_SRC_AUDIO,
          "audio: low watermark pends PLIC source 8, claim=8")
    cpu.write_mem(PLIC_CLAIM[0], 8, PLIC_SRC_AUDIO)
    cpu._audio_tick(10)
    check(bytes(cpu.audio_out) == _pcm + bytes(8)
          and cpu.read_mem(AUDIO_PLAYED, 8) == 4
          and cpu.read_mem(AUDIO_UNDERRUNS, 8) == 2
          and cpu.read_mem(AUDIO_LEVEL, 8) == 0
          and cpu.read_mem(AUDIO_HEAD, 8) == 4
          and cpu.read_mem(AUDIO_TAIL, 8) == 4
          and cpu.read_mem(AUDIO_CTRL, 8) == 0,
          "audio: bounded play exact samples + silence, auto-stop")
    check(cpu.read_mem(AUDIO_STATUS, 8)
          == AUDIO_ST_DONE | AUDIO_ST_UNDERRUN | AUDIO_ST_ERROR
          | AUDIO_ST_VALID,
          "audio: done+underrun+error stickies at completion")
    cpu.write_mem(AUDIO_STATUS, 8, AUDIO_ST_DONE | AUDIO_ST_UNDERRUN
                  | AUDIO_ST_ERROR)
    check(cpu.read_mem(AUDIO_STATUS, 8) == AUDIO_ST_VALID
          and cpu.read_mem(PLIC_PENDING, 8) == 0,
          "audio: W1C clears stickies + PLIC level")
    # Invalid rate start error-completes; fix and play U8 mono.
    cpu.write_mem(AUDIO_RATE, 8, 12345)
    check(not cpu.read_mem(AUDIO_STATUS, 8) & AUDIO_ST_VALID,
          "audio: invalid rate clears valid")
    cpu.write_mem(AUDIO_CTRL, 8, AUDIO_CTRL_ENABLE)
    check(cpu.read_mem(AUDIO_STATUS, 8)
          == AUDIO_ST_DONE | AUDIO_ST_ERROR
          and cpu.read_mem(AUDIO_ERRORS, 8) == 3
          and cpu.read_mem(AUDIO_CTRL, 8) == 0,
          "audio: invalid start done+error, enable auto-clears")
    cpu.write_mem(AUDIO_RATE, 8, 22050)
    cpu.write_mem(AUDIO_FORMAT, 8, 3)           # U8 mono: flushes FIFO
    check(cpu.read_mem(AUDIO_LEVEL, 8) == 0
          and cpu.read_mem(AUDIO_HEAD, 8) == 0,
          "audio: format change while stopped flushes")
    for i, b in enumerate(b"\x80\x90\xa0\xb0"):
        cpu.write_mem(AUDIO_BUF + i, 1, b)
    cpu.write_mem(AUDIO_COMMIT, 8, 4)
    cpu.write_mem(AUDIO_TOTAL, 8, 4)
    cpu.write_mem(AUDIO_CTRL, 8, AUDIO_CTRL_ENABLE)
    cpu._audio_tick(4)
    check(bytes(cpu.audio_out) == _pcm + bytes(8) + b"\x80\x90\xa0\xb0"
          and cpu.read_mem(AUDIO_PLAYED, 8) == 8
          and cpu.read_mem(AUDIO_UNDERRUNS, 8) == 2,
          "audio: U8 mono frames exact")
    # Continuous + stop + flush.
    cpu.write_mem(AUDIO_TOTAL, 8, 0)
    cpu.write_mem(AUDIO_COMMIT, 8, 2)
    cpu.write_mem(AUDIO_CTRL, 8, AUDIO_CTRL_ENABLE)
    cpu._audio_tick(3)                          # 2 real + 1 silence
    cpu.write_mem(AUDIO_CTRL, 8, 0)             # stop
    _n = len(cpu.audio_out)
    cpu._audio_tick(5)
    check(len(cpu.audio_out) == _n
          and cpu.read_mem(AUDIO_UNDERRUNS, 8) == 3,
          "audio: continuous underruns, stop halts stream")
    cpu.write_mem(AUDIO_COMMIT, 8, 3)
    cpu.write_mem(AUDIO_CTRL, 8, AUDIO_CTRL_FLUSH)
    check(cpu.read_mem(AUDIO_LEVEL, 8) == 0
          and cpu.read_mem(AUDIO_TAIL, 8) == 0,
          "audio: flush clears level/head/tail")

    # ---- Stage 8a/8b inference + blitter SoC (DECISIONS #35) ----
    cpu = F64(mem_size=1 << 20)
    check(cpu.read_mem(INF_BASE + ACCEL_CAPS, 8) == ACCEL_CAPS_VALUE
          and cpu.read_mem(BLIT_BASE + ACCEL_CAPS, 8)
          == ACCEL_CAPS_VALUE
          and cpu.read_mem(INF_BASE + ACCEL_STATUS, 8) == 0
          and cpu.read_mem(BLIT_BASE + ACCEL_RING_HEAD, 8) == 0,
          "accel: reset idle, caps, ring empty")
    expect_access(cpu, lambda: cpu.write_mem(
        INF_BASE + ACCEL_CAPS, 8, 0), CAUSE["STORE_ACCESS"],
        "accel: caps read-only")
    expect_access(cpu, lambda: cpu.read_mem(INF_BASE + 0x48, 8),
                  CAUSE["LOAD_ACCESS"],
                  "accel: inference reserved offset faults")
    expect_access(cpu, lambda: cpu.read_mem(BLIT_BASE + 0x50, 8),
                  CAUSE["LOAD_ACCESS"],
                  "accel: blitter reserved offset faults")
    # Direct inference: the standalone TB vector (shift 1, ReLU).
    cpu.mem[0x1000:0x1006] = bytes([1, 254, 3, 4, 5, 250])
    cpu.mem[0x1010:0x1016] = bytes([7, 8, 247, 10, 11, 244])
    for _off, _v in ((INF_A, 0x1000), (INF_B, 0x1010),
                     (INF_C, 0x1040), (INF_M, 2), (INF_K, 3),
                     (INF_N, 2), (INF_CFG, 0x101)):
        cpu.write_mem(INF_BASE + _off, 8, _v)
    cpu.write_mem(PLIC_PRIORITY[PLIC_SRC_INFERENCE], 8, 5)
    cpu.write_mem(PLIC_ENABLE[0], 8, 1 << PLIC_SRC_INFERENCE)
    cpu.write_mem(INF_BASE + ACCEL_CTRL, 8,
                  ACCEL_CTRL_IRQ | ACCEL_CTRL_START)
    check([int.from_bytes(cpu.mem[0x1040 + 4 * i:0x1044 + 4 * i],
                          "little", signed=True) for i in range(4)]
          == [29, 0, 0, 77]
          and cpu.read_mem(INF_BASE + ACCEL_STATUS, 8)
          == ACCEL_ST_DONE
          and cpu.read_mem(INF_BASE + ACCEL_COMPLETED, 8) == 1
          and cpu.read_mem(PLIC_PENDING, 8)
          == 1 << PLIC_SRC_INFERENCE
          and cpu.read_mem(PLIC_CLAIM[0], 8) == PLIC_SRC_INFERENCE,
          "accel: direct matmul exact, done, PLIC source 9 claim")
    cpu.write_mem(PLIC_CLAIM[0], 8, PLIC_SRC_INFERENCE)
    cpu.write_mem(INF_BASE + ACCEL_STATUS, 8, ACCEL_ST_DONE)
    check(cpu.read_mem(PLIC_PENDING, 8) == 0,
          "accel: W1C done drops PLIC level")
    # Invalid direct start (C misaligned): error-complete, no DMA.
    cpu.write_mem(INF_BASE + INF_C, 8, 0x1042)
    cpu.write_mem(INF_BASE + ACCEL_CTRL, 8,
                  ACCEL_CTRL_IRQ | ACCEL_CTRL_START)
    check(cpu.read_mem(INF_BASE + ACCEL_STATUS, 8)
          == ACCEL_ST_DONE | ACCEL_ST_ERROR
          | (ACCEL_ERR_ADDR << 8)
          and cpu.read_mem(INF_BASE + ACCEL_ERRORS, 8) == 1,
          "accel: misaligned C error-completes with code")
    cpu.write_mem(INF_BASE + ACCEL_STATUS, 8,
                  ACCEL_ST_DONE | ACCEL_ST_ERROR)
    # Direct blitter: alpha (standalone TB vector), then fill.
    cpu.mem[0x2000:0x2004] = (0xFF804020).to_bytes(4, "little")
    cpu.mem[0x2040:0x2044] = (0xFF102030).to_bytes(4, "little")
    for _off, _v in ((BLIT_SRC, 0x2000), (BLIT_DST, 0x2040),
                     (BLIT_SSTRIDE, 1), (BLIT_DSTRIDE, 1),
                     (BLIT_WIDTH, 1), (BLIT_HEIGHT, 1),
                     (BLIT_CFG, 128 * 256 + 2)):
        cpu.write_mem(BLIT_BASE + _off, 8, _v)
    cpu.write_mem(BLIT_BASE + ACCEL_CTRL, 8, ACCEL_CTRL_START)
    check(int.from_bytes(cpu.mem[0x2040:0x2044], "little")
          == 0xFF472F27, "accel: direct alpha blend exact")
    for _off, _v in ((BLIT_DST, 0x2080), (BLIT_DSTRIDE, 4),
                     (BLIT_WIDTH, 2), (BLIT_HEIGHT, 2),
                     (BLIT_CFG, 0), (BLIT_COLOUR, 0xFF112233)):
        cpu.write_mem(BLIT_BASE + _off, 8, _v)
    cpu.write_mem(BLIT_BASE + ACCEL_CTRL, 8, ACCEL_CTRL_START)
    check(all(int.from_bytes(cpu.mem[0x2080 + o:0x2084 + o],
                             "little") == 0xFF112233
              for o in (0, 4, 16, 20)),
          "accel: direct fill 2x2 stride 4 exact")
    # Command rings: inference ring of 4, two descriptors (second
    # bad op error-completes, ring advances); blitter ring copy.
    def _desc(ring, idx, words):
        cpu.mem[ring + idx * 64:ring + idx * 64 + 64] = b"".join(
            w.to_bytes(8, "little") for w in words)
    _desc(0x3000, 0, [1 | (7 << 32), 0x1000, 0x1010, 0x1080,
                      2 | (3 << 16) | (2 << 32) | (1 << 48)
                      | (1 << 56), 0, 0, 0])
    _desc(0x3000, 1, [9 | (8 << 32), 0, 0, 0, 0, 0, 0, 0])
    cpu.write_mem(INF_BASE + ACCEL_RING_BASE, 8, 0x3000)
    cpu.write_mem(INF_BASE + ACCEL_RING_SIZE, 8, 4)
    cpu.write_mem(INF_BASE + ACCEL_CTRL, 8,
                  ACCEL_CTRL_IRQ | ACCEL_CTRL_RING)
    cpu.write_mem(INF_BASE + ACCEL_RING_TAIL, 8, 2)
    check(cpu.read_mem(INF_BASE + ACCEL_RING_HEAD, 8) == 2
          and int.from_bytes(cpu.mem[0x3000 + 48:0x3000 + 56],
                             "little") == 1 | (7 << 32)
          and int.from_bytes(cpu.mem[0x3040 + 48:0x3040 + 56],
                             "little")
          == 1 | (ACCEL_ERR_OP << 8) | (8 << 32)
          and [int.from_bytes(cpu.mem[0x1080 + 4 * i:
                                      0x1084 + 4 * i],
                              "little", signed=True)
               for i in range(4)] == [29, 0, 0, 77],
          "accel: ring matmul + bad-op completion words, head=2")
    # Wrap: submit descriptors 2,3 then tail wraps to 1 (size 4,
    # head 2 -> consumes 2,3,0; descriptor 0 reruns the matmul).
    _desc(0x3000, 2, [1 | (9 << 32), 0x1000, 0x1010, 0x10C0,
                      1 | (3 << 16) | (1 << 32), 0, 0, 0])
    _desc(0x3000, 3, [1 | (10 << 32), 0x1000, 0x1010, 0x10C4,
                      1 | (3 << 16) | (1 << 32) | (32 << 48),
                      0, 0, 0])          # shift 32: DIMS error
    cpu.write_mem(INF_BASE + ACCEL_RING_TAIL, 8, 1)
    check(cpu.read_mem(INF_BASE + ACCEL_RING_HEAD, 8) == 1
          and int.from_bytes(cpu.mem[0x10C0:0x10C4], "little",
                             signed=True) == -36  # 1*7-2*8+3*-9
          and int.from_bytes(cpu.mem[0x30F0:0x30F8],
                             "little")
          == 1 | (ACCEL_ERR_DIMS << 8) | (10 << 32),
          "accel: ring wraps, shift>31 descriptor error-completes")
    # Bad tail (>= size) rejected; ring disable resets head/tail.
    _errs = cpu.read_mem(INF_BASE + ACCEL_ERRORS, 8)
    cpu.write_mem(INF_BASE + ACCEL_RING_TAIL, 8, 4)
    check(cpu.read_mem(INF_BASE + ACCEL_RING_TAIL, 8) == 1
          and cpu.read_mem(INF_BASE + ACCEL_ERRORS, 8) == _errs + 1,
          "accel: tail >= ring size rejected + error")
    cpu.write_mem(INF_BASE + ACCEL_CTRL, 8, ACCEL_CTRL_IRQ)
    check(cpu.read_mem(INF_BASE + ACCEL_RING_HEAD, 8) == 0
          and cpu.read_mem(INF_BASE + ACCEL_RING_TAIL, 8) == 0,
          "accel: ring disable resets head/tail")
    # Blitter ring: copy 2x1, PLIC source 10.
    cpu.mem[0x2100:0x2108] = (0xFF010203).to_bytes(4, "little") \
        + (0xFF040506).to_bytes(4, "little")
    _desc(0x3200, 0, [1 | (3 << 32), 0x2100, 0x2140,
                      2 | (2 << 16) | (2 << 32) | (1 << 48),
                      1, 0, 0, 0])
    cpu.write_mem(BLIT_BASE + ACCEL_RING_BASE, 8, 0x3200)
    cpu.write_mem(BLIT_BASE + ACCEL_RING_SIZE, 8, 2)
    cpu.write_mem(PLIC_PRIORITY[PLIC_SRC_BLITTER], 8, 6)
    cpu.write_mem(PLIC_ENABLE[0], 8, 1 << PLIC_SRC_BLITTER)
    cpu.write_mem(BLIT_BASE + ACCEL_CTRL, 8,
                  ACCEL_CTRL_IRQ | ACCEL_CTRL_RING)
    cpu.write_mem(BLIT_BASE + ACCEL_RING_TAIL, 8, 1)
    check(cpu.mem[0x2140:0x2148] == cpu.mem[0x2100:0x2108]
          and cpu.read_mem(PLIC_CLAIM[0], 8) == PLIC_SRC_BLITTER,
          "accel: blitter ring copy exact, PLIC source 10 claim")
    cpu.write_mem(PLIC_CLAIM[0], 8, PLIC_SRC_BLITTER)

    # ---- Stage 6b SD-over-SPI (DECISIONS #19) ----
    cpu = F64(mem_size=1 << 20)
    check(cpu.read_mem(SD_STATUS, 8) == 0xFF0000,
          "sd: reset status (r1=none)")
    check(cpu.read_mem(SD_CAPACITY, 8) == 0,
          "sd: capacity 0 before init")
    expect_access(cpu, lambda: cpu.read_mem(SD_CONTROL, 8),
                  CAUSE["LOAD_ACCESS"], "sd: control write-only")
    expect_access(cpu, lambda: cpu.write_mem(SD_CAPACITY, 8, 1),
                  CAUSE["STORE_ACCESS"], "sd: capacity read-only")
    expect_access(cpu, lambda: cpu.read_mem(SD_BASE + 0x30, 8),
                  CAUSE["LOAD_ACCESS"], "sd: undefined offset faults")
    expect_access(
        cpu, lambda: cpu.read_mem(SD_BUFFER + SD_BLOCK_SIZE, 8),
        CAUSE["LOAD_ACCESS"], "sd: past buffer window faults")
    # READ before INIT completes with NOT_INIT, buffer untouched.
    cpu.write_mem(SD_BUFFER, 8, 0xDEADBEEF)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    st = cpu.read_mem(SD_STATUS, 8)
    check(st & SD_ST_DONE and st & SD_ST_ERROR
          and (st >> 8) & 0xFF == SD_ERR_NOT_INIT
          and (st >> 24) & 0xFF == SD_CMD_READ,
          "sd: read before init -> NOT_INIT")
    check(cpu.read_mem(SD_BUFFER, 8) == 0xDEADBEEF,
          "sd: failed read leaves buffer")
    # W1C: clear DONE only, then ERROR (code clears with it).
    cpu.write_mem(SD_STATUS, 8, SD_ST_DONE)
    st = cpu.read_mem(SD_STATUS, 8)
    check(not st & SD_ST_DONE and st & SD_ST_ERROR,
          "sd: status W1C done")
    cpu.write_mem(SD_STATUS, 8, SD_ST_ERROR | SD_ST_READY)
    st = cpu.read_mem(SD_STATUS, 8)
    check(not st & SD_ST_ERROR and (st >> 8) & 0xFF == 0
          and not st & SD_ST_READY, "sd: status W1C error+code")
    # INIT, capacity, pattern read at LBA 3.
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_INIT)
    st = cpu.read_mem(SD_STATUS, 8)
    check(st & SD_ST_DONE and st & SD_ST_READY and st & SD_ST_CCS
          and not st & SD_ST_ERROR and (st >> 16) & 0xFF == 0,
          "sd: init done/ready/ccs")
    check(cpu.read_mem(SD_CAPACITY, 8) == SD_DEFAULT_BLOCKS,
          "sd: capacity after init")
    cpu.write_mem(SD_LBA, 8, 3)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    check(cpu.read_mem(SD_BUFFER, 1) == sd_pattern_byte(3, 0)
          and cpu.read_mem(SD_BUFFER + 511, 1) == sd_pattern_byte(3, 511)
          and cpu.read_mem(SD_BUFFER + 8, 8) == int.from_bytes(
              bytes(sd_pattern_byte(3, 8 + i) for i in range(8)),
              "little"),
          "sd: CMD17 pattern block into buffer")
    # Buffer window widths + LBA partial merge.
    cpu.write_mem(SD_BUFFER + 16, 2, 0xBEEF)
    cpu.write_mem(SD_BUFFER + 18, 1, 0x5A)
    check(cpu.read_mem(SD_BUFFER + 16, 4) & 0xFFFFFF == 0x5ABEEF,
          "sd: buffer byte/halfword stores")
    cpu.write_mem(SD_LBA, 8, 0x12345678)
    cpu.write_mem(SD_LBA, 1, 0x05)
    check(cpu.read_mem(SD_LBA, 8) == 0x12345605,
          "sd: lba partial store merges")
    # WRITE then read back; neighbouring block unchanged.
    cpu.write_mem(SD_BUFFER, 8, 0x1122334455667788)
    cpu.write_mem(SD_LBA, 8, 5)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_WRITE)
    check(cpu.read_mem(SD_STATUS, 8) & SD_ST_DONE
          and not cpu.read_mem(SD_STATUS, 8) & SD_ST_ERROR,
          "sd: CMD24 done")
    cpu.write_mem(SD_BUFFER, 8, 0)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    check(cpu.read_mem(SD_BUFFER, 8) == 0x1122334455667788,
          "sd: write/readback round-trip")
    cpu.write_mem(SD_LBA, 8, 4)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    check(cpu.read_mem(SD_BUFFER, 1) == sd_pattern_byte(4, 0),
          "sd: neighbouring block untouched")
    # Bad LBA: R1 address error; bad command; NOP is a no-op.
    cpu.write_mem(SD_LBA, 8, SD_DEFAULT_BLOCKS)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    st = cpu.read_mem(SD_STATUS, 8)
    check((st >> 8) & 0xFF == SD_ERR_BAD_LBA
          and (st >> 16) & 0xFF == 0x20 and st & SD_ST_READY,
          "sd: bad lba -> BAD_LBA r1=0x20, still ready")
    cpu.write_mem(SD_CONTROL, 8, 7)
    st = cpu.read_mem(SD_STATUS, 8)
    check((st >> 8) & 0xFF == SD_ERR_BAD_CMD
          and (st >> 24) & 0xFF == 7, "sd: bad command")
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_NOP)
    check(cpu.read_mem(SD_STATUS, 8) == st, "sd: nop leaves status")
    # PLIC source 3: irq_enable & DONE level, claim/complete.
    cpu.write_mem(SD_IRQ_ENABLE, 8, 1)
    check(cpu.read_mem(PLIC_PENDING, 8) == (1 << PLIC_SRC_SD),
          "sd: plic source 3 pends on done")
    cpu.write_mem(PLIC_PRIORITY[PLIC_SRC_SD], 8, 4)
    cpu.write_mem(PLIC_ENABLE[0], 8, 1 << PLIC_SRC_SD)
    check(cpu.read_mem(PLIC_CLAIM[0], 8) == PLIC_SRC_SD,
          "sd: plic claim returns 3")
    cpu.write_mem(SD_STATUS, 8, SD_ST_DONE)
    cpu.write_mem(PLIC_CLAIM[0], 8, PLIC_SRC_SD)
    check(cpu.read_mem(PLIC_PENDING, 8) == 0,
          "sd: clear done + complete silences source 3")
    cpu.write_mem(SD_CLK_DIV, 8, 3)
    check(cpu.read_mem(SD_CLK_DIV, 8) == 3, "sd: clk_div rw")
    # Empty slot: INIT times out, READ then reports NOT_INIT.
    cpu = F64(mem_size=1 << 20, sd_present=False)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_INIT)
    st = cpu.read_mem(SD_STATUS, 8)
    check((st >> 8) & 0xFF == SD_ERR_TIMEOUT
          and (st >> 16) & 0xFF == 0xFF and not st & SD_ST_READY
          and cpu.read_mem(SD_CAPACITY, 8) == 0,
          "sd: no card init -> TIMEOUT")
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_WRITE)
    check((cpu.read_mem(SD_STATUS, 8) >> 8) & 0xFF == SD_ERR_NOT_INIT,
          "sd: no card write -> NOT_INIT")
    # Supplied card image + smaller capacity.
    cpu = F64(mem_size=1 << 20, sd_blocks=2,
              sd_card=bytes(range(256)) * 4)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_INIT)
    check(cpu.read_mem(SD_CAPACITY, 8) == 2, "sd: small card capacity")
    cpu.write_mem(SD_LBA, 8, 1)
    cpu.write_mem(SD_CONTROL, 8, SD_CMD_READ)
    check(cpu.read_mem(SD_BUFFER, 4) == 0x03020100,
          "sd: supplied card image read")

    # ---- Stage 6c PS/2 keyboard + mouse (DECISIONS #20) ----
    cpu = F64(mem_size=1 << 20, ps2_kbd_in=bytes([0x1C, 0xF0, 0x1C]),
              ps2_mouse_in=bytes([0x08, 0x05, 0xFB]))
    kb, ms = PS2_PORTS
    check(cpu.read_mem(kb["count"], 8) == 3
          and cpu.read_mem(kb["status"], 8) == 3, "ps2: kbd count/status")
    check([cpu.read_mem(kb["data"], 1) for _ in range(3)]
          == [0x1C, 0xF0, 0x1C], "ps2: kbd scancodes pop in order")
    check(cpu.read_mem(kb["data"], 1) == 0
          and cpu.read_mem(kb["status"], 8) == 2, "ps2: empty reads 0")
    check([cpu.read_mem(ms["data"], 1) for _ in range(3)]
          == [0x08, 0x05, 0xFB], "ps2: mouse packet pops")
    cpu.write_mem(kb["data"], 1, 0xED); cpu.write_mem(ms["data"], 1, 0xF4)
    check(bytes(cpu.ps2_out[0]) == b"\xed"
          and bytes(cpu.ps2_out[1]) == b"\xf4", "ps2: TX capture")
    expect_access(cpu, lambda: cpu.write_mem(kb["count"], 8, 1),
                  CAUSE["STORE_ACCESS"], "ps2: count read-only")
    expect_access(cpu, lambda: cpu.read_mem(PS2_BASE + 0x28, 8),
                  CAUSE["LOAD_ACCESS"], "ps2: undefined offset faults")
    # Overflow: 20 bytes into 16-deep FIFO, first 16 kept, W1C clears.
    cpu = F64(mem_size=1 << 20, ps2_kbd_in=bytes(range(20)))
    check(cpu.read_mem(kb["count"], 8) == 16
          and cpu.read_mem(kb["status"], 8) & PS2_ST_OVERFLOW,
          "ps2: overflow drops + sticky")
    check(cpu.read_mem(kb["data"], 1) == 0
          and cpu.read_mem(kb["count"], 8) == 15, "ps2: fifo head kept")
    cpu.write_mem(kb["status"], 8, PS2_ST_OVERFLOW)
    check(not cpu.read_mem(kb["status"], 8) & PS2_ST_OVERFLOW,
          "ps2: overflow W1C")
    # PLIC sources 4/5 + control reset/disable.
    cpu.write_mem(kb["irq_enable"], 8, 1)
    cpu.write_mem(ms["irq_enable"], 8, 1)
    cpu._ps2_rx(1, 0x09)
    check(cpu.read_mem(PLIC_PENDING, 8)
          == (1 << PLIC_SRC_PS2_KBD) | (1 << PLIC_SRC_PS2_MOUSE),
          "ps2: plic sources 4/5 pend")
    cpu.write_mem(kb["control"], 8, 3)   # enable + reset FIFO
    check(cpu.read_mem(kb["count"], 8) == 0, "ps2: control reset fifo")
    cpu.write_mem(ms["control"], 8, 0)   # disable drops RX
    cpu._ps2_rx(1, 0x0A)
    check(cpu.read_mem(ms["count"], 8) == 0, "ps2: disabled drops rx")

    # ---- Atomics: LR/SC/AMO (DECISIONS #21) ----
    def atomic_cpu(words, poke=None, dispatch=False):
        cpu = F64(mem_size=1 << 20, dispatch_traps=dispatch)
        cpu.load_program(words + [enc_i("SYSTEM", 0, 0,
                                        SYS_FUNCT["EBREAK"])])
        cpu.regs[10] = 0x8000                 # a0 = scratch
        if poke:
            for addr, val in poke.items():
                cpu.mem[addr:addr + 8] = (val & MASK64).to_bytes(
                    8, "little")
        cpu.run()
        return cpu

    def mem64(cpu, addr=0x8000):
        return int.from_bytes(cpu.mem[addr:addr + 8], "little")

    # LR.W sign-extends, SC.W succeeds (rd=0), upper word kept.
    cpu = atomic_cpu([enc_atomic("LR", 11, 10, size="W", aq=True),
                      enc_u("LI20", 12, 7),
                      enc_atomic("SC", 13, 10, 12, size="W", rl=True)],
                     {0x8000: 0xDEADBEEF80000001})
    check(cpu.regs[11] == 0xFFFFFFFF80000001, "lr.w sign-extends")
    check(cpu.regs[13] == 0 and mem64(cpu) == 0xDEADBEEF00000007,
          "sc.w success, upper word preserved")
    # SC with no reservation fails (rd=1), stores nothing; an SC
    # attempt consumes the reservation (second SC fails too).
    cpu = atomic_cpu([enc_u("LI20", 12, 9),
                      enc_atomic("SC", 13, 10, 12),
                      enc_atomic("LR", 11, 10),
                      enc_atomic("SC", 14, 10, 12),
                      enc_atomic("SC", 15, 10, 12)],
                     {0x8000: 5})
    check(cpu.regs[13] == 1 and cpu.regs[14] == 0
          and cpu.regs[15] == 1 and mem64(cpu) == 9,
          "sc no-reservation fails, sc consumes reservation")
    # Plain store to another offset in the same 32 B line loses
    # the reservation; a store to a different line does not.
    cpu = atomic_cpu([enc_atomic("LR", 11, 10),
                      enc_s("SD", 0, 10, 16),
                      enc_u("LI20", 12, 9),
                      enc_atomic("SC", 13, 10, 12),
                      enc_atomic("LR", 11, 10),
                      enc_s("SD", 0, 10, 64),
                      enc_atomic("SC", 14, 10, 12)],
                     {0x8000: 5})
    check(cpu.regs[13] == 1 and cpu.regs[14] == 0
          and mem64(cpu) == 9,
          "store same line loses reservation, other line keeps it")
    # AMO to the reserved line loses it; AMO elsewhere keeps it.
    cpu = atomic_cpu([enc_u("LI20", 12, 1),
                      enc_atomic("LR", 11, 10),
                      enc_amo("ADD", 13, 10, 12),
                      enc_atomic("SC", 14, 10, 12),
                      enc_atomic("LR", 11, 10),
                      enc_i("ADDI", 16, 10, 64),
                      enc_amo("ADD", 13, 16, 12),
                      enc_atomic("SC", 15, 10, 12)],
                     {0x8000: 5})
    check(cpu.regs[14] == 1 and cpu.regs[15] == 0,
          "amo same line loses reservation, other line keeps it")
    # CACHE invalidate of the reserved line loses it; clean not.
    cpu = atomic_cpu([enc_u("LI20", 12, 9),
                      enc_atomic("LR", 11, 10),
                      enc_i("CACHE", 0, 10, 0),
                      enc_atomic("SC", 13, 10, 12),
                      enc_atomic("LR", 11, 10),
                      enc_i("CACHE", 0, 10, 1),
                      enc_atomic("SC", 14, 10, 12)],
                     {0x8000: 5})
    check(cpu.regs[13] == 0 and cpu.regs[14] == 1,
          "cache clean keeps, invalidate loses reservation")
    # Trap entry + ERET between LR and SC loses the reservation.
    prog = [NOP] * 0x80
    prog[0] = enc_u("LI20", 10, 0x8000)
    prog[1] = enc_u("LI20", 28, 0x100)
    prog[2] = enc_i("CSRRW", 0, 28, CSR["stvec"])
    prog[3] = enc_atomic("LR", 11, 10)
    prog[4] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ECALL"])
    prog[5] = enc_u("LI20", 12, 9)
    prog[6] = enc_atomic("SC", 13, 10, 12)
    prog[7] = enc_i("CSRRW", 0, 0, CSR["stvec"])   # EBREAK halts
    prog[8] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
    prog[0x40] = enc_i("CSRRS", 6, 0, CSR["sepc"])   # handler 0x100
    prog[0x41] = enc_i("ADDI", 6, 6, 4)
    prog[0x42] = enc_i("CSRRW", 0, 6, CSR["sepc"])
    prog[0x43] = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(prog)
    cpu.mem[0x8000:0x8008] = (5).to_bytes(8, "little")
    check(cpu.run() == "ebreak" and cpu.regs[13] == 1
          and mem64(cpu) == 5,
          "trap/eret between lr and sc loses reservation")
    # Every AMO operation, .W and .D, old value + stored result.
    for size, old, operand in (("W", 0xFFFFFFF0, 0x20),
                               ("D", 0xFFFFFFFFFFFFFFF0, 0x20)):
        bits = 32 if size == "W" else 64
        mask = (1 << bits) - 1
        want = {"ADD": (old + operand) & mask, "SWAP": operand,
                "XOR": old ^ operand, "AND": old & operand,
                "OR": old | operand, "MIN": old, "MAX": operand,
                "MINU": operand, "MAXU": old}
        for name, new in want.items():
            cpu = atomic_cpu(
                [enc_u("LI20", 12, operand),
                 enc_amo(name, 11, 10, 12, size=size,
                         aq=True, rl=True)],
                {0x8000: old | (0xABCDEF00 << 32 if size == "W"
                               else 0)})
            stored = mem64(cpu) & mask
            check(cpu.regs[11] == _sext(old, bits) & MASK64
                  and stored == new,
                  f"amo{name.lower()}.{size.lower()} old+new")
            if size == "W":
                check(mem64(cpu) >> 32 == 0xABCDEF00,
                      f"amo{name.lower()}.w keeps upper word")
    # Illegal encodings: size codes, LR/SC operation, LR rs2,
    # AMO operation > 8.
    for word, label in [
            (enc_r("LR", 11, 10, 0, 0), "lr size 0"),
            (enc_r("LR", 11, 10, 0, (7 << 7)), "lr size 7"),
            (enc_r("LR", 11, 10, 0, (3 << 7) | 1), "lr operation"),
            (enc_r("LR", 11, 10, 12, 3 << 7), "lr rs2 nonzero"),
            (enc_r("SC", 11, 10, 12, (3 << 7) | 2), "sc operation"),
            (enc_r("AMO", 11, 10, 12, (2 << 7) | 9), "amo op 9"),
            (enc_r("AMO", 11, 10, 12, (1 << 7) | 0), "amo size 1")]:
        expect_trap([enc_u("LI20", 10, 0x8000), word],
                    CAUSE["ILLEGAL"], f"illegal {label}")
    # Misaligned: LR load cause, SC/AMO store cause, tval = addr.
    for word, cause, label in [
            (enc_atomic("LR", 11, 10, size="W"),
             CAUSE["MISALIGNED_LOAD"], "lr.w misaligned"),
            (enc_atomic("SC", 11, 10, 12),
             CAUSE["MISALIGNED_STORE"], "sc.d misaligned"),
            (enc_amo("ADD", 11, 10, 12, size="W"),
             CAUSE["MISALIGNED_STORE"], "amoadd.w misaligned")]:
        t = expect_trap([enc_u("LI20", 10, 0x8002), word], cause,
                        label)
        check(t.tval == 0x8002, f"{label} tval")
    # MMIO atomics fault, no side effect (UART TX stays empty).
    for word, cause, label in [
            (enc_atomic("LR", 11, 10), CAUSE["LOAD_ACCESS"],
             "lr.d uart"),
            (enc_atomic("SC", 11, 10, 12), CAUSE["STORE_ACCESS"],
             "sc.d uart"),
            (enc_amo("SWAP", 11, 10, 12, size="W"),
             CAUSE["STORE_ACCESS"], "amoswap.w uart")]:
        cpu = F64(mem_size=1 << 20)
        cpu.load_program([enc_u("LUI", 10, UART_DATA >> 12), word])
        try:
            cpu.run(max_steps=10)
            check(False, f"{label}: no trap")
        except Trap as t:
            check(t.cause == cause and not cpu.uart_out,
                  f"{label} faults, no side effect")
    # PMP: locked R+X region -- LR ok, AMO/SC store-access fault.
    cpu = atomic_cpu(
        [enc_u("LI20", 28, 0x1FFFF),
         enc_i("CSRRW", 0, 28, CSR["pmpaddr0"]),
         enc_u("LI20", 28, 0x9D),     # lock|NAPOT|R|X over 1 MiB
         enc_i("CSRRW", 0, 28, CSR["pmpcfg0"]),
         enc_atomic("LR", 11, 10)],
        {0x8000: 5})
    check(cpu.regs[11] == 5, "lr under locked R+X PMP ok")
    for word, label in [(enc_amo("ADD", 11, 10, 12), "amo"),
                        (enc_atomic("SC", 11, 10, 12), "sc")]:
        expect_trap(
            [enc_u("LI20", 28, 0x1FFFF),
             enc_i("CSRRW", 0, 28, CSR["pmpaddr0"]),
             enc_u("LI20", 28, 0x9D),
             enc_i("CSRRW", 0, 28, CSR["pmpcfg0"]),
             enc_u("LI20", 10, 0x8000), word],
            CAUSE["STORE_ACCESS"], f"{label} denied by locked PMP")
    # Locked W+X region: LR/AMO read denial is a load-access
    # fault; SC (write-only check) proceeds and fails cleanly.
    for word, label in [(enc_atomic("LR", 11, 10), "lr"),
                        (enc_amo("ADD", 11, 10, 12), "amo")]:
        expect_trap(
            [enc_u("LI20", 28, 0x1FFFF),
             enc_i("CSRRW", 0, 28, CSR["pmpaddr0"]),
             enc_u("LI20", 28, 0x9E),   # lock|NAPOT|W|X over 1 MiB
             enc_i("CSRRW", 0, 28, CSR["pmpcfg0"]),
             enc_u("LI20", 10, 0x8000), word],
            CAUSE["LOAD_ACCESS"], f"{label} read denied by locked PMP")
    cpu = atomic_cpu(
        [enc_u("LI20", 28, 0x1FFFF),
         enc_i("CSRRW", 0, 28, CSR["pmpaddr0"]),
         enc_u("LI20", 28, 0x9E),
         enc_i("CSRRW", 0, 28, CSR["pmpcfg0"]),
         enc_atomic("SC", 13, 10, 12)],
        {0x8000: 5})
    check(cpu.regs[13] == 1 and mem64(cpu) == 5,
          "sc under locked W+X PMP fails without storing")

    print(f"PASS {n} checks (f64_model self-test)")
    return n


if __name__ == "__main__":
    self_test()
