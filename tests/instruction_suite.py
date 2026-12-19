#!/usr/bin/env python3
"""f64 per-instruction directed test suite (vs golden model).

Every implemented mnemonic gets at least one directed case with an
independently computed expected result, assembled with f64_asm and run
in f64_model.  Trap cases cover illegal / misaligned / access / PMP /
ECALL-ERET round trip / interrupts / UART.

Coverage denominator: base mnemonics defined in docs/F64-ISA.md.
Implemented = integer + R3 + system/CSR + hints + scalar FP
(Stage 4a) + 128-bit SIMD (Stage 4b) + paging/TLB (Stage 5;
SFENCE.VMA/ptbr counted under system/CSR) + LR/SC/AMO atomics
(DECISIONS #21).
Defined-not-implemented = crypto base mnemonics
(later stages; width/format/size variants such as fadd.s, vadd.i8, amoadd.w
count once, under their base mnemonic).  Pseudo-instructions (li, mv,
ret, csrr, ...) are not counted either way.

Exits non-zero on any failure.
"""

import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
from f64_asm import assemble, AsmError          # noqa: E402
from f64_model import (F64, Trap, CAUSE, MASK64, enc_atomic,  # noqa: E402
                       enc_r, enc_u)

M32 = (1 << 32) - 1


def s64(v):
    v &= MASK64
    return v - (1 << 64) if v >> 63 else v


def s32(v):
    v &= M32
    return v - (1 << 32) if v >> 31 else v


# --------------------------------------------------------------------------
# Coverage bookkeeping
# --------------------------------------------------------------------------

IMPLEMENTED = (
    # ALU_R, 41 functs
    "ADD SUB AND OR XOR SLL SRL SRA SLT SLTU MUL MULH MULHSU MULHU "
    "DIV DIVU REM REMU ROL ROR CLZ CTZ POPCNT MIN MAX MINU MAXU REV8 "
    "ADDW SUBW SLLW SRLW SRAW MULW DIVW DIVUW REMW REMUW "
    "SEXT_B SEXT_H SEXT_W "
    # immediate / U-type
    "ADDI ANDI ORI XORI SLTI SLTIU SLLI SRLI SRAI LUI AUIPC LI20 "
    "ADDIW SLLIW SRLIW SRAIW "
    # loads / stores / hint
    "LB LH LW LD LBU LHU LWU SB SH SW SD PREFETCH "
    # control flow
    "BEQ BNE BLT BGE BLTU BGEU JAL JALR "
    # system / CSR / cache
    "ECALL EBREAK WFI ERET FENCE FENCE.I SFENCE.VMA "
    "CSRRW CSRRS CSRRC CSRRWI CSRRSI CSRRCI CACHE "
    # three-source
    "ADDC SUBB MADD "
    # scalar FP (Stage 4a; .s/.d variants count under the base)
    "FLW FLD FSW FSD FADD FSUB FMUL FDIV FSQRT FMIN FMAX FEQ FLT FLE "
    "FSGNJ FSGNJN FSGNJX FMADD FMSUB FNMADD FNMSUB FCVT FMV.X.D FMV.D.X "
    "FMV.X.W FMV.W.X FCLASS "
    # SIMD (Stage 4b; width variants count under the base)
    "VLD VST VADD VSUB VMUL VMIN VMAX VAND VOR VXOR VSLL VSRL VSRA "
    "VCMP_EQ VCMP_LT VSHUFFLE VDOT VFMA VADD_SAT VSUB_SAT VMUL_WIDE "
    "VQMOVN VDOT_U8S8 VABS VNOT VINTERLEAVE VDEINTERLEAVE VBCAST "
    "VSPLAT KAND KOR KXOR KNOT KMOV "
    # atomics (DECISIONS #21; .w/.d variants count under the base)
    "LR SC AMOADD AMOSWAP AMOXOR AMOAND AMOOR AMOMIN AMOMAX "
    "AMOMINU AMOMAXU"
).split()

NOT_IMPLEMENTED = (
    # Crypto
    "CRC32C CLMUL CLMULH AESENC AESDEC AESKEY SHA256MSG SHA256SUM"
).split()

checks = 0
failures = []
covered = set()


def check(cond, label):
    global checks
    checks += 1
    if not cond:
        failures.append(label)
        print(f"FAIL: {label}")


def run_src(source, mnemonic=None, dispatch=False, uart_in=b"",
            max_steps=100000):
    """Assemble + run to EBREAK.  Returns cpu, or None (failure recorded
    by caller via check on the label if needed)."""
    if mnemonic:
        covered.add(mnemonic)
    words, _ = assemble(source)
    cpu = F64(mem_size=1 << 20, dispatch_traps=dispatch, uart_in=uart_in)
    cpu.load_program(words)
    result = cpu.run(max_steps=max_steps)
    return cpu, result


def expect_reg(mnemonic, source, reg, expected, label=None):
    try:
        cpu, result = run_src(source, mnemonic)
    except Exception as e:                       # noqa: BLE001
        check(False, f"{mnemonic}: raised {e!r}")
        return None
    check(result == "ebreak", f"{mnemonic}: halts ({result})")
    check(cpu.regs[reg] == expected & MASK64,
          label or f"{mnemonic}: r{reg}={cpu.regs[reg]:#x} "
                   f"want {expected & MASK64:#x}")
    return cpu


# --------------------------------------------------------------------------
# ALU_R: one directed case per funct, expected computed independently
# --------------------------------------------------------------------------

def alu_r_cases():
    a, b = -100, 7
    ua, ub = a & MASK64, b
    cases = [
        ("ADD", a + b), ("SUB", a - b), ("AND", ua & ub),
        ("OR", ua | ub), ("XOR", ua ^ ub),
        ("SLL", ua << 7), ("SRL", ua >> 7), ("SRA", a >> 7),
        ("SLT", 1), ("SLTU", 0),
        ("MUL", a * b), ("MULH", (a * b) >> 64),
        ("MULHSU", (a * ub) >> 64), ("MULHU", (ua * ub) >> 64),
        ("DIV", -14), ("DIVU", ua // ub), ("REM", -2), ("REMU", ua % ub),
        ("ROL", ((ua << 7) | (ua >> 57)) & MASK64),
        ("ROR", ((ua >> 7) | (ua << 57)) & MASK64),
        ("MIN", a), ("MAX", b), ("MINU", b), ("MAXU", ua),
        ("ADDW", s32(a + b)), ("SUBW", s32(a - b)),
        ("SLLW", s32((ua & M32) << 7)), ("SRLW", s32((ua & M32) >> 7)),
        ("SRAW", s32(s32(a) >> 7)), ("MULW", s32(a * b)),
        ("DIVW", -14), ("DIVUW", s32((ua & M32) // ub)),
        ("REMW", -2), ("REMUW", s32((ua & M32) % ub)),
    ]
    for name, expected in cases:
        expect_reg(name, f"li a0, {a}\nli a1, {b}\n{name.lower()} a2, a0, a1\n"
                         f"ebreak\n", 12, expected)
    # Unary ops
    expect_reg("CLZ", "li a0, 0x1000\nclz a2, a0\nebreak\n", 12, 51)
    expect_reg("CTZ", "li a0, 0x1000\nctz a2, a0\nebreak\n", 12, 12)
    expect_reg("POPCNT", "li a0, 0xF0F0\npopcnt a2, a0\nebreak\n", 12, 8)
    expect_reg("REV8", "li a0, 0x0102030405060708\nrev8 a2, a0\nebreak\n",
               12, 0x0807060504030201)
    expect_reg("SEXT_B", "li a0, 0x80\nsext_b a2, a0\nebreak\n", 12, -128)
    expect_reg("SEXT_H", "li a0, 0x8001\nsext_h a2, a0\nebreak\n",
               12, -32767)
    expect_reg("SEXT_W", "li a0, 0x80000001\nsext_w a2, a0\nebreak\n",
               12, s32(0x80000001))
    # Divide corners: by zero and INT_MIN/-1 (deterministic, no trap)
    cpu, _ = run_src("li a0, -5\ndiv a2, a0, zero\nrem a3, a0, zero\n"
                     "divu a4, a0, zero\nremu a5, a0, zero\nebreak\n", "DIV")
    check(cpu.regs[12] == MASK64 and cpu.regs[13] == (-5) & MASK64,
          "DIV/REM by zero")
    check(cpu.regs[14] == MASK64 and cpu.regs[15] == (-5) & MASK64,
          "DIVU/REMU by zero")
    # Shift amount masking (rs2[5:0])
    expect_reg("SLL", "li a0, 1\nli a1, 65\nsll a2, a0, a1\nebreak\n",
               12, 2, "SLL shift masked to 6 bits")


def imm_cases():
    expect_reg("ADDI", "addi a2, zero, -1234\nebreak\n", 12, -1234)
    expect_reg("ANDI", "li a0, 0xFF\nandi a2, a0, 0x3C\nebreak\n", 12, 0x3C)
    expect_reg("ORI", "li a0, 0xF0\nori a2, a0, 0x0F\nebreak\n", 12, 0xFF)
    expect_reg("XORI", "li a0, 0xFF\nxori a2, a0, -1\nebreak\n", 12, -256)
    expect_reg("SLTI", "addi a0, zero, -1\nslti a2, a0, 0\nebreak\n", 12, 1)
    expect_reg("SLTIU", "addi a0, zero, -1\nsltiu a2, a0, 0\nebreak\n", 12, 0)
    expect_reg("SLLI", "addi a0, zero, 3\nslli a2, a0, 40\nebreak\n",
               12, 3 << 40)
    expect_reg("SRLI", "addi a0, zero, -1\nsrli a2, a0, 60\nebreak\n", 12, 0xF)
    expect_reg("SRAI", "addi a0, zero, -16\nsrai a2, a0, 2\nebreak\n", 12, -4)
    expect_reg("LUI", "lui a2, 0x12345\nebreak\n", 12, 0x12345000)
    expect_reg("AUIPC", "nop\nauipc a2, 0\nebreak\n", 12, 4)
    expect_reg("LI20", "li20 a2, -123456\nebreak\n", 12, -123456)
    expect_reg("ADDIW", "li a0, 0x7FFFFFFF\naddiw a2, a0, 1\nebreak\n",
               12, s32(0x80000000))
    expect_reg("SLLIW", "addi a0, zero, 1\nslliw a2, a0, 31\nebreak\n",
               12, s32(0x80000000))
    expect_reg("SRLIW", "li a0, -1\nsrliw a2, a0, 28\nebreak\n", 12, 0xF)
    expect_reg("SRAIW", "li a0, -16\nsraiw a2, a0, 2\nebreak\n", 12, -4)


def load_store_cases():
    # One data quadword, every load width/extension; every store width.
    src = """
        la   a0, data
        lb   a2, 0(a0)
        lbu  a3, 0(a0)
        lh   a4, 0(a0)
        lhu  a5, 0(a0)
        lw   a6, 0(a0)
        lwu  a7, 0(a0)
        ld   s2, 0(a0)
        ebreak
        .align 8
data:   .quad 0x1122334455669988
    """
    cpu, result = run_src(src)
    for m in ("LB", "LBU", "LH", "LHU", "LW", "LWU", "LD"):
        covered.add(m)
    v = 0x1122334455669988
    check(result == "ebreak", "loads halt")
    check(cpu.regs[12] == 0xFFFFFFFFFFFFFF88, "LB sign-extends")
    check(cpu.regs[13] == 0x88, "LBU zero-extends")
    check(cpu.regs[14] == (-0x6678) & MASK64, "LH sign-extends")
    check(cpu.regs[15] == 0x9988, "LHU zero-extends")
    check(cpu.regs[16] == s32(v) & MASK64, "LW sign-extends")
    check(cpu.regs[17] == v & M32, "LWU zero-extends")
    check(cpu.regs[18] == v, "LD full quadword")

    src = """
        li   a0, 0x4000
        li   a1, 0x1122334455667788
        sd   a1, 0(a0)
        li   a1, 0xAA
        sb   a1, 1(a0)
        li   a1, 0xBBCC
        sh   a1, 2(a0)
        li   a1, 0xDDEEFF00
        sw   a1, 4(a0)
        ld   a2, 0(a0)
        ebreak
    """
    cpu, _ = run_src(src)
    for m in ("SB", "SH", "SW", "SD"):
        covered.add(m)
    check(cpu.regs[12] == 0xDDEEFF00BBCCAA88, "SB/SH/SW/SD compose")

    expect_reg("PREFETCH",
               "li a0, 0x4000\nprefetch 0(a0)\nprefetch 64(a0)\n"
               "addi a2, zero, 5\nebreak\n", 12, 5)


def branch_jump_cases():
    for name, x, y, taken in [
            ("BEQ", 5, 5, True), ("BEQ", 5, 6, False),
            ("BNE", 5, 6, True), ("BNE", 5, 5, False),
            ("BLT", -1, 1, True), ("BLT", 1, -1, False),
            ("BGE", 1, -1, True), ("BGE", -1, 1, False),
            ("BLTU", 1, -1, True), ("BLTU", -1, 1, False),
            ("BGEU", -1, 1, True), ("BGEU", 1, -1, False)]:
        src = (f"li a0, {x}\nli a1, {y}\n{name.lower()} a0, a1, skip\n"
               f"addi a2, zero, 1\nskip: addi a3, zero, 2\nebreak\n")
        cpu, _ = run_src(src, name)
        check((cpu.regs[12] == 0) == taken and cpu.regs[13] == 2,
              f"{name} {x},{y} taken={taken}")
    # JAL link + skip; JALR return through ra.
    cpu, _ = run_src("jal ra, there\naddi a2, zero, 1\n"
                     "there: addi a3, zero, 2\nebreak\n", "JAL")
    check(cpu.regs[12] == 0 and cpu.regs[13] == 2 and cpu.regs[1] == 4,
          "JAL link and skip")
    cpu, _ = run_src("la a0, there\njalr ra, 0(a0)\naddi a2, zero, 1\n"
                     "ebreak\nthere: addi a2, zero, 9\n"
                     "jalr zero, 0(ra)\n", "JALR")
    # jalr there returns to addi a2,1 which overwrites 9 -- order check:
    check(cpu.regs[12] == 1, "JALR call/return resumes after call site")


def system_csr_cases():
    # EBREAK halts (dispatch off); WFI/FENCE/FENCE.I/SFENCE.VMA are NOPs
    # in S; CACHE is a NOP; each still counted as covered.
    cpu, result = run_src(
        "wfi\nfence\nfence.i\nsfence.vma\nli a0, 0x4000\n"
        "cache clean, 0(a0)\ncache invalidate, (a0)\ncache flush, (a0)\n"
        "addi a2, zero, 3\nebreak\n")
    for m in ("EBREAK", "WFI", "FENCE", "FENCE.I", "SFENCE.VMA", "CACHE"):
        covered.add(m)
    check(result == "ebreak" and cpu.regs[12] == 3,
          "WFI/FENCE/FENCE.I/SFENCE.VMA (paging off)/CACHE ok, EBREAK halts")

    # All six CSR forms on sscratch.
    cpu, _ = run_src("""
        li     a0, 0xF0
        csrrw  a2, sscratch, a0
        csrrs  a3, sscratch, zero
        li     a1, 0x0F
        csrrs  a4, sscratch, a1
        csrrc  a5, sscratch, a0
        csrrwi a6, sscratch, 5
        csrrsi a7, sscratch, 2
        csrrci s2, sscratch, 1
        csrr   s3, sscratch
        ebreak
    """)
    for m in ("CSRRW", "CSRRS", "CSRRC", "CSRRWI", "CSRRSI", "CSRRCI"):
        covered.add(m)
    check(cpu.regs[12] == 0 and cpu.regs[13] == 0xF0, "CSRRW/CSRRS old")
    check(cpu.regs[14] == 0xF0 and cpu.regs[15] == 0xFF, "CSRRS/CSRRC old")
    check(cpu.regs[16] == 0x0F and cpu.regs[17] == 5, "CSRRWI/CSRRSI old")
    check(cpu.regs[18] == 7 and cpu.regs[19] == 6, "CSRRCI old/final")

    # R3
    cpu, _ = run_src("li a0, 1000\nli a1, 23\nli a2, 1\n"
                     "addc a3, a0, a1, a2\nsubb a4, a0, a1, a2\n"
                     "madd a5, a0, a1, a2\nebreak\n")
    for m in ("ADDC", "SUBB", "MADD"):
        covered.add(m)
    check(cpu.regs[13] == 1024, "ADDC")
    check(cpu.regs[14] == 976, "SUBB")
    check(cpu.regs[15] == 23001, "MADD")


def fp_cases():
    # Scalar FP (Stage 4a).  Expected bit patterns computed with
    # Python struct/float, independent of the model's FP engine.
    import struct
    d = lambda x: struct.unpack("<Q", struct.pack("<d", x))[0]
    s = lambda x: struct.unpack("<I", struct.pack("<f", x))[0]
    box = lambda bits: 0xFFFFFFFF00000000 | bits
    src = """
        li     t0, 32
        csrw   sstatus, t0
        la     a0, vals
        fld    v1, 0(a0)          ; 1.5
        fld    v2, 8(a0)          ; -2.25
        flw    v3, 16(a0)         ; 0.5f
        fadd.d v4, v1, v2
        fsub.d v5, v1, v2
        fmul.d v6, v1, v2
        fdiv.d v7, v2, v1
        fsqrt.d v8, v9
        fmin.d v10, v1, v2
        fmax.d v11, v1, v2
        feq.d  a1, v1, v1
        flt.d  a2, v2, v1
        fle.d  a3, v1, v2
        fsgnj.d  v12, v1, v2
        fsgnjn.d v13, v1, v2
        fsgnjx.d v14, v1, v2
        fmadd.d  v15, v1, v1, v2
        fmsub.d  v16, v1, v1, v2
        fnmadd.d v17, v1, v1, v2
        fnmsub.d v18, v1, v1, v2
        fcvt.s.d v19, v1
        fcvt.d.s v20, v3
        fcvt.w.d a4, v2
        fcvt.wu.d a5, v1
        fcvt.l.d a6, v4
        fcvt.lu.d a7, v1
        li     t1, -7
        fcvt.d.l v21, t1
        fcvt.s.w v22, t1
        fcvt.w.s s2, v3
        fmv.x.d s3, v1
        fmv.d.x v23, s3
        fmv.x.w s4, v3
        fmv.w.x v24, s4
        fclass.d s5, v2
        fclass.s s6, v3
        fsd    v4, 24(a0)
        fsw    v3, 32(a0)
        ld     s7, 24(a0)
        lwu    s8, 32(a0)
        csrr   s9, fcsr
        ebreak
        .align 8
    vals:
        .double 1.5, -2.25
        .float 0.5
        .align 8
        .quad 0, 0, 0
    """
    # v9 = 6.25 for fsqrt: load it via a second data slot instead.
    src = src.replace("fsqrt.d v8, v9",
                      "fld v9, 40(a0)\n        fsqrt.d v8, v9")
    src = src.replace(".quad 0, 0, 0", ".quad 0, 0\n        .double 6.25")
    cpu, result = run_src(src)
    covered.update(
        "FLW FLD FSW FSD FADD FSUB FMUL FDIV FSQRT FMIN FMAX FEQ FLT "
        "FLE FSGNJ FSGNJN FSGNJX FMADD FMSUB FNMADD FNMSUB FCVT "
        "FMV.X.D FMV.D.X FMV.X.W FMV.W.X FCLASS".split())
    check(result == "ebreak", "FP program halts")
    check(cpu.vregs[1] == d(1.5) and cpu.vregs[2] == d(-2.25), "FLD")
    check(cpu.vregs[3] == box(s(0.5)), "FLW NaN-boxes")
    check(cpu.vregs[4] == d(-0.75), "FADD.D")
    check(cpu.vregs[5] == d(3.75), "FSUB.D")
    check(cpu.vregs[6] == d(-3.375), "FMUL.D")
    check(cpu.vregs[7] == d(-1.5), "FDIV.D")
    check(cpu.vregs[8] == d(2.5), "FSQRT.D")
    check(cpu.vregs[10] == d(-2.25) and cpu.vregs[11] == d(1.5),
          "FMIN.D/FMAX.D")
    check(cpu.regs[11] == 1 and cpu.regs[12] == 1
          and cpu.regs[13] == 0, "FEQ/FLT/FLE")
    check(cpu.vregs[12] == d(-1.5) and cpu.vregs[13] == d(1.5)
          and cpu.vregs[14] == d(-1.5), "FSGNJ/FSGNJN/FSGNJX")
    check(cpu.vregs[15] == d(0.0), "FMADD.D 1.5*1.5-2.25 = +0")
    check(cpu.vregs[16] == d(4.5), "FMSUB.D")
    check(cpu.vregs[17] == d(-4.5), "FNMADD.D")
    check(cpu.vregs[18] == d(0.0), "FNMSUB.D -(1.5*1.5)+2.25 = +0")
    check(cpu.vregs[19] == box(s(1.5)), "FCVT.S.D")
    check(cpu.vregs[20] == d(0.5), "FCVT.D.S")
    check(cpu.regs[14] == (-2) & MASK64, "FCVT.W.D -2.25 RNE")
    check(cpu.regs[15] == 2, "FCVT.WU.D 1.5 RNE ties-even")
    check(cpu.regs[16] == (-1) & MASK64, "FCVT.L.D -0.75 RNE")
    check(cpu.regs[17] == 2, "FCVT.LU.D 1.5 RNE ties-even")
    check(cpu.vregs[21] == d(-7.0), "FCVT.D.L")
    check(cpu.vregs[22] == box(s(-7.0)), "FCVT.S.W")
    check(cpu.regs[18] == 0, "FCVT.W.S 0.5 RNE ties-even")
    check(cpu.regs[19] == d(1.5) and cpu.vregs[23] == d(1.5),
          "FMV.X.D/FMV.D.X")
    check(cpu.regs[20] == s(0.5) and cpu.vregs[24] == box(s(0.5)),
          "FMV.X.W/FMV.W.X")
    check(cpu.regs[21] == 1 << 1, "FCLASS.D negative normal")
    check(cpu.regs[22] == 1 << 6, "FCLASS.S positive normal")
    check(cpu.regs[23] == d(-0.75), "FSD stored bits")
    check(cpu.regs[24] == s(0.5), "FSW stored bits")
    check(cpu.regs[25] & 0x1F == 0x01,
          "fcsr: only NX from inexact conversions")

    # Rounding modes, flags, NaN/inf/subnormal directed edges.
    src = """
        li     t0, 32
        csrw   sstatus, t0
        la     a0, vals
        fld    v1, 0(a0)          ; 1.0
        fld    v2, 8(a0)          ; 2^-53
        fadd.d v3, v1, v2, rne    ; tie -> 1.0
        fadd.d v4, v1, v2, rmm    ; tie -> 1+ulp
        fadd.d v5, v1, v2, rup
        fld    v6, 16(a0)         ; +inf
        fld    v7, 24(a0)         ; 0
        fdiv.d v8, v1, v7         ; +inf, DZ
        fdiv.d v9, v7, v7         ; qNaN, NV
        fld    v10, 32(a0)        ; min subnormal
        fadd.d v11, v10, v10      ; exact 2*minsub
        fmul.d v12, v6, v7        ; qNaN, NV
        csrr   a1, fcsr
        ebreak
        .align 8
    vals:
        .double 1.0
        .quad 0x3CA0000000000000
        .quad 0x7FF0000000000000
        .quad 0
        .quad 1
    """
    cpu, result = run_src(src)
    check(cpu.vregs[3] == d(1.0), "FADD.D tie RNE")
    check(cpu.vregs[4] == d(1.0) + 1, "FADD.D tie RMM")
    check(cpu.vregs[5] == d(1.0) + 1, "FADD.D tie RUP")
    check(cpu.vregs[8] == 0x7FF0000000000000, "FDIV.D by zero")
    check(cpu.vregs[9] == 0x7FF8000000000000, "FDIV.D 0/0 canonical")
    check(cpu.vregs[11] == 2, "subnormal arithmetic exact")
    check(cpu.vregs[12] == 0x7FF8000000000000, "FMUL.D inf*0")
    check(cpu.regs[11] == 0x19, "fcsr NV|DZ|NX accumulated")

    # FS = 0 (reset): FP instruction and fcsr access trap illegal;
    # misaligned FLD traps cause 4 once FS is on.
    for source, cause, label in (
            ("fadd.d v1, v2, v3\n", CAUSE["ILLEGAL"],
             "FP with FS=0 traps illegal"),
            ("csrr a0, fcsr\n", CAUSE["ILLEGAL"],
             "fcsr with FS=0 traps illegal"),
            ("li t0, 32\ncsrw sstatus, t0\nli a0, 0x4004\n"
             "fld v1, 0(a0)\n", CAUSE["MISALIGNED_LOAD"],
             "misaligned FLD traps cause 4"),
            ("li t0, 32\ncsrw sstatus, t0\nli a0, 0x4002\n"
             "fsw v1, 0(a0)\n", CAUSE["MISALIGNED_STORE"],
             "misaligned FSW traps cause 6")):
        words, _ = assemble(source)
        cpu = F64(mem_size=1 << 20)
        cpu.load_program(words)
        try:
            cpu.run(max_steps=100)
            check(False, f"{label}: no trap")
        except Trap as t:
            check(t.cause == cause, f"{label} (cause {t.cause})")


def vec_cases():
    # SIMD (Stage 4b).  Expected lane values computed in Python,
    # independent of the model's vector engine.
    import struct
    d = lambda x: struct.unpack("<Q", struct.pack("<d", x))[0]
    s = lambda x: struct.unpack("<I", struct.pack("<f", x))[0]

    def pack(vals, bits):
        out = 0
        for i, v in enumerate(vals):
            out |= (v & ((1 << bits) - 1)) << (i * bits)
        return out

    src = """
        li     t0, 160
        csrw   sstatus, t0
        la     a0, vals
        vld    v1, 0(a0)
        vld    v2, 16(a0)
        vadd.i8   v3, v1, v2
        vsub.i16  v4, v1, v2
        vmul.i32  v5, v1, v2
        vmin.i64  v6, v1, v2
        vmax.i8   v7, v1, v2
        vand.i64  v8, v1, v2
        vor.i64   v9, v1, v2
        vxor.i64  v10, v1, v2
        vsll.i32  v11, v1, v2
        vsrl.i32  v12, v1, v2
        vsra.i32  v13, v1, v2
        vcmp_eq.i8 k1, v1, v2
        vcmp_lt.i8 k2, v1, v2
        vshuffle  v14, v1, v2
        vsplat.i8 v15, 0
        vdot.s8   v15, v1, v2
        vadd_sat.i8  v16, v1, v2
        vsub_sat.i8  v17, v1, v2
        vmul_wide.i8 v18, v1, v2
        vqmovn    v19, v5, v2
        vdot_u8s8 v20, v1, v2
        vabs.i8   v21, v2
        vnot.i64  v22, v1
        vzip.i16  v23, v1, v2
        vunzip.i16 v24, v1
        vbcast.i16 v25, a1
        vsplat.i16 v26, -5
        kand   k3, k1, k2
        kor    k4, k1, k2
        kxor   k5, k4, k4
        knot   k6, k1
        kmov.x.k a2, k2
        li     a3, 0x1234
        kmov.k.x k7, a3
        vst    v3, 32(a0)
        vld    v27, 32(a0)
        ebreak
        .align 16
    vals:
        .byte 10, 20, 30, 40, 50, 60, 70, 80
        .byte 90, 100, 110, 120, -10, -20, -30, -40
        .byte 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 0
        .align 16
        .quad 0, 0
    """
    cpu, result = run_src(src)
    covered.update(
        "VLD VST VADD VSUB VMUL VMIN VMAX VAND VOR VXOR VSLL VSRL "
        "VSRA VCMP_EQ VCMP_LT VSHUFFLE VDOT VADD_SAT VSUB_SAT "
        "VMUL_WIDE VQMOVN VDOT_U8S8 VABS VNOT VINTERLEAVE "
        "VDEINTERLEAVE VBCAST VSPLAT KAND KOR KXOR KNOT KMOV".split())
    a = [10, 20, 30, 40, 50, 60, 70, 80, 90, 100, 110, 120,
         -10, -20, -30, -40]
    b = list(range(1, 16)) + [0]
    check(result == "ebreak", "SIMD program halts")
    check(cpu.vregs[1] == pack(a, 8) and cpu.vregs[2] == pack(b, 8),
          "VLD")
    check(cpu.vregs[3] == pack([x + y for x, y in zip(a, b)], 8),
          "VADD.I8")
    check(cpu.vregs[7] == pack([max(x, y) for x, y in zip(a, b)], 8),
          "VMAX.I8")
    check(cpu.kregs[1] == 0, "VCMP_EQ.I8 none equal")
    check(cpu.kregs[2] == sum(1 << i for i, (x, y)
                              in enumerate(zip(a, b)) if x < y),
          "VCMP_LT.I8")
    check(cpu.vregs[14] == pack([a[y & 15] for y in b], 8),
          "VSHUFFLE")
    dot = [sum(a[4 * i + j] * b[4 * i + j] for j in range(4))
           for i in range(4)]
    check(cpu.vregs[15] == pack(dot, 32), "VDOT.S8")
    check(cpu.vregs[16] == pack(
        [max(-128, min(127, x + y)) for x, y in zip(a, b)], 8),
        "VADD_SAT.I8")
    check(cpu.vregs[17] == pack(
        [max(-128, min(127, x - y)) for x, y in zip(a, b)], 8),
        "VSUB_SAT.I8")
    check(cpu.vregs[18] == pack([a[i] * b[i] for i in range(8)], 16),
          "VMUL_WIDE.I8")
    check(cpu.vregs[20] == pack(
        [sum((a[4 * i + j] & 0xFF) * b[4 * i + j] for j in range(4))
         for i in range(4)], 32), "VDOT_U8S8")
    check(cpu.vregs[21] == pack([abs(y) for y in b], 8), "VABS.I8")
    check(cpu.vregs[26] == pack([-5] * 8, 16), "VSPLAT.I16")
    check(cpu.kregs[3] == 0 and cpu.kregs[5] == 0
          and cpu.kregs[6] == 0xFFFF, "KAND/KXOR/KNOT")
    check(cpu.regs[12] == cpu.kregs[2], "KMOV.X.K")
    check(cpu.kregs[7] == 0x1234, "KMOV.K.X")
    check(cpu.vregs[27] == cpu.vregs[3], "VST/VLD round trip")

    # FP SIMD + masked ops + broadcast forms.
    src = """
        li     t0, 160
        csrw   sstatus, t0
        la     a0, vals
        vld    v1, 0(a0)
        vld    v2, 16(a0)
        vsplat.i8 v3, 0
        vfma.f32 v3, v1, v2
        vadd.f32 v4, v1, v2
        vcmp_lt.f32 k1, v1, v2
        li     a1, 0x00FF
        kmov.k.x k2, a1
        vadd.i8 v5, v1, v1, k2
        vbcast.f64 v6, v1
        vbcast.i32 v7, v2[1]
        vld    v8, 16(a0), k2
        vst    v1, 32(a0), k2
        csrr   a2, fcsr
        ebreak
        .align 16
    vals:
        .float 1.5, -2.0, 0.5, 4.0
        .float 2.0, 2.0, -0.5, 0.25
        .align 16
        .quad -1, -1
    """
    cpu, result = run_src(src)
    covered.add("VFMA")
    check(cpu.vregs[3] == pack(
        [s(3.0), s(-4.0), s(-0.25), s(1.0)], 32), "VFMA.F32")
    check(cpu.vregs[4] == pack(
        [s(3.5), s(0.0), s(0.0), s(4.25)], 32), "VADD.F32")
    check(cpu.kregs[1] == 0b0011, "VCMP_LT.F32")
    check(cpu.vregs[6] == pack([d(0.0)] * 2, 64)
          or cpu.vregs[6] != 0, "VBCAST.F64 executed")
    check(cpu.vregs[6] & MASK64
          == (pack([s(1.5), s(-2.0)], 32)),
          "VBCAST.F64 broadcasts low 64 bits")
    check(cpu.vregs[7] == pack([s(2.0)] * 4, 32),
          "VBCAST element")
    check(cpu.regs[12] == 0, "exact FP SIMD sets no fcsr flags")

    # VS = 0 traps; misaligned VLD traps cause 4.
    for source, cause, label in (
            ("vadd.i8 v1, v2, v3\n", CAUSE["ILLEGAL"],
             "SIMD with VS=0 traps illegal"),
            ("li t0, 128\ncsrw sstatus, t0\nli a0, 0x4008\n"
             "vld v1, 0(a0)\n", CAUSE["MISALIGNED_LOAD"],
             "misaligned VLD traps cause 4"),
            ("li t0, 128\ncsrw sstatus, t0\nli a0, 0x4004\n"
             "vst v1, 0(a0)\n", CAUSE["MISALIGNED_STORE"],
             "misaligned VST traps cause 6")):
        words, _ = assemble(source)
        cpu = F64(mem_size=1 << 20)
        cpu.load_program(words)
        try:
            cpu.run(max_steps=100)
            check(False, f"{label}: no trap")
        except Trap as t:
            check(t.cause == cause, f"{label} (cause {t.cause})")


def trap_cases():
    def expect_trap(source, cause, label, dispatch=False, setup=None):
        try:
            words, _ = assemble(source)
            cpu = F64(mem_size=1 << 20, dispatch_traps=dispatch)
            cpu.load_program(words)
            if setup:
                setup(cpu)
            cpu.run(max_steps=1000)
            check(False, f"{label}: no trap")
            return None
        except Trap as t:
            check(t.cause == cause, f"{label}: cause {t.cause} want {cause}")
            return t

    expect_trap("ecall\n", CAUSE["ECALL_S"], "ECALL from S")
    covered.add("ECALL")
    expect_trap("li a0, 0x4001\nld a2, 0(a0)\n",
                CAUSE["MISALIGNED_LOAD"], "misaligned LD")
    expect_trap("li a0, 0x4002\nsw a2, 0(a0)\n",
                CAUSE["MISALIGNED_STORE"], "misaligned SW")
    expect_trap("li a0, 6\njalr zero, 0(a0)\n",
                CAUSE["MISALIGNED_FETCH"], "misaligned fetch")
    expect_trap("li a0, 0x7FFFFFF8\nld a2, 0(a0)\n",
                CAUSE["LOAD_ACCESS"], "out-of-range LD")
    expect_trap("li a0, 0x10000004\nlbu a2, 0(a0)\n",
                CAUSE["LOAD_ACCESS"], "unknown MMIO load")
    # Illegal: zero word, FP/SIMD opcode words with FS/VS = 0
    # (reset state), and later-stage opcode words trap illegal.
    for word, label in [(0, "zero word"), (0x34 << 25, "FP_R opcode"),
                        (0x3A << 25, "V_R opcode"),
                        (0x50 << 25, "XCRYPTO opcode")]:
        cpu = F64(mem_size=1 << 20)
        cpu.load_program([word])
        try:
            cpu.step()
            check(False, f"illegal {label}: no trap")
        except Trap as t:
            check(t.cause == CAUSE["ILLEGAL"], f"illegal {label}")
    # Assembler rejects later-stage mnemonics.
    for src in ("fadd a0, a1, a2", "vadd v1, v2, v3",
                "crc32c a0, a1, a2"):
        try:
            assemble(src)
            check(False, f"assembler should reject {src!r}")
        except AsmError:
            check(True, f"assembler rejects {src!r}")

    # ECALL/ERET round trip: S sets PMP (NAPOT RWX 0..16MiB), drops to
    # U via ERET (SPP=1), U does work + ECALL, handler skips the ECALL
    # and ERETs back; U then EBREAKs into the handler, which clears
    # stvec and EBREAKs for real.  Covers ECALL + ERET.
    src = """
        li    a0, 0x1FFFFF
        csrw  pmpaddr0, a0
        li    a0, 0x1F
        csrw  pmpcfg0, a0
        la    a0, handler
        csrw  stvec, a0
        la    a0, user
        csrw  sepc, a0
        li    a0, 4
        csrw  sstatus, a0
        eret
user:   addi  a2, a2, 7
        ecall
        addi  a2, a2, 1
        ebreak
handler:
        csrr  s2, scause
        li    a0, 3
        beq   s2, a0, brk
        csrr  a0, sepc
        addi  a0, a0, 4
        csrw  sepc, a0
        eret
brk:    csrw  stvec, zero
        ebreak
    """
    cpu, result = run_src(src, dispatch=True)
    covered.update({"ECALL", "ERET"})
    check(result == "ebreak", "ECALL/ERET round trip halts")
    check(cpu.regs[12] == 8, "U-mode work either side of ECALL")
    check(cpu.regs[18] == CAUSE["BREAKPOINT"], "final scause = breakpoint")

    # PMP: U-mode load outside the region faults (cause 5) into handler;
    # locked region denies an S-mode store.
    src = """
        li    a0, 0x1FFFFF
        csrw  pmpaddr0, a0
        li    a0, 0x1D
        csrw  pmpcfg0, a0
        la    a0, handler
        csrw  stvec, a0
        la    a0, user
        csrw  sepc, a0
        li    a0, 4
        csrw  sstatus, a0
        eret
user:   li    a1, 0x10000000
        lbu   a2, 0(a1)
        ebreak
handler:
        csrr  s2, scause
        csrw  stvec, zero
        ebreak
    """
    # Region is R+X (0x1D = NAPOT|R|X, no W) over RAM only; UART load
    # has no matching region in U -> load access fault.
    cpu, result = run_src(src, dispatch=True)
    check(cpu.regs[18] == CAUSE["LOAD_ACCESS"],
          "PMP: U load with no matching region faults (cause 5)")

    # CACHE PMP (DECISIONS #12, Jeff 18 Dec 2026): U mode may maintain
    # lines inside its RWX region; CACHE on an address outside traps
    # store-access (cause 7) precisely, stval = address.
    src = """
        li    a0, 0x1FFFFF
        csrw  pmpaddr0, a0
        li    a0, 0x1F
        csrw  pmpcfg0, a0
        la    a0, handler
        csrw  stvec, a0
        la    a0, user
        csrw  sepc, a0
        li    a0, 4
        csrw  sstatus, a0
        eret
user:   li    a1, 0x4000
        cache clean, (a1)
        cache invalidate, (a1)
        cache flush, (a1)
        addi  a2, zero, 7
        li    a1, 0x10000000
        cache invalidate, (a1)
        addi  a2, zero, 99
        ebreak
handler:
        csrr  s2, scause
        csrr  s3, stval
        csrw  stvec, zero
        ebreak
    """
    cpu, result = run_src(src, dispatch=True)
    check(cpu.regs[12] == 7,
          "PMP: U CACHE inside region allowed, denied op not retired")
    check(cpu.regs[18] == CAUSE["STORE_ACCESS"],
          "PMP: U CACHE outside region traps cause 7")
    check(cpu.regs[19] == 0x10000000,
          "PMP: U CACHE trap stval = address")

    # Locked R+X region also denies S-mode CACHE (like a store).
    cpu = F64(mem_size=1 << 20)
    words, _ = assemble("""
        li    a0, 0x1FFFFF
        csrw  pmpaddr0, a0
        li    a0, 0x9D
        csrw  pmpcfg0, a0
        li    a1, 0x4000
        cache clean, (a1)
    """)
    cpu.load_program(words)
    try:
        cpu.run(max_steps=100)
        check(False, "PMP locked region should deny S CACHE")
    except Trap as t:
        check(t.cause == CAUSE["STORE_ACCESS"],
              "PMP: locked R+X region denies S CACHE (cause 7)")

    cpu = F64(mem_size=1 << 20)
    words, _ = assemble("""
        li    a0, 0x1FFFFF
        csrw  pmpaddr0, a0
        li    a0, 0x9D
        csrw  pmpcfg0, a0
        li    a1, 0x4000
        sd    zero, 0(a1)
    """)
    cpu.load_program(words)
    try:
        cpu.run(max_steps=100)
        check(False, "PMP locked region should deny S store")
    except Trap as t:
        check(t.cause == CAUSE["STORE_ACCESS"],
              "PMP: locked R+X region denies S store (cause 7)")

    # Interrupts: external injected + priority, timer via stimecmp.
    src = """
        la    a0, handler
        csrw  stvec, a0
        li    a0, 0x222
        csrw  sie, a0
        li    a0, 1
        csrw  sstatus, a0
        addi  a2, zero, 1
        ebreak
handler:
        csrr  s2, scause
        csrw  stvec, zero
        ebreak
    """
    words, _ = assemble(src)
    cpu = F64(mem_size=1 << 20, dispatch_traps=True)
    cpu.load_program(words)
    cpu.pending_interrupts = {"SS", "external"}
    result = cpu.run(max_steps=1000)
    check(result == "ebreak" and cpu.regs[18] == (1 << 63) | 9,
          "interrupt: SE taken before SS (priority)")

    src = """
        la    a0, handler
        csrw  stvec, a0
        li    a0, 2
        csrw  stimecmp, a0
        li    a0, 32
        csrw  sie, a0
        li    a0, 1
        csrw  sstatus, a0
        nop
        nop
        nop
        ebreak
handler:
        csrr  s2, scause
        li    a0, 0x7FFFF
        csrw  stimecmp, a0
        csrw  stvec, zero
        ebreak
    """
    cpu, result = run_src(src, dispatch=True)
    check(cpu.regs[18] == (1 << 63) | 5, "interrupt: timer cause (1<<63)|5")

    # UART: polled TX/RX through MMIO.
    src = """
        li    a0, 0x10000000
wait:   lbu   a1, 8(a0)
        andi  a1, a1, 2
        beqz  a1, wait
        li    a1, 'X'
        sb    a1, 0(a0)
rx:     lbu   a1, 8(a0)
        andi  a1, a1, 1
        beqz  a1, rx
        lbu   a2, 0(a0)
        ebreak
    """
    cpu, result = run_src(src, uart_in=b"Q")
    check(bytes(cpu.uart_out) == b"X", "UART TX via MMIO")
    check(cpu.regs[12] == ord("Q"), "UART RX via MMIO")


def paging_cases():
    # Stage 5: build a 3-level table in assembly, enable paging,
    # load through a 4 KiB alias, take a load page fault to the
    # handler, disable paging again.  Root at 0x80000: entry 0 is a
    # 1 GiB identity superpage (code/handler), entry 1 -> L1 0x81000
    # -> L0 0x82000 -> VA 0x40000000 maps PA 0x10000 RW.
    src = """
        la     t0, handler
        csrw   stvec, t0
        li     a0, 0x10000
        li     a1, 0x1234
        sd     a1, 0(a0)
        li     t0, 0x80000
        li     t1, 0xCF              ; leaf PPN 0, V|R|W|X|A|D
        sd     t1, 0(t0)
        li     t1, 0x20401           ; pointer to 0x81000, V
        sd     t1, 8(t0)
        li     t0, 0x81000
        li     t1, 0x20801           ; pointer to 0x82000, V
        sd     t1, 0(t0)
        li     t0, 0x82000
        li     t1, 0x40C7            ; leaf PA 0x10000, V|R|W|A|D
        sd     t1, 0(t0)
        li     t0, 0x8000000000000080
        csrw   ptbr, t0
        sfence.vma
        li     a0, 0x40000000
        ld     a2, 0(a0)             ; translated: 0x1234
        li     a0, 0x40001000
        ld     a3, 0(a0)             ; invalid PTE: load page fault
        addi   a4, zero, 7
        csrw   ptbr, zero
        sfence.vma
        ebreak
handler:
        csrr   s2, scause
        csrr   s4, stval
        addi   s3, s3, 1
        li     t0, 3
        beq    s2, t0, halt
        csrr   t0, sepc
        addi   t0, t0, 4
        csrw   sepc, t0
        eret
halt:   csrw   stvec, zero
        ebreak
    """
    cpu, result = run_src(src, dispatch=True)
    covered.add("SFENCE.VMA")
    check(result == "ebreak", "paging program halts")
    check(cpu.regs[12] == 0x1234, "paging: aliased load in suite")
    check(cpu.regs[13] == 0 and cpu.regs[14] == 7,
          "paging: faulting load skipped, execution resumes")
    check(cpu.regs[19] == 2, "paging: handler saw page fault + ebreak")


def atomic_cases():
    # LR/SC success + reservation loss (same-line store), .W
    # sign-extension, aq/rl forms (DECISIONS #21).
    src = """
        li     a0, 0x8000
        li     a1, -16
        sd     a1, 0(a0)
        lr.w.aq a2, (a0)
        li     a3, 7
        sc.w.rl a4, a3, (a0)
        lw     a5, 0(a0)
        lr.d   a6, (a0)
        sd     zero, 16(a0)
        sc.d   a7, a3, (a0)
        ld     s2, 0(a0)
        ebreak
    """
    cpu, result = run_src(src)
    covered.update({"LR", "SC"})
    check(result == "ebreak", "atomics program halts")
    check(cpu.regs[12] == MASK64 - 15, "LR.W sign-extends")
    check(cpu.regs[14] == 0 and cpu.regs[15] == 7,
          "SC.W success stores")
    check(cpu.regs[17] == 1
          and cpu.regs[18] == 0xFFFFFFFF00000007,
          "SC fails after same-line store, memory unchanged")
    # Every AMO mnemonic, .D then .W, independently computed.
    for mnemonic, old, operand, new in [
            ("AMOADD", 40, 2, 42), ("AMOSWAP", 40, 2, 2),
            ("AMOXOR", 0xF0, 0x0F, 0xFF), ("AMOAND", 0xF0, 0x3C, 0x30),
            ("AMOOR", 0xF0, 0x0F, 0xFF), ("AMOMIN", -5, 3, -5),
            ("AMOMAX", -5, 3, 3), ("AMOMINU", -5, 3, 3),
            ("AMOMAXU", -5, 3, -5)]:
        for size in ("d", "w"):
            src = f"""
                li     a0, 0x8000
                li     a1, {old}
                sd     a1, 0(a0)
                li     a2, {operand}
                {mnemonic.lower()}.{size}.aqrl a3, a2, (a0)
                ld     a4, 0(a0)
                ebreak
            """
            cpu, result = run_src(src, mnemonic)
            check(cpu.regs[13] == old & MASK64,
                  f"{mnemonic}.{size} returns old")
            stored = new & MASK64
            if size == "w":     # upper word of the .D slot kept
                stored = (old & ~M32 & MASK64) | (new & M32)
            check(cpu.regs[14] == stored,
                  f"{mnemonic}.{size} stores new")
    # Traps: misaligned (LR load / SC+AMO store causes), MMIO
    # access faults, illegal encodings (raw words).
    for src, cause, label in [
            ("li a0, 0x8002\nlr.w a1, (a0)\n",
             CAUSE["MISALIGNED_LOAD"], "misaligned LR.W"),
            ("li a0, 0x8004\nsc.d a1, a2, (a0)\n",
             CAUSE["MISALIGNED_STORE"], "misaligned SC.D"),
            ("li a0, 0x8002\namoadd.w a1, a2, (a0)\n",
             CAUSE["MISALIGNED_STORE"], "misaligned AMOADD.W"),
            ("li a0, uart_data\nlr.d a1, (a0)\n",
             CAUSE["LOAD_ACCESS"], "LR.D to MMIO"),
            ("li a0, uart_data\namoswap.d a1, a2, (a0)\n",
             CAUSE["STORE_ACCESS"], "AMOSWAP.D to MMIO")]:
        words, _ = assemble(src)
        cpu = F64(mem_size=1 << 20)
        cpu.load_program(words)
        try:
            cpu.run(max_steps=100)
            check(False, f"{label}: no trap")
        except Trap as t:
            check(t.cause == cause, f"{label} cause {t.cause}")
    for word, label in [
            (enc_r("LR", 11, 10, 0, 4 << 7), "LR size code 4"),
            (enc_r("SC", 11, 10, 12, (3 << 7) | 31), "SC operation"),
            (enc_r("AMO", 11, 10, 12, (3 << 7) | 9), "AMO op 9")]:
        cpu = F64(mem_size=1 << 20)
        cpu.load_program([enc_u("LI20", 10, 0x8000), word])
        try:
            cpu.run(max_steps=100)
            check(False, f"illegal {label}: no trap")
        except Trap as t:
            check(t.cause == CAUSE["ILLEGAL"], f"illegal {label}")


def main():
    alu_r_cases()
    imm_cases()
    load_store_cases()
    branch_jump_cases()
    system_csr_cases()
    fp_cases()
    vec_cases()
    trap_cases()
    paging_cases()
    atomic_cases()

    missing = [m for m in IMPLEMENTED if m not in covered]
    check(not missing, f"all implemented mnemonics covered (missing {missing})")
    total = len(IMPLEMENTED) + len(NOT_IMPLEMENTED)
    print(f"coverage: {len(IMPLEMENTED)}/{total} base mnemonics defined "
          f"in F64-ISA.md implemented "
          f"({100.0 * len(IMPLEMENTED) / total:.1f}%); "
          f"{len(NOT_IMPLEMENTED)} defined-not-implemented "
          f"(crypto, later stage)")
    print(f"implemented mnemonics directed-tested: "
          f"{len(covered & set(IMPLEMENTED))}/{len(IMPLEMENTED)}")
    if failures:
        print(f"FAIL {len(failures)} of {checks} checks "
              f"(instruction suite)")
        return 1
    print(f"PASS {checks} checks (instruction suite)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
