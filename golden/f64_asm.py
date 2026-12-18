#!/usr/bin/env python3
"""f00/64 assembler -- two-pass, labels.

Scope (honest): assembles exactly what f64_model.py executes --
ALU register/immediate, three-source addc/subb/madd, LUI/AUIPC/LI20,
loads/stores, branches, JAL/JALR, ECALL/EBREAK/WFI/ERET/FENCE, CSR ops,
PREFETCH/CACHE hints, and (Stage 4a) scalar FP: flw/fld/fsw/fsd,
fadd.s/.d .. fsgnjx.s/.d with optional rounding-mode suffix operand
(rne/rtz/rdn/rup/rmm/dyn, default dyn), fmadd/fmsub/fnmadd/fnmsub
.s/.d, fcvt.*, fmv.x.w/w.x/x.d/d.x, fclass.s/.d -- plus
pseudo-instructions (nop, mv, li, la, ret, j, call, beqz/bnez, neg,
not, seqz/snez, csrr/csrw/csrs/csrc, fmv.s/.d, fabs.s/.d, fneg.s/.d).
SIMD/atomic/crypto mnemonics are specified in ../docs/F64-ISA.md for
later stages but NOT assembled here; they raise AsmError rather than
emitting a guessed encoding.

Syntax:
    label:  add   r3, r1, r2        ; comment ( ; or # )
            addi  r3, r1, -5
            ld    r4, 16(r1)        ; offset(base)
            sd    r4, -8(sp)
            beq   r1, r2, label
            jal   ra, label
            jalr  r0, 0(ra)
            lui   r5, 0x12345
            li    r6, 0x123456789abcdef0   ; pseudo, expands
            la    r7, label                ; pseudo, AUIPC+ADDI pair
            csrrw r8, sscratch, r6
            fld   v1, 0(r6)         ; FP regs v0..v31 (f0..f31 alias)
            fadd.d v3, v1, v2, rne  ; optional rounding mode
            fcvt.l.d r7, v3
            .org 0x1000
            .double 3.25            ; .float likewise
            .quad 0x1122334455667788
            .word label
            .byte 0x41, 0x42
            .ascii "Hi"             ; no terminator
            .asciz "Hi\n"           ; NUL-terminated
            .align 4

Registers: r0..r31, or ABI names zero ra sp gp tp fp s0..s11 a0..a7
t0..t6 (see F64-ISA.md section 3 for the ABI).
"""

import ast
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from f64_model import (OP, FUNCT_ALU, FUNCT_R3, UNARY_ALU, SYS_FUNCT, CSR,
                       FUNCT_FP_R, FUNCT_FP_R3, FUNCT_FP_MV, F64, enc_r,
                       enc_alu_r, enc_r3, enc_i, enc_s, enc_b, enc_u,
                       enc_j, enc_fp_r, enc_fp_r3, enc_fp_mv, NOP)

ABI = {"zero": 0, "ra": 1, "sp": 2, "gp": 3, "tp": 4,
       "t0": 5, "t1": 6, "t2": 7, "fp": 8, "s0": 8, "s1": 9}
ABI.update({f"a{i}": 10 + i for i in range(8)})        # a0..a7 = r10..r17
ABI.update({f"s{i}": 16 + i for i in range(2, 12)})    # s2..s11 = r18..r27
ABI.update({f"t{i}": 25 + i for i in range(3, 7)})     # t3..t6 = r28..r31

I_ALU = ["ADDI", "ANDI", "ORI", "XORI", "SLTI", "SLTIU", "ADDIW"]
SHIFT_I = ["SLLI", "SRLI", "SRAI", "SLLIW", "SRLIW", "SRAIW"]
LOADS = ["LB", "LH", "LW", "LD", "LBU", "LHU", "LWU"]
STORES = ["SB", "SH", "SW", "SD"]
BRANCHES = ["BEQ", "BNE", "BLT", "BGE", "BLTU", "BGEU"]
CSR_OPS = ["CSRRW", "CSRRS", "CSRRC"]
CSR_I_OPS = ["CSRRWI", "CSRRSI", "CSRRCI"]
SYSTEM_OPS = {"ECALL": "ECALL", "EBREAK": "EBREAK", "WFI": "WFI",
              "ERET": "ERET", "FENCE": "FENCE", "FENCE.I": "FENCE_I",
              "SFENCE.VMA": "SFENCE_VMA"}
# Specified in the ISA doc for later stages, deliberately not assembled:
# 128-bit SIMD, atomics, crypto.  Base mnemonics; suffixed forms
# (vadd.i8, amoadd.w, ...) are rejected too -- see the prefix check in
# encode_instr.  (Scalar FP was in this list until Stage 4a.)
NOT_YET = (
    # SIMD
    "vld", "vst", "vadd", "vsub", "vmul", "vmin", "vmax", "vand", "vor",
    "vxor", "vsll", "vsrl", "vsra", "vcmp_eq", "vcmp_lt", "vshuffle",
    "vdot", "vfma", "vadd_sat", "vsub_sat", "vmul_wide", "vqmovn",
    "vdot_u8s8", "vabs", "vnot", "vinterleave", "vdeinterleave",
    "v_bcast", "v_i", "kand", "kor", "kxor", "knot",
    # Atomics
    "lr", "sc", "amoadd", "amoswap", "amoxor", "amoand", "amoor",
    "amomin", "amomax", "amominu", "amomaxu",
    # Crypto
    "crc32c", "clmul", "clmulh", "aesenc", "aesdec", "aeskey",
    "sha256msg", "sha256sum",
)


class AsmError(Exception):
    pass


def parse_reg(tok, line_no):
    t = tok.strip().lower()
    if t in ABI:
        return ABI[t]
    m = re.fullmatch(r"r(\d+)", t)
    if m and 0 <= int(m.group(1)) <= 31:
        return int(m.group(1))
    raise AsmError(f"line {line_no}: bad register {tok!r}")


def parse_vreg(tok, line_no):
    """FP/vector register v0..v31; f0..f31 accepted as an alias
    (scalar FP lives in the low half of the v registers)."""
    t = tok.strip().lower()
    m = re.fullmatch(r"[vf](\d+)", t)
    if m and 0 <= int(m.group(1)) <= 31:
        return int(m.group(1))
    raise AsmError(f"line {line_no}: bad FP register {tok!r}")


_FP_RM_NAMES = {"rne": "RNE", "rtz": "RTZ", "rdn": "RDN",
                "rup": "RUP", "rmm": "RMM", "dyn": "DYN"}


def _fp_rm_suffix(ops, line_no):
    """Optional trailing rounding-mode operand -> (ops, rm name)."""
    if ops and ops[-1].strip().lower() in _FP_RM_NAMES:
        return ops[:-1], _FP_RM_NAMES[ops[-1].strip().lower()]
    return ops, "DYN"


def parse_int(tok, labels, line_no, pc=0):
    """Integer literal, label, or label+/-constant / label-pc forms."""
    t = tok.strip()
    m = re.fullmatch(r"([A-Za-z_][\w.]*)\s*([+-])\s*(.+)", t)
    if m and m.group(1) in labels:
        base = labels[m.group(1)]
        delta = parse_int(m.group(3), labels, line_no, pc)
        return base + delta if m.group(2) == "+" else base - delta
    if t in labels:
        return labels[t]
    if len(t) >= 3 and t[0] == "'" and t[-1] == "'":
        try:
            return ord(ast.literal_eval(t))
        except Exception:
            raise AsmError(f"line {line_no}: bad character literal {tok!r}")
    try:
        return int(t, 0)
    except ValueError:
        raise AsmError(f"line {line_no}: bad number/label {tok!r}")


def _check_range(value, lo, hi, what, line_no):
    if not lo <= value <= hi:
        raise AsmError(f"line {line_no}: {what} {value} out of range "
                       f"[{lo}, {hi}]")
    return value


def li_words(rd, value):
    """Expand li rd, value (numeric only).  Deterministic length for a
    given value, so pass-1 sizing is exact.  Not minimal -- a skeleton."""
    v = value & ((1 << 64) - 1)
    sv = v - (1 << 64) if v >> 63 else v
    if -16384 <= sv <= 16383:
        return [enc_i("ADDI", rd, 0, sv)]
    if -(1 << 19) <= sv < (1 << 19):
        return [enc_u("LI20", rd, sv & 0xFFFFF)]
    if -(1 << 31) <= sv < (1 << 32):
        # 32-bit constant via LUI+ADDIW (both sign-extend from bit 31,
        # which is exactly right for negative values and for positive
        # values below 2^31).
        hi = ((v & 0xFFFFFFFF) + 0x800) >> 12
        lo = (v & 0xFFFFFFFF) - (hi << 12)
        words = [enc_u("LUI", rd, hi & 0xFFFFF)]
        if lo:
            words.append(enc_i("ADDIW", rd, rd, lo))
        if (1 << 31) <= v < (1 << 32):
            # Unsigned 32-bit with bit 31 set: clear the sign extension.
            words += [enc_i("SLLI", rd, rd, 32), enc_i("SRLI", rd, rd, 32)]
        return words
    # General 64-bit: LI20 of the top 20 bits, then shift/ORI in 14-bit
    # chunks (ORI sign-extends imm15, so keep chunk bit 14 clear).
    # Any sign-extension from LI20 is shifted out by the total shift.
    words = [enc_u("LI20", rd, (v >> 44) & 0xFFFFF)]
    for s in (30, 16, 2):
        words.append(enc_i("SLLI", rd, rd, 14))
        chunk = (v >> s) & 0x3FFF
        if chunk:
            words.append(enc_i("ORI", rd, rd, chunk))
    words.append(enc_i("SLLI", rd, rd, 2))
    if v & 0x3:
        words.append(enc_i("ORI", rd, rd, v & 0x3))
    return words


def _la_words(rd, target, pc):
    """la rd, label -> AUIPC+ADDI (PC-relative, +-2GB reach)."""
    off = target - pc
    hi = (off + 0x800) >> 12
    lo = off - (hi << 12)
    _check_range(hi, -(1 << 19), (1 << 19) - 1, "la hi20", 0)
    _check_range(lo, -16384, 16383, "la lo", 0)
    return [enc_u("AUIPC", rd, hi & 0xFFFFF), enc_i("ADDI", rd, rd, lo)]


def _strip_comment(raw):
    """Strip ; or # comments, respecting double-quoted strings."""
    in_str = False
    i = 0
    while i < len(raw):
        ch = raw[i]
        if in_str:
            if ch == "\\":
                i += 1
            elif ch == '"':
                in_str = False
        elif ch == '"':
            in_str = True
        elif ch in ";#":
            return raw[:i]
        i += 1
    return raw


def _parse_string_directive(arg, line_no):
    """One or more double-quoted strings -> bytes (escapes honoured)."""
    tokens = re.findall(r'"(?:[^"\\]|\\.)*"', arg)
    if not tokens:
        raise AsmError(f"line {line_no}: .ascii/.asciz needs a quoted string")
    blob = bytearray()
    for tok in tokens:
        try:
            text = ast.literal_eval(tok)
        except Exception:
            raise AsmError(f"line {line_no}: bad string literal {tok!r}")
        blob += text.encode("latin-1")
    return bytes(blob)


def assemble(source, origin=0):
    """Assemble source text -> (words, labels).  Words are 32-bit ints,
    in address order from origin; .org gaps are zero-filled (which the
    model traps on if executed -- deliberate)."""
    items = []      # (addr, kind, payload, line_no)
    labels = {}
    addr = origin

    # ---- pass 1: labels + sizing -------------------------------------
    for line_no, raw in enumerate(source.splitlines(), 1):
        line = _strip_comment(raw).strip()
        if not line:
            continue
        while True:
            m = re.match(r"([A-Za-z_][\w.]*)\s*:\s*(.*)$", line)
            if not m:
                break
            name, line = m.group(1), m.group(2).strip()
            if name in labels:
                raise AsmError(f"line {line_no}: duplicate label {name}")
            labels[name] = addr
            if not line:
                break
        if not line:
            continue
        if line.startswith("."):
            parts = line.split(None, 1)
            directive = parts[0].lower()
            arg = parts[1] if len(parts) > 1 else ""
            if directive == ".org":
                new = parse_int(arg, labels, line_no)
                if new < addr:
                    raise AsmError(f"line {line_no}: .org backwards")
                addr = new
                items.append((addr, "org", None, line_no))
            elif directive == ".align":
                n = parse_int(arg, labels, line_no)
                if n <= 0 or n & (n - 1):
                    raise AsmError(f"line {line_no}: .align needs power of 2")
                addr = (addr + n - 1) & ~(n - 1)
                items.append((addr, "org", None, line_no))
            elif directive in (".ascii", ".asciz", ".string"):
                blob = _parse_string_directive(arg, line_no)
                if directive in (".asciz", ".string"):
                    blob += b"\x00"
                items.append((addr, "bytes", blob, line_no))
                addr += len(blob)
            elif directive in (".byte", ".half", ".word", ".quad"):
                size = {".byte": 1, ".half": 2, ".word": 4, ".quad": 8}[directive]
                vals = [v.strip() for v in arg.split(",") if v.strip()]
                items.append((addr, "data", (size, vals), line_no))
                addr += size * len(vals)
            elif directive in (".float", ".double"):
                size = 4 if directive == ".float" else 8
                vals = [v.strip() for v in arg.split(",") if v.strip()]
                items.append((addr, "fpdata", (size, vals), line_no))
                addr += size * len(vals)
            else:
                raise AsmError(f"line {line_no}: unknown directive {directive}")
            continue
        mnemonic = line.split(None, 1)[0].lower()
        if mnemonic == "li":
            # numeric only, so length is known in pass 1
            ops = [o.strip() for o in line.split(None, 1)[1].split(",")]
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: li rd, value")
            try:
                value = parse_int(ops[1], {}, line_no)
            except AsmError:
                raise AsmError(f"line {line_no}: li takes a numeric "
                               f"constant (use la for labels)")
            words = li_words(parse_reg(ops[0], line_no), value)
            items.append((addr, "words", words, line_no))
            addr += 4 * len(words)
        elif mnemonic in ("la", "call"):
            items.append((addr, "instr", line, line_no))
            addr += 8          # fixed 2-instruction expansion
        else:
            items.append((addr, "instr", line, line_no))
            addr += 4

    # ---- pass 2: encode ----------------------------------------------
    out = {}   # addr -> bytes
    for addr, kind, payload, line_no in items:
        if kind == "org":
            continue
        if kind == "words":
            for i, w in enumerate(payload):
                out[addr + 4 * i] = (w & 0xFFFFFFFF).to_bytes(4, "little")
        elif kind == "bytes":
            out[addr] = payload
        elif kind == "data":
            size, vals = payload
            for i, v in enumerate(vals):
                val = parse_int(v, labels, line_no)
                out[addr + size * i] = (val & ((1 << (8 * size)) - 1)).to_bytes(size, "little")
        elif kind == "fpdata":
            import struct as _struct
            size, vals = payload
            for i, v in enumerate(vals):
                try:
                    x = float(v)
                except ValueError:
                    raise AsmError(f"line {line_no}: bad FP constant {v!r}")
                out[addr + size * i] = _struct.pack(
                    "<f" if size == 4 else "<d", x)
        else:
            words = encode_instr(payload, addr, labels, line_no)
            for i, w in enumerate(words):
                out[addr + 4 * i] = (w & 0xFFFFFFFF).to_bytes(4, "little")

    if not out:
        return [], labels
    lo, hi = min(out), max(out)
    blob = bytearray(hi + 4 - lo)
    for a, b in out.items():
        blob[a - lo:a - lo + len(b)] = b
    if len(blob) % 4:
        blob += b"\x00" * (4 - len(blob) % 4)
    words = [int.from_bytes(blob[i:i + 4], "little")
             for i in range(0, len(blob), 4)]
    return words, labels


def encode_instr(line, pc, labels, line_no):
    parts = line.split(None, 1)
    mnemonic = parts[0].lower()
    ops = [o.strip() for o in parts[1].split(",")] if len(parts) > 1 else []
    M = mnemonic.upper()

    if mnemonic in NOT_YET or mnemonic.split(".")[0] in NOT_YET:
        raise AsmError(f"line {line_no}: {mnemonic} is specified in "
                       f"F64-ISA.md for a later stage and is not "
                       f"assembled in Stage 1")

    # pseudo-instructions
    if mnemonic == "nop":
        return [NOP]
    if mnemonic == "mv":
        return [enc_i("ADDI", parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no), 0)]
    if mnemonic == "ret":
        return [enc_i("JALR", 0, ABI["ra"], 0)]
    if mnemonic == "j":
        return [enc_j(0, parse_int(ops[0], labels, line_no) - pc)]
    if mnemonic == "call":
        target = parse_int(ops[0], labels, line_no)
        # AUIPC ra, hi ; JALR ra, lo(ra) -- fixed 2 words
        off = target - pc
        hi = (off + 0x800) >> 12
        lo = off - (hi << 12)
        return [enc_u("AUIPC", ABI["ra"], hi & 0xFFFFF),
                enc_i("JALR", ABI["ra"], ABI["ra"], lo)]
    if mnemonic == "la":
        return _la_words(parse_reg(ops[0], line_no),
                         parse_int(ops[1], labels, line_no), pc)
    if mnemonic in ("beqz", "bnez"):
        return [enc_b("BEQ" if mnemonic == "beqz" else "BNE",
                      parse_reg(ops[0], line_no), 0,
                      parse_int(ops[1], labels, line_no) - pc)]
    if mnemonic == "neg":
        return [enc_alu_r("SUB", parse_reg(ops[0], line_no), 0,
                          parse_reg(ops[1], line_no))]
    if mnemonic == "not":
        return [enc_i("XORI", parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no), -1)]
    if mnemonic == "seqz":
        return [enc_i("SLTIU", parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no), 1)]
    if mnemonic == "snez":
        return [enc_alu_r("SLTU", parse_reg(ops[0], line_no), 0,
                          parse_reg(ops[1], line_no))]

    # scalar FP (Stage 4a)
    if mnemonic in ("flw", "fld", "fsw", "fsd"):
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[1]) \
            if len(ops) == 2 else None
        if not m:
            raise AsmError(f"line {line_no}: {mnemonic} vd, offset(base)")
        off = _check_range(
            parse_int(m.group(1), labels, line_no)
            if m.group(1).strip() else 0,
            -16384, 16383, "FP load/store offset", line_no)
        vd = parse_vreg(ops[0], line_no)
        base_reg = parse_reg(m.group(2), line_no)
        if mnemonic in ("flw", "fld"):
            return [enc_i(mnemonic.upper(), vd, base_reg, off)]
        return [enc_s(mnemonic.upper(), vd, base_reg, off)]
    if mnemonic in ("fmv.s", "fmv.d", "fabs.s", "fabs.d",
                    "fneg.s", "fneg.d"):
        fmt = mnemonic[-1].upper()
        op_name = {"fmv": "FSGNJ", "fabs": "FSGNJX",
                   "fneg": "FSGNJN"}[mnemonic.split(".")[0]]
        vd, vs = parse_vreg(ops[0], line_no), parse_vreg(ops[1], line_no)
        return [enc_fp_r(op_name, vd, vs, vs, fmt=fmt)]
    if M in FUNCT_FP_MV:
        ops, rm = _fp_rm_suffix(ops, line_no)
        if len(ops) != 2:
            raise AsmError(f"line {line_no}: {mnemonic} rd, rs1 [, rm]")
        dest_gpr = M.startswith(("FCVT.W", "FCVT.L", "FMV.X",
                                 "FCLASS"))
        src_gpr = M in ("FMV.W.X", "FMV.D.X") or \
            (M.startswith("FCVT.") and M.split(".")[2]
             in ("W", "WU", "L", "LU"))
        rd = parse_reg(ops[0], line_no) if dest_gpr \
            else parse_vreg(ops[0], line_no)
        rs1 = parse_reg(ops[1], line_no) if src_gpr \
            else parse_vreg(ops[1], line_no)
        return [enc_fp_mv(M, rd, rs1, rm=rm)]
    _fp_parts = mnemonic.split(".")
    _fp_base = _fp_parts[0].upper()
    if _fp_base in FUNCT_FP_R or _fp_base in FUNCT_FP_R3:
        if len(_fp_parts) != 2 or _fp_parts[1] not in ("s", "d"):
            raise AsmError(f"line {line_no}: {mnemonic} needs a "
                           f".s or .d format suffix")
        fmt = _fp_parts[1].upper()
        if _fp_base in FUNCT_FP_R3:
            if ops and ops[-1].strip().lower() in _FP_RM_NAMES:
                raise AsmError(f"line {line_no}: {mnemonic} always "
                               f"uses dynamic rounding (no rm operand)")
            if len(ops) != 4:
                raise AsmError(f"line {line_no}: {mnemonic} "
                               f"vd, vs1, vs2, vs3")
            return [enc_fp_r3(_fp_base,
                              *[parse_vreg(o, line_no) for o in ops],
                              fmt=fmt)]
        ops, rm = _fp_rm_suffix(ops, line_no)
        if _fp_base == "FSQRT":
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: {mnemonic} vd, vs1")
            return [enc_fp_r(_fp_base, parse_vreg(ops[0], line_no),
                             parse_vreg(ops[1], line_no), 0,
                             fmt=fmt, rm=rm)]
        if len(ops) != 3:
            raise AsmError(f"line {line_no}: {mnemonic} vd, vs1, vs2")
        rd = parse_reg(ops[0], line_no) \
            if _fp_base in ("FEQ", "FLT", "FLE") \
            else parse_vreg(ops[0], line_no)
        return [enc_fp_r(_fp_base, rd, parse_vreg(ops[1], line_no),
                         parse_vreg(ops[2], line_no), fmt=fmt, rm=rm)]

    # core instructions
    if M in FUNCT_R3:
        if len(ops) != 4:
            raise AsmError(f"line {line_no}: {mnemonic} rd, rs1, rs2, rs3")
        return [enc_r3(M, parse_reg(ops[0], line_no),
                       parse_reg(ops[1], line_no),
                       parse_reg(ops[2], line_no),
                       parse_reg(ops[3], line_no))]
    if M in ("SEXT.B", "SEXT.H", "SEXT.W"):
        M = M.replace(".", "_")
    if M in FUNCT_ALU:
        rd = parse_reg(ops[0], line_no)
        rs1 = parse_reg(ops[1], line_no)
        if M in UNARY_ALU:
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: {mnemonic} rd, rs1")
            return [enc_alu_r(M, rd, rs1, 0)]
        return [enc_alu_r(M, rd, rs1, parse_reg(ops[2], line_no))]
    if M in I_ALU:
        imm = _check_range(parse_int(ops[2], labels, line_no),
                           -16384, 16383, "imm15", line_no)
        return [enc_i(M, parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no), imm)]
    if M in SHIFT_I:
        sh = _check_range(parse_int(ops[2], labels, line_no),
                          0, 63, "shamt", line_no)
        return [enc_i(M, parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no), sh)]
    if M in ("LUI", "AUIPC", "LI20"):
        imm = parse_int(ops[1], labels, line_no)
        return [enc_u(M, parse_reg(ops[0], line_no), imm & 0xFFFFF)]
    if M in LOADS or M in STORES:
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[1])
        if not m:
            raise AsmError(f"line {line_no}: expected offset(base)")
        off = _check_range(
            parse_int(m.group(1), labels, line_no) if m.group(1).strip() else 0,
            -16384, 16383, "load/store offset", line_no)
        reg = parse_reg(ops[0], line_no)
        base = parse_reg(m.group(2), line_no)
        if M in LOADS:
            return [enc_i(M, reg, base, off)]
        return [enc_s(M, reg, base, off)]
    if mnemonic in ("bgt", "ble", "bgtu", "bleu"):
        # pseudo: swapped-operand forms of blt/bge/bltu/bgeu
        base = {"bgt": "BLT", "ble": "BGE",
                "bgtu": "BLTU", "bleu": "BGEU"}[mnemonic]
        return [enc_b(base, parse_reg(ops[1], line_no),
                      parse_reg(ops[0], line_no),
                      parse_int(ops[2], labels, line_no) - pc)]
    if M in BRANCHES:
        return [enc_b(M, parse_reg(ops[0], line_no),
                      parse_reg(ops[1], line_no),
                      parse_int(ops[2], labels, line_no) - pc)]
    if M == "JAL":
        if len(ops) == 1:
            return [enc_j(ABI["ra"], parse_int(ops[0], labels, line_no) - pc)]
        return [enc_j(parse_reg(ops[0], line_no),
                      parse_int(ops[1], labels, line_no) - pc)]
    if M == "JALR":
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[1])
        if not m:
            raise AsmError(f"line {line_no}: jalr rd, offset(rs1)")
        off = parse_int(m.group(1), labels, line_no) if m.group(1).strip() else 0
        return [enc_i("JALR", parse_reg(ops[0], line_no),
                      parse_reg(m.group(2), line_no), off)]
    if M in SYSTEM_OPS:
        return [enc_i("SYSTEM", 0, 0, SYS_FUNCT[SYSTEM_OPS[M]])]
    if M in CSR_OPS:
        csr = CSR.get(ops[1].lower())
        if csr is None:
            csr = parse_int(ops[1], labels, line_no)
        return [enc_i(M, parse_reg(ops[0], line_no),
                      parse_reg(ops[2], line_no), csr)]
    if M in CSR_I_OPS:
        csr = CSR.get(ops[1].lower())
        if csr is None:
            csr = parse_int(ops[1], labels, line_no)
        imm5 = _check_range(parse_int(ops[2], labels, line_no),
                            0, 31, "csr imm5", line_no)
        return [enc_i(M, parse_reg(ops[0], line_no), imm5, csr)]
    if mnemonic == "csrr":   # pseudo: csrr rd, csr
        csr = CSR.get(ops[1].lower(), None)
        if csr is None:
            csr = parse_int(ops[1], labels, line_no)
        return [enc_i("CSRRS", parse_reg(ops[0], line_no), 0, csr)]
    if mnemonic in ("csrs", "csrc"):   # pseudo: csrs/csrc rd, csr, rs
        csr = CSR.get(ops[1].lower(), None)
        if csr is None:
            csr = parse_int(ops[1], labels, line_no)
        return [enc_i("CSRRS" if mnemonic == "csrs" else "CSRRC",
                      parse_reg(ops[0], line_no),
                      parse_reg(ops[2], line_no), csr)]
    if mnemonic == "csrw":   # pseudo: csrw csr, rs
        csr = CSR.get(ops[0].lower(), None)
        if csr is None:
            csr = parse_int(ops[0], labels, line_no)
        return [enc_i("CSRRW", 0, parse_reg(ops[1], line_no), csr)]
    if M == "PREFETCH":
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[0])
        if not m:
            raise AsmError(f"line {line_no}: prefetch offset(base)")
        off = parse_int(m.group(1), labels, line_no) if m.group(1).strip() else 0
        return [enc_i("PREFETCH", 0, parse_reg(m.group(2), line_no), off)]
    if M == "CACHE":
        # cache clean|invalidate|flush, offset(base)  (flush = clean+inv)
        sel = {"clean": 0, "invalidate": 1, "flush": 2,
               "clean+invalidate": 2}.get(ops[0].lower())
        if sel is None:
            raise AsmError(f"line {line_no}: cache clean|invalidate|flush, "
                           f"offset(base)")
        m = re.fullmatch(r"(.*?)" + r"\(([^)]+)\)", ops[1])
        if not m:
            raise AsmError(f"line {line_no}: cache op, offset(base)")
        off = parse_int(m.group(1), labels, line_no) if m.group(1).strip() else 0
        if off:
            raise AsmError(f"line {line_no}: cache address is rs1 exactly, "
                           f"no offset")
        return [enc_i("CACHE", 0, parse_reg(m.group(2), line_no), sel)]

    raise AsmError(f"line {line_no}: unknown mnemonic {mnemonic!r}")


# --------------------------------------------------------------------------
# Self-test: assemble -> run in golden model -> check architectural state.
# --------------------------------------------------------------------------

def _run(source, mem_size=1 << 20):
    words, labels = assemble(source)
    cpu = F64(mem_size=mem_size)
    cpu.load_program(words)
    result = cpu.run()
    return cpu, labels, result


def self_test():
    n = 0

    def check(cond, label):
        nonlocal n
        assert cond, f"FAIL: {label}"
        n += 1

    # Fibonacci: fib(20) = 6765, loop + branches + labels
    cpu, labels, res = _run("""
            li   a0, 0          ; fib(n-2)
            li   a1, 1          ; fib(n-1)
            li   a2, 20
    loop:   beqz a2, done
            add  a3, a0, a1
            mv   a0, a1
            mv   a1, a3
            addi a2, a2, -1
            j    loop
    done:   ebreak
    """)
    check(res == "ebreak", "fib program halts")
    check(cpu.regs[10] == 6765, f"fib(20)=6765 (got {cpu.regs[10]})")
    check(labels["loop"] == 12, "label addresses")

    # Call/ret, stack, load/store round-trip
    cpu, _, res = _run("""
            li   sp, 0x8000
            li   a0, 21
            call double
            sd   a0, -8(sp)
            li   a0, 0
            ld   a1, -8(sp)
            ebreak
    double: add  a0, a0, a0
            ret
    """)
    check(cpu.regs[11] == 42, "call/double/store/load = 42")
    check(cpu.regs[2] == 0x8000, "sp preserved")

    # li expansion: small, 20-bit, 32-bit, full 64-bit, negative
    for value in (0, 1, -1, 16383, -16384, 100000, -100000,
                  0xDEADBEEF, 0x12345678, -123456789,
                  0x123456789ABCDEF0, 0xFFFFFFFFFFFFFFFF,
                  0x8000000000000000, 0x0000FFFF0000FFFF):
        cpu, _, _ = _run(f"li a0, {value:#x}\n ebreak\n"
                         if value >= 0 else f"li a0, {value}\n ebreak\n")
        check(cpu.regs[10] == value & ((1 << 64) - 1),
              f"li {value:#x} round-trip")

    # la + data directives + byte loads
    cpu, labels, _ = _run("""
            la   a0, msg
            lbu  a1, 0(a0)
            lbu  a2, 1(a0)
            ld   a3, 8(a0)
            ebreak
            .align 8
    msg:    .byte 0x48, 0x69    ; "Hi"
            .align 8
            .quad 0x1122334455667788
    """)
    check(cpu.regs[11] == 0x48 and cpu.regs[12] == 0x69, "la + .byte")
    check(cpu.regs[13] == 0x1122334455667788, ".quad via la")

    # Memory copy loop with pointer arithmetic (LenaOS-ish memcpy)
    cpu, _, _ = _run("""
            la   a0, src
            li   a1, 0x4000
            li   a2, 8
    copy:   beqz a2, done
            ld   a3, 0(a0)
            sd   a3, 0(a1)
            addi a0, a0, 8
            addi a1, a1, 8
            addi a2, a2, -1
            j    copy
    done:   ebreak
            .align 8
    src:    .quad 10, 20, 30, 40, 50, 60, 70, 80
    """)
    copied = [cpu.read_mem(0x4000 + 8 * i, 8) for i in range(8)]
    check(copied == [10, 20, 30, 40, 50, 60, 70, 80], "memcpy 8 quadwords")

    # CSR pseudo-ops, shifts, unary ops, ABI register names
    cpu, _, _ = _run("""
            li   t0, 0x123
            csrw sscratch, t0
            csrr t1, sscratch
            li   t2, 0x8000
            clz  t3, t2
            slli s2, t1, 4
            seqz s3, zero
            snez s4, t1
            neg  s5, t1
            not  s6, zero
            ebreak
    """)
    check(cpu.regs[6] == 0x123, "csrw/csrr (t1=r6)")
    check(cpu.regs[28] == 48, "clz via assembler (t3=r28)")
    check(cpu.regs[18] == 0x1230, "slli")
    check(cpu.regs[19] == 1 and cpu.regs[20] == 1, "seqz/snez")
    check(cpu.regs[21] == (-0x123) & ((1 << 64) - 1), "neg")
    check(cpu.regs[22] == (1 << 64) - 1, "not")

    # Encoding spot-checks against the model's encoders (round-trip)
    words, _ = assemble("add r3, r1, r2\naddi r3, r1, -5\n"
                        "ld r4, 16(r1)\nsd r4, -8(r2)\nnop\n")
    check(words[0] == enc_alu_r("ADD", 3, 1, 2), "encode add")
    check(words[1] == enc_i("ADDI", 3, 1, -5), "encode addi")
    check(words[2] == enc_i("LD", 4, 1, 16), "encode ld")
    check(words[3] == enc_s("SD", 4, 2, -8), "encode sd")
    check(words[4] == NOP, "encode nop")

    # Errors are loud, not silent
    for bad, why in [("fadd f1, f2, f3", "FP needs .s/.d suffix"),
                     ("vdot v1, v2, v3", "SIMD not yet assembled"),
                     ("add r1, r2, r99", "bad register"),
                     ("addi r1, r2, 99999", "imm15 range"),
                     ("beq r1, r2, nowhere", "undefined label"),
                     ("frobnicate r1", "unknown mnemonic")]:
        try:
            assemble(bad)
            check(False, f"should reject: {why}")
        except AsmError:
            check(True, f"rejects {why}")

    # Stage 1: addc/subb/madd, .ascii/.asciz, csrs/csrc, cache, char li,
    # new CSR names (stimecmp/pmpcfg0/pmpaddr0/sarch via the CSR table)
    cpu, labels, _ = _run("""
            li   a0, 100
            li   a1, 23
            li   a2, 1
            addc a3, a0, a1, a2
            subb a4, a0, a1, a2
            madd a5, a0, a1, a2
            li   t0, 0x10
            csrw sscratch, t0
            li   t1, 0x01
            csrs t2, sscratch, t1
            csrc t3, sscratch, t0
            csrr t4, sscratch
            csrr t5, sarch
            li   t6, 'A'
            cache clean, 0(a0)
            cache invalidate, (a0)
            cache flush, (a0)
            la   s2, msg
            lbu  s3, 0(s2)
            lbu  s4, 6(s2)
            lbu  s5, 7(s2)
            ebreak
    msg:    .ascii "Hi; #x"
            .asciz "!"
    """)
    check(cpu.regs[13] == 124, "addc via assembler")
    check(cpu.regs[14] == 76, "subb via assembler")
    check(cpu.regs[15] == 2301, "madd via assembler")
    check(cpu.regs[7] == 0x10, "csrs returns old value (t2=r7)")
    check(cpu.regs[28] == 0x11, "csrc returns old value (t3=r28)")
    check(cpu.regs[29] == 0x01, "sscratch after csrs/csrc (t4=r29)")
    check(cpu.regs[30] == 1, "csrr sarch = FP present (t5=r30)")
    check(cpu.regs[31] == 0x41, "li char literal (t6=r31)")
    check(cpu.regs[19] == 0x48, ".ascii first byte (comment chars in string)")
    check(cpu.regs[20] == 0x21, ".asciz byte after .ascii")
    check(cpu.regs[21] == 0, ".asciz NUL terminator")
    cpu, _, _ = _run("li a0, 5\nli a1, 3\nbgt a0, a1, yes\n"
                     "li a2, 1\nebreak\nyes: li a2, 2\nebreak\n")
    check(cpu.regs[12] == 2, "bgt pseudo-instruction")
    words, _ = assemble("csrw stimecmp, a0\ncsrw pmpcfg0, a0\n"
                        "csrw pmpaddr7, a0\neret\n")
    check(len(words) == 4, "new CSR names + eret assemble")
    for bad, why in [("fadd.q f1, f2, f3", "bad FP format suffix rejected"),
                     ("fmadd.d v1, v2, v3, v4, rne", "FMA rm rejected"),
                     ("fadd.d v1, v2, r3", "FP reg required"),
                     ("amoadd.w a0, a1, (a2)", "atomic rejected"),
                     ("crc32c a0, a1, a2", "crypto rejected"),
                     ("vdot_u8s8 v1, v2, v3", "SIMD rejected"),
                     ("addc a0, a1, a2", "addc needs 4 operands")]:
        try:
            assemble(bad)
            check(False, f"should reject: {why}")
        except AsmError:
            check(True, f"rejects {why}")

    # Stage 4a: scalar FP assembly round-trip through the model.
    # FS must be enabled first (sstatus bit 5), exactly as LenaOS
    # would; .double/.float constants, rm operand, fmv/fabs/fneg.
    cpu, _, res = _run("""
            li   t0, 32
            csrw sstatus, t0
            la   a0, vals
            fld  v1, 0(a0)
            fld  v2, 8(a0)
            fadd.d v3, v1, v2
            fmul.d v4, v1, v2, rne
            fmadd.d v5, v1, v2, v3
            fcvt.l.d a1, v3
            fmv.x.d a2, v3
            fneg.d v6, v1
            fabs.d v7, v6
            flw  v8, 24(a0)
            fcvt.d.s v9, v8
            feq.d a3, v1, v1
            fsd  v3, 16(a0)
            ld   a4, 16(a0)
            csrr a5, fcsr
            ebreak
            .align 8
    vals:   .double 1.5, 2.25, 0
            .float -0.5
    """)
    import struct as _st
    d = lambda x: _st.unpack("<Q", _st.pack("<d", x))[0]
    check(res == "ebreak", "FP program halts")
    check(cpu.vregs[3] == d(3.75), "fadd.d via assembler")
    check(cpu.vregs[4] == d(3.375), "fmul.d rne via assembler")
    check(cpu.vregs[5] == d(7.125), "fmadd.d via assembler")
    check(cpu.regs[11] == 4, "fcvt.l.d 3.75 RNE = 4")
    check(cpu.regs[12] == d(3.75), "fmv.x.d via assembler")
    check(cpu.vregs[6] == d(-1.5) and cpu.vregs[7] == d(1.5),
          "fneg.d/fabs.d pseudos")
    check(cpu.vregs[9] == d(-0.5), "flw + fcvt.d.s via assembler")
    check(cpu.regs[13] == 1, "feq.d via assembler")
    check(cpu.regs[14] == d(3.75), "fsd/ld round trip")
    check(cpu.regs[15] == 0x01, "fcsr NX from fcvt.l.d rounding")

    print(f"PASS {n} checks (f64_asm self-test, round-trip via golden model)")
    return n


if __name__ == "__main__":
    self_test()
