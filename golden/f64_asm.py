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
not, seqz/snez, csrr/csrw/csrs/csrc, fmv.s/.d, fabs.s/.d, fneg.s/.d),
and (Stage 4b) 128-bit SIMD: vld/vst, vadd.i8 .. vfma.f64,
vdot.s8/vdot.u8s8, vshuffle, saturating/widening/narrowing ops,
vzip/vunzip, vbcast, vsplat/shift-immediates, mask compare/logic
(kand/kor/kxor/knot, kmov.k.x/kmov.x.k); an optional trailing k1-k7
operand is the governing mask (k0/unmasked by default), and
LR/SC/AMO atomics (DECISIONS #21): lr.w/lr.d rd, (rs1),
sc.w/sc.d rd, rs2, (rs1), amo{add,swap,xor,and,or,min,max,minu,
maxu}.w/.d rd, rs2, (rs1), each with optional .aq/.rl/.aqrl
suffix after the size (lr.d.aq, sc.d.rl, amoadd.w.aqrl; .aq.rl
also accepted).  The address is exactly (rs1) -- 0(rs1) is
accepted, a nonzero offset is an error (no offset field).  Crypto
mnemonics are specified in ../docs/F64-ISA.md for a later stage
but NOT assembled here; they raise AsmError rather than emitting
a guessed encoding.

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
            vadd.i8 v3, v1, v2, k1  ; SIMD, masked by k1
            vdot.s8 v4, v1, v2      ; int8 dot product, accumulate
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
t0..t6 (see F64-ISA.md section 3 for the ABI).  Stage 6a/6b/6c SoC
addresses are predefined symbols (uart_data, timer_base, mtime,
mtimecmp0, gpio_base, gpio_out, plic_base, plic_claim0,
bootrom_base, sd_base, sd_control, sd_status, sd_lba, sd_buffer,
...; DECISIONS #17/#19/#20), usable in li and label arithmetic.
"""

import ast
import os
import re
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from f64_model import (OP, FUNCT_ALU, FUNCT_R3, UNARY_ALU, SYS_FUNCT, CSR,
                       FUNCT_FP_R, FUNCT_FP_R3, FUNCT_FP_MV, F64, enc_r,
                       enc_alu_r, enc_r3, enc_i, enc_s, enc_b, enc_u,
                       enc_j, enc_fp_r, enc_fp_r3, enc_fp_mv, NOP,
                       enc_v, enc_vld, enc_vst, enc_vbcast, enc_vi,
                       enc_k, enc_atomic, enc_amo, FUNCT_AMO,
                       UART_DATA, UART_STATUS, TIMER_BASE, MTIME,
                       MTIME_FREQ, MSIP, MTIMECMP, GPIO_BASE, GPIO_OUT,
                       GPIO_OE, GPIO_IN, GPIO_IRQ_MASK, GPIO_IRQ_STATUS,
                       GPIO_OUT_SET, GPIO_OUT_CLEAR, PLIC_BASE,
                       PLIC_PRIORITY, PLIC_PENDING, PLIC_ENABLE,
                       PLIC_THRESHOLD, PLIC_CLAIM, BOOTROM_BASE,
                       BOOT_IMAGE_LBA, DDR_BASE, DDR_SIZE, DISP_BASE, ETH_BASE,
                       ETH_TX_BUF, ETH_RX_BUF, AUDIO_BASE, AUDIO_BUF,
                       SD_BASE, SD_CONTROL, SD_STATUS, SD_LBA,
                       SD_IRQ_ENABLE, SD_CAPACITY, SD_CLK_DIV,
                       SD_BUFFER, PS2_BASE, PS2_PORTS)

ABI = {"zero": 0, "ra": 1, "sp": 2, "gp": 3, "tp": 4,
       "t0": 5, "t1": 6, "t2": 7, "fp": 8, "s0": 8, "s1": 9}
ABI.update({f"a{i}": 10 + i for i in range(8)})        # a0..a7 = r10..r17
ABI.update({f"s{i}": 16 + i for i in range(2, 12)})    # s2..s11 = r18..r27
ABI.update({f"t{i}": 25 + i for i in range(3, 7)})     # t3..t6 = r28..r31

# Predefined SoC symbols (Stage 6a/6b, DECISIONS #17/#19/#20): usable
# anywhere a
# label/constant is, including `li rd, gpio_base` and `ld rd,
# plic_claim0-plic_base(r1)`-style offsets via label arithmetic.
# Reserved names: defining a label with one of these is an error.
PREDEFINED = {
    "uart_data": UART_DATA, "uart_status": UART_STATUS,
    "timer_base": TIMER_BASE, "mtime": MTIME, "mtime_freq": MTIME_FREQ,
    "gpio_base": GPIO_BASE, "gpio_out": GPIO_OUT, "gpio_oe": GPIO_OE,
    "gpio_in": GPIO_IN, "gpio_irq_mask": GPIO_IRQ_MASK,
    "gpio_irq_status": GPIO_IRQ_STATUS, "gpio_out_set": GPIO_OUT_SET,
    "gpio_out_clear": GPIO_OUT_CLEAR,
    "plic_base": PLIC_BASE, "plic_pending": PLIC_PENDING,
    "bootrom_base": BOOTROM_BASE,
    "bootrom_entry": BOOTROM_BASE,
    "boot_image_lba": BOOT_IMAGE_LBA,
    "ddr_base": DDR_BASE, "ddr_size": DDR_SIZE,
    "disp_base": DISP_BASE,
    "eth_base": ETH_BASE, "eth_tx_buf": ETH_TX_BUF,
    "eth_rx_buf": ETH_RX_BUF,
    "audio_base": AUDIO_BASE, "audio_buf": AUDIO_BUF,
    "sd_base": SD_BASE, "sd_control": SD_CONTROL,
    "sd_status": SD_STATUS, "sd_lba": SD_LBA,
    "sd_irq_enable": SD_IRQ_ENABLE, "sd_capacity": SD_CAPACITY,
    "sd_clk_div": SD_CLK_DIV, "sd_buffer": SD_BUFFER,
    "ps2_base": PS2_BASE,
    "ps2_kbd_data": PS2_PORTS[0]["data"],
    "ps2_kbd_status": PS2_PORTS[0]["status"],
    "ps2_kbd_count": PS2_PORTS[0]["count"],
    "ps2_kbd_irq_enable": PS2_PORTS[0]["irq_enable"],
    "ps2_kbd_control": PS2_PORTS[0]["control"],
    "ps2_mouse_data": PS2_PORTS[1]["data"],
    "ps2_mouse_status": PS2_PORTS[1]["status"],
    "ps2_mouse_count": PS2_PORTS[1]["count"],
    "ps2_mouse_irq_enable": PS2_PORTS[1]["irq_enable"],
    "ps2_mouse_control": PS2_PORTS[1]["control"],
}
for _h in range(4):
    PREDEFINED[f"msip{_h}"] = MSIP[_h]
    PREDEFINED[f"mtimecmp{_h}"] = MTIMECMP[_h]
    PREDEFINED[f"plic_enable{_h}"] = PLIC_ENABLE[_h]
    PREDEFINED[f"plic_threshold{_h}"] = PLIC_THRESHOLD[_h]
    PREDEFINED[f"plic_claim{_h}"] = PLIC_CLAIM[_h]
for _i in range(32):
    PREDEFINED[f"plic_priority{_i}"] = PLIC_PRIORITY[_i]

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
# Specified in the ISA doc for a later stage, deliberately not
# assembled: crypto.  Base mnemonics; suffixed forms are rejected
# too -- see the prefix check in encode_instr.  (Scalar FP was in
# this list until Stage 4a, SIMD until Stage 4b, atomics until
# DECISIONS #21.)
NOT_YET = (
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


def parse_kreg(tok, line_no):
    """Mask register k0..k7 (k0 = all-ones)."""
    t = tok.strip().lower()
    m = re.fullmatch(r"k(\d+)", t)
    if m and 0 <= int(m.group(1)) <= 7:
        return int(m.group(1))
    raise AsmError(f"line {line_no}: bad mask register {tok!r}")


def _is_kreg(tok):
    return re.fullmatch(r"k[0-7]", tok.strip().lower()) is not None


def _vec_mask_suffix(ops):
    """Optional trailing governing-mask operand -> (ops, mask)."""
    if ops and _is_kreg(ops[-1]):
        return ops[:-1], int(ops[-1].strip().lower()[1:])
    return ops, 0


_VEC_WIDTHS = {"i8": "I8", "i16": "I16", "i32": "I32", "i64": "I64",
               "f32": "F32", "f64": "F64"}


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
    labels = dict(PREDEFINED)   # SoC symbols + program labels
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
                value = parse_int(ops[1], PREDEFINED, line_no)
            except AsmError:
                raise AsmError(f"line {line_no}: li takes a numeric "
                               f"constant or SoC symbol (use la for labels)")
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

    # SIMD (Stage 4b).  Width suffix .i8/.i16/.i32/.i64/.f32/.f64,
    # optional trailing governing mask k1..k7 (default k0 unmasked).
    if mnemonic in ("vld", "vst"):
        ops, mask = _vec_mask_suffix(ops)
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[1]) \
            if len(ops) == 2 else None
        if not m:
            raise AsmError(f"line {line_no}: {mnemonic} vd, "
                           f"offset(base) [, kN]")
        off = _check_range(
            parse_int(m.group(1), labels, line_no)
            if m.group(1).strip() else 0,
            -32768, 32752, "vector load/store offset", line_no)
        if off % 16:
            raise AsmError(f"line {line_no}: {mnemonic} offset must "
                           f"be a multiple of 16")
        vd = parse_vreg(ops[0], line_no)
        base_reg = parse_reg(m.group(2), line_no)
        if mnemonic == "vld":
            return [enc_vld(vd, base_reg, off, mask)]
        return [enc_vst(vd, base_reg, off, mask)]
    if mnemonic in ("kand", "kor", "kxor"):
        if len(ops) != 3:
            raise AsmError(f"line {line_no}: {mnemonic} kd, k1, k2")
        return [enc_k(mnemonic.upper(), parse_kreg(ops[0], line_no),
                      parse_kreg(ops[1], line_no),
                      parse_kreg(ops[2], line_no))]
    if mnemonic == "knot":
        if len(ops) != 2:
            raise AsmError(f"line {line_no}: knot kd, k1")
        return [enc_k("KNOT", parse_kreg(ops[0], line_no),
                      parse_kreg(ops[1], line_no))]
    if mnemonic == "kmov.k.x":
        if len(ops) != 2:
            raise AsmError(f"line {line_no}: kmov.k.x kd, rs1")
        return [enc_k("KMOV_K_X", parse_kreg(ops[0], line_no),
                      parse_reg(ops[1], line_no))]
    if mnemonic == "kmov.x.k":
        if len(ops) != 2:
            raise AsmError(f"line {line_no}: kmov.x.k rd, k1")
        return [enc_k("KMOV_X_K", parse_reg(ops[0], line_no),
                      parse_kreg(ops[1], line_no))]
    if mnemonic == "vmv.v":
        if len(ops) != 2:
            raise AsmError(f"line {line_no}: vmv.v vd, vs1")
        vs = parse_vreg(ops[1], line_no)
        return [enc_v("V_R", "VAND", parse_vreg(ops[0], line_no),
                      vs, vs, width="I64")]
    _vec_parts = mnemonic.split(".")
    _vec_base = _vec_parts[0]
    _V_R_BASES = {"vadd": "VADD", "vsub": "VSUB", "vmul": "VMUL",
                  "vmin": "VMIN", "vmax": "VMAX", "vand": "VAND",
                  "vor": "VOR", "vxor": "VXOR", "vsll": "VSLL",
                  "vsrl": "VSRL", "vsra": "VSRA",
                  "vcmp_eq": "VCMP_EQ", "vcmp_lt": "VCMP_LT",
                  "vshuffle": "VSHUFFLE", "vdot": "VDOT",
                  "vfma": "VFMA"}
    _V_R2_BASES = {"vadd_sat": "VADD_SAT", "vsub_sat": "VSUB_SAT",
                   "vmul_wide": "VMUL_WIDE", "vqmovn": "VQMOVN",
                   "vdot_u8s8": "VDOT_U8S8", "vabs": "VABS",
                   "vnot": "VNOT", "vinterleave": "VINTERLEAVE",
                   "vzip": "VINTERLEAVE",
                   "vdeinterleave": "VDEINTERLEAVE",
                   "vunzip": "VDEINTERLEAVE"}
    if _vec_base in _V_R_BASES or _vec_base in _V_R2_BASES \
            or _vec_base in ("vbcast", "vsplat"):
        suffix = _vec_parts[1] if len(_vec_parts) == 2 else None
        if len(_vec_parts) > 2:
            raise AsmError(f"line {line_no}: bad mnemonic {mnemonic}")
        ops, mask = _vec_mask_suffix(ops)
        # Fixed-width forms first.
        if _vec_base == "vdot":
            if suffix != "s8":
                raise AsmError(f"line {line_no}: vdot needs .s8 "
                               f"suffix (vdot.s8 vd, vs1, vs2)")
            if len(ops) != 3:
                raise AsmError(f"line {line_no}: vdot.s8 vd, vs1, vs2")
            return [enc_v("V_R", "VDOT",
                          *[parse_vreg(o, line_no) for o in ops],
                          width="I32", mask=mask)]
        if _vec_base == "vdot_u8s8":
            if suffix is not None:
                raise AsmError(f"line {line_no}: vdot_u8s8 takes no "
                               f"width suffix")
            if len(ops) != 3:
                raise AsmError(f"line {line_no}: "
                               f"vdot_u8s8 vd, vs1, vs2")
            return [enc_v("V_R2", "VDOT_U8S8",
                          *[parse_vreg(o, line_no) for o in ops],
                          width="I32", mask=mask)]
        if _vec_base == "vshuffle":
            if suffix not in (None, "i8"):
                raise AsmError(f"line {line_no}: vshuffle is bytewise "
                               f"(.i8 or no suffix)")
            if len(ops) != 3:
                raise AsmError(f"line {line_no}: "
                               f"vshuffle vd, vs1, vs2")
            return [enc_v("V_R", "VSHUFFLE",
                          *[parse_vreg(o, line_no) for o in ops],
                          width="I8", mask=mask)]
        if _vec_base == "vqmovn":
            if suffix not in (None, "i8"):
                raise AsmError(f"line {line_no}: vqmovn narrows "
                               f"i32->i8 (.i8 or no suffix)")
            if len(ops) != 3:
                raise AsmError(f"line {line_no}: "
                               f"vqmovn vd, vs1, vs2shift")
            return [enc_v("V_R2", "VQMOVN",
                          *[parse_vreg(o, line_no) for o in ops],
                          width="I8", mask=mask)]
        width = _VEC_WIDTHS.get(suffix)
        if width is None:
            raise AsmError(f"line {line_no}: {mnemonic} needs a width "
                           f"suffix (.i8/.i16/.i32/.i64/.f32/.f64)")
        if _vec_base == "vfma" and width not in ("F32", "F64"):
            raise AsmError(f"line {line_no}: vfma is .f32/.f64 only")
        if _vec_base == "vmul_wide" and width not in ("I8", "I16"):
            raise AsmError(f"line {line_no}: vmul_wide is .i8/.i16 "
                           f"(source width)")
        if _vec_base in ("vsll", "vsrl", "vsra", "vsplat") \
                and width in ("F32", "F64"):
            raise AsmError(f"line {line_no}: {mnemonic} is integer-"
                           f"width only")
        if _vec_base == "vsplat":
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: "
                               f"vsplat.width vd, imm5")
            imm = _check_range(parse_int(ops[1], labels, line_no),
                               -16, 15, "vsplat imm5", line_no)
            return [enc_vi("VSPLAT", parse_vreg(ops[0], line_no), 0,
                           imm, width=width, mask=mask)]
        if _vec_base == "vbcast":
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: "
                               f"vbcast.width vd, src")
            vd = parse_vreg(ops[0], line_no)
            src = ops[1].strip().lower()
            m = re.fullmatch(r"([vf]\d+)\[(\d+)\]", src)
            if m:
                idx = _check_range(int(m.group(2)), 0, 15,
                                   "vbcast element index", line_no)
                return [enc_vbcast(vd, parse_vreg(m.group(1), line_no),
                                   kind="ELEM", width=width,
                                   mask=mask, index=idx)]
            if re.fullmatch(r"[vf]\d+", src):
                return [enc_vbcast(vd, parse_vreg(src, line_no),
                                   kind="FP", width=width, mask=mask)]
            return [enc_vbcast(vd, parse_reg(src, line_no),
                               kind="GPR", width=width, mask=mask)]
        name = (_V_R_BASES.get(_vec_base)
                or _V_R2_BASES.get(_vec_base))
        op_name = "V_R" if _vec_base in _V_R_BASES else "V_R2"
        if name in ("VCMP_EQ", "VCMP_LT"):
            if len(ops) != 3:
                raise AsmError(f"line {line_no}: "
                               f"{mnemonic} kd, vs1, vs2")
            return [enc_v(op_name, name, parse_kreg(ops[0], line_no),
                          parse_vreg(ops[1], line_no),
                          parse_vreg(ops[2], line_no),
                          width=width, mask=mask)]
        if name in ("VABS", "VNOT", "VDEINTERLEAVE"):
            if len(ops) != 2:
                raise AsmError(f"line {line_no}: "
                               f"{mnemonic} vd, vs1")
            return [enc_v(op_name, name, parse_vreg(ops[0], line_no),
                          parse_vreg(ops[1], line_no), 0,
                          width=width, mask=mask)]
        if len(ops) != 3:
            raise AsmError(f"line {line_no}: "
                           f"{mnemonic} vd, vs1, vs2")
        if name in ("VSLL", "VSRL", "VSRA") and \
                re.fullmatch(r"-?(0x[0-9a-f]+|\d+)",
                             ops[2].strip().lower()):
            imm = _check_range(parse_int(ops[2], labels, line_no),
                               0, 31, "vector shift imm5", line_no)
            return [enc_vi(name + "_I", parse_vreg(ops[0], line_no),
                           parse_vreg(ops[1], line_no), imm,
                           width=width, mask=mask)]
        return [enc_v(op_name, name,
                      *[parse_vreg(o, line_no) for o in ops],
                      width=width, mask=mask)]

    # Atomics (DECISIONS #21): lr.w/.d rd, (rs1);
    # sc.w/.d rd, rs2, (rs1); amo<op>.w/.d rd, rs2, (rs1);
    # optional .aq/.rl/.aqrl (or .aq.rl) after the size.  Address
    # is exactly (rs1): 0(rs1) accepted, nonzero offset rejected.
    _atom_parts = mnemonic.split(".")
    _atom_base = _atom_parts[0]
    _AMO_BASES = {f"amo{name.lower()}": name for name in FUNCT_AMO}
    if _atom_base in ("lr", "sc") or _atom_base in _AMO_BASES:
        if len(_atom_parts) < 2 or _atom_parts[1] not in ("w", "d"):
            raise AsmError(f"line {line_no}: {mnemonic} needs a "
                           f".w or .d size suffix")
        size = _atom_parts[1].upper()
        aq = rl = False
        for suffix in _atom_parts[2:]:
            if suffix == "aq" and not aq:
                aq = True
            elif suffix == "rl" and not rl:
                rl = True
            elif suffix == "aqrl" and not aq and not rl:
                aq = rl = True
            else:
                raise AsmError(f"line {line_no}: bad atomic "
                               f"ordering suffix .{suffix} "
                               f"(want .aq/.rl/.aqrl)")
        want = 2 if _atom_base == "lr" else 3
        form = (f"{_atom_base}.{size.lower()} rd, (rs1)"
                if want == 2 else
                f"{_atom_base}.{size.lower()} rd, rs2, (rs1)")
        if len(ops) != want:
            raise AsmError(f"line {line_no}: {form}")
        m = re.fullmatch(r"(.*?)\(([^)]+)\)", ops[-1])
        if not m:
            raise AsmError(f"line {line_no}: {form}")
        off = parse_int(m.group(1), labels, line_no) \
            if m.group(1).strip() else 0
        if off:
            raise AsmError(f"line {line_no}: atomic address is "
                           f"(rs1) exactly, no offset field")
        rd = parse_reg(ops[0], line_no)
        rs1 = parse_reg(m.group(2), line_no)
        if _atom_base == "lr":
            return [enc_atomic("LR", rd, rs1, size=size,
                               aq=aq, rl=rl)]
        rs2 = parse_reg(ops[1], line_no)
        if _atom_base == "sc":
            return [enc_atomic("SC", rd, rs1, rs2, size=size,
                               aq=aq, rl=rl)]
        return [enc_amo(_AMO_BASES[_atom_base], rd, rs1, rs2,
                        size=size, aq=aq, rl=rl)]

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
                     ("vdot v1, v2, v3", "vdot needs .s8 suffix"),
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
    check(cpu.regs[30] == 0x1017, "csrr sarch = FP+SIMD+atomics+paging, VLEN 16 (t5=r30)")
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
    words, _ = assemble("csrw ptbr, a0\nsfence.vma\ncsrr a1, ptbr\n")
    check(len(words) == 3, "ptbr + sfence.vma assemble (Stage 5)")
    for bad, why in [("fadd.q f1, f2, f3", "bad FP format suffix rejected"),
                     ("fmadd.d v1, v2, v3, v4, rne", "FMA rm rejected"),
                     ("fadd.d v1, v2, r3", "FP reg required"),
                     ("crc32c a0, a1, a2", "crypto rejected"),
                     ("vadd v1, v2, v3", "vector op needs width suffix"),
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

    # Stage 4b: SIMD assembly round-trip through the model.
    # FS+VS enabled (sstatus 0xA0); splat/dot/mask/broadcast/LS.
    cpu, _, res = _run("""
            li   t0, 160
            csrw sstatus, t0
            vsplat.i8 v1, 3
            vsplat.i8 v2, -2
            vdot.s8 v3, v1, v2
            vdot_u8s8 v4, v1, v2
            vadd.i8 v5, v1, v2
            vcmp_lt.i8 k1, v2, v1
            vadd.i8 v6, v1, v1, k1
            kmov.x.k a0, k1
            li   a1, 0x4000
            vst  v3, 0(a1)
            vld  v7, 0(a1)
            vbcast.i32 v8, a0
            vbcast.i8 v9, v1[0]
            vsll.i8 v10, v1, 2
            vshuffle v11, v1, v2
            vfma.f32 v12, v1, v2
            kand k2, k1, k1
            knot k3, k1
            vmv.v v13, v3
            csrr a2, sarch
            ebreak
    """)
    check(res == "ebreak", "SIMD program halts")
    check(cpu.vregs[3] == 0xFFFFFFE8FFFFFFE8FFFFFFE8FFFFFFE8,
          "vdot.s8 via assembler (3*-2*4 = -24/lane)")
    check(cpu.vregs[5] == 0x01010101010101010101010101010101,
          "vadd.i8 via assembler")
    check(cpu.kregs[1] == 0xFFFF and cpu.regs[10] == 0xFFFF,
          "vcmp_lt.i8 + kmov.x.k via assembler")
    check(cpu.vregs[7] == cpu.vregs[3], "vst/vld round trip")
    check(cpu.vregs[9] == 0x03030303030303030303030303030303,
          "vbcast element via assembler")
    check(cpu.vregs[10] == 0x0C0C0C0C0C0C0C0C0C0C0C0C0C0C0C0C,
          "vsll.i8 immediate via assembler")
    check(cpu.kregs[2] == 0xFFFF and cpu.kregs[3] == 0,
          "kand/knot via assembler")
    check(cpu.vregs[13] == cpu.vregs[3], "vmv.v pseudo")
    check(cpu.regs[12] == 0x1017, "sarch SIMD+atomics+paging + VLEN 16")
    for bad, why in [("vadd.q v1, v2, v3", "bad vector width"),
                     ("vfma.i32 v1, v2, v3", "vfma integer width"),
                     ("vld v1, 8(a0)", "vld offset not multiple of 16"),
                     ("vcmp_eq.i8 v1, v2, v3", "vcmp dest must be k reg"),
                     ("kand k1, k2", "kand needs 3 operands"),
                     ("vsplat.i8 v1, 99", "vsplat imm5 range")]:
        try:
            assemble(bad)
            check(False, f"should reject: {why}")
        except AsmError:
            check(True, f"rejects {why}")

    # Stage 6a SoC symbols (DECISIONS #17): li + offset arithmetic,
    # GPIO/PLIC/timer/boot-ROM through the assembler into the model.
    cpu, labels, res = _run("""
            li   t0, gpio_base
            li   a0, 0x5a
            sd   a0, gpio_out-gpio_base(t0)
            li   a0, 0xff
            sd   a0, gpio_oe-gpio_base(t0)
            ld   a1, gpio_in-gpio_base(t0)
            li   t1, bootrom_base
            ld   a2, 8(t1)   ; header v2 magic at +8 (#26)
            li   t2, timer_base
            ld   a3, mtime_freq-timer_base(t2)
            li   t3, plic_base
            ld   a4, plic_pending-plic_base(t3)
            li   a5, plic_claim0
            ebreak
    """)
    check(res == "ebreak" and cpu.regs[11] == 0x5A,
          "SoC symbols: gpio out/oe/in via assembler")
    check(cpu.regs[12] == int.from_bytes(b"F64BOOT1", "little"),
          "SoC symbols: bootrom magic via assembler")
    check(cpu.regs[13] == 10_000_000 and cpu.regs[14] == 0
          and cpu.regs[15] == 0x10004010,
          "SoC symbols: mtime_freq/plic_pending/plic_claim0")
    check(labels["gpio_base"] == 0x10002000, "SoC symbols in label map")
    try:
        assemble("gpio_base: nop")
        check(False, "should reject redefining a SoC symbol")
    except AsmError:
        check(True, "rejects redefining a SoC symbol")

    # Stage 6b SD symbols (DECISIONS #19): INIT + CMD17 through the
    # assembler into the model (commands complete functionally).
    cpu, labels, res = _run("""
            li   t0, sd_base
            li   a0, 1
            sd   a0, sd_control-sd_base(t0)
            ld   a1, sd_status-sd_base(t0)
            ld   a2, sd_capacity-sd_base(t0)
            li   a0, 3
            sd   a0, sd_lba-sd_base(t0)
            li   a0, 2
            sd   a0, sd_control-sd_base(t0)
            li   t1, sd_buffer
            lbu  a3, 0(t1)
            lbu  a4, 511(t1)
            ebreak
    """)
    check(res == "ebreak" and cpu.regs[11] & 0x1A == 0x1A,
          "SD symbols: init done/ready/ccs via assembler")
    check(cpu.regs[12] == 1024, "SD symbols: capacity via assembler")
    check(cpu.regs[13] == (0xA5 + 3 * 31) & 0xFF
          and cpu.regs[14] == (0xA5 + 3 * 31 + 511 * 7) & 0xFF,
          "SD symbols: CMD17 pattern bytes via assembler")
    check(labels["sd_buffer"] == 0x10005200,
          "SD symbols in label map")
    try:
        assemble("sd_base: nop")
        check(False, "should reject redefining an SD symbol")
    except AsmError:
        check(True, "rejects redefining an SD symbol")

    # Stage 6c PS/2 symbols (DECISIONS #20).
    check(PREDEFINED["ps2_kbd_data"] == 0x10006000
          and PREDEFINED["ps2_mouse_data"] == 0x10006100,
          "PS/2 symbols: kbd/mouse data addresses")
    try:
        assemble("ps2_base: nop")
        check(False, "should reject redefining a PS/2 symbol")
    except AsmError:
        check(True, "rejects redefining a PS/2 symbol")

    # Atomics (DECISIONS #21): encoding spot-checks incl aq/rl
    # forms, a lock-style LR/SC loop and AMO round-trip, rejects.
    words, _ = assemble("lr.w a0, (a1)\nlr.d.aq a0, 0(a1)\n"
                        "sc.w.rl a2, a3, (a1)\n"
                        "amoadd.d.aqrl a2, a3, (a1)\n"
                        "amomaxu.w.aq.rl a2, a3, (a1)\n")
    check(words[0] == enc_atomic("LR", 10, 11, size="W"),
          "encode lr.w")
    check(words[1] == enc_atomic("LR", 10, 11, size="D", aq=True),
          "encode lr.d.aq")
    check(words[2] == enc_atomic("SC", 12, 11, 13, size="W",
                                 rl=True),
          "encode sc.w.rl")
    check(words[3] == enc_amo("ADD", 12, 11, 13, aq=True, rl=True),
          "encode amoadd.d.aqrl")
    check(words[4] == enc_amo("MAXU", 12, 11, 13, size="W",
                              aq=True, rl=True),
          "encode amomaxu.w.aq.rl")
    cpu, _, res = _run("""
            li   a0, 0x8000
            li   a1, 41
            sd   a1, 0(a0)
    retry:  lr.d.aq a2, (a0)
            addi a2, a2, 1
            sc.d.rl a3, a2, (a0)
            bnez a3, retry
            li   a4, 100
            amoadd.d a5, a4, (a0)
            ld   a6, 0(a0)
            amoswap.w a7, a4, (a0)
            lw   s2, 0(a0)
            ebreak
    """)
    check(res == "ebreak" and cpu.regs[13] == 0
          and cpu.regs[15] == 42 and cpu.regs[16] == 142
          and cpu.regs[17] == 142 and cpu.regs[18] == 100,
          "lr/sc loop + amoadd.d/amoswap.w via assembler")
    for bad, why in [("lr a0, (a1)", "lr needs .w/.d"),
                     ("lr.q a0, (a1)", "bad atomic size"),
                     ("lr.d.xx a0, (a1)", "bad ordering suffix"),
                     ("lr.d.aq.aq a0, (a1)", "duplicate .aq"),
                     ("sc.d a0, (a1)", "sc needs rs2"),
                     ("amoadd.d a0, a1, 8(a2)", "atomic offset"),
                     ("amoadd.d a0, a1, a2", "atomic needs (rs1)"),
                     ("amodiv.d a0, a1, (a2)", "unknown amo op")]:
        try:
            assemble(bad)
            check(False, f"should reject: {why}")
        except AsmError:
            check(True, f"rejects {why}")

    print(f"PASS {n} checks (f64_asm self-test, round-trip via golden model)")
    return n


if __name__ == "__main__":
    self_test()
