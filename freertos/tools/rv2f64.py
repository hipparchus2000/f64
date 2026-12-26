#!/usr/bin/env python3
"""rv2f64 -- static word-for-word translator: RV64IMA+Zicsr+Zifencei -> F64.

Why this exists: F64 (docs/F64-ISA.md in the f64 repo) is deliberately
RISC-V-shaped -- same 32 GPRs, same register ABI (ra/sp/gp/tp/t0-2/s0-1/
a0-7/s2-11/t3-6), same supervisor CSR numbers, same trap causes -- but
with its own fixed-32-bit encoding.  There is a Cranelift backend that
emits F64 from Rust, but no C compiler targets F64.  FreeRTOS (and lwIP)
are C.  So: compile the C with clang --target=riscv64
-march=rv64ima_zicsr_zifencei -mabi=lp64 (no compressed instructions, so
every instruction is one 32-bit word), link a flat image, then translate
each instruction word in the executable sections to the F64 encoding of
the same operation.  Translation is 1:1 and size-preserving, so every
PC-relative offset, address and data byte is unchanged.

Semantic deltas checked instruction by instruction:
  * immediates: F64 imm15 is wider than RV imm12; branch imm15<<2 wider
    than RV B-type; JAL imm20<<2 wider than RV J-type.  All RV offsets
    are representable.
  * LUI/AUIPC: identical semantics (sext32(imm20<<12); AUIPC adds PC).
  * ANDI/ORI/XORI sign-extend in both ISAs.
  * JALR: RV clears bit 0 of the target, F64 does not (misaligned
    target traps).  Compiled code only jumps to 4-aligned targets, so
    bit 0 is already 0.  Noted, not hidden.
  * CSR numbers for sstatus/sie/stvec/sscratch/sepc/scause/stval/sip/
    stimecmp/time/cycle are identical by design.  sstatus *bit
    positions* differ (F64 SIE=bit0, SPIE=bit1, SPP=bit2); code that
    touches sstatus bits must be written for F64 (our port is).
  * sret -> F64 ERET, wfi -> WFI, ecall/ebreak/fence/fence.i/
    sfence.vma map directly.
  * LR/SC/AMO: same semantics, aq/rl bits preserved.  F64 reservation
    granule is 32 bytes, no spurious SC failure.
  * Misaligned loads/stores trap on F64 (cause 4/6).  RV compiled code
    is naturally aligned except for packed structs / memcpy of
    unaligned data, which clang expands to byte accesses when it
    cannot prove alignment.  The trap handler reports any violation.
  * No FP: -mabi=lp64 with no F/D extension means no FP instructions
    are emitted; double math would become libcalls (we link none and
    use none).  F64 FS stays 0, so stray FP would trap illegal.

Any word that does not decode as a supported RV instruction is a hard
error: the translator never guesses.  Only SHF_EXECINSTR sections of
the ELF are translated; data is copied byte-for-byte.
"""
import struct
import sys

# F64 major opcodes (golden/f64_model.py OP table).
OP = {
    "ALU_R": 0x00, "ADDI": 0x01, "ANDI": 0x02, "ORI": 0x03, "XORI": 0x04,
    "SLTI": 0x05, "SLTIU": 0x06, "SLLI": 0x07, "SRLI": 0x08, "SRAI": 0x09,
    "LUI": 0x0A, "AUIPC": 0x0B, "LI20": 0x0C,
    "ADDIW": 0x0D, "SLLIW": 0x0E, "SRLIW": 0x0F, "SRAIW": 0x10,
    "LB": 0x18, "LH": 0x19, "LW": 0x1A, "LD": 0x1B,
    "LBU": 0x1C, "LHU": 0x1D, "LWU": 0x1E,
    "SB": 0x20, "SH": 0x21, "SW": 0x22, "SD": 0x23,
    "BEQ": 0x28, "BNE": 0x29, "BLT": 0x2A, "BGE": 0x2B,
    "BLTU": 0x2C, "BGEU": 0x2D, "JAL": 0x2E, "JALR": 0x2F,
    "SYSTEM": 0x40,
    "CSRRW": 0x41, "CSRRS": 0x42, "CSRRC": 0x43,
    "CSRRWI": 0x44, "CSRRSI": 0x45, "CSRRCI": 0x46,
    "LR": 0x48, "SC": 0x49, "AMO": 0x4A,
}
FUNCT_ALU = {
    "ADD": 0, "SUB": 1, "AND": 2, "OR": 3, "XOR": 4, "SLL": 5, "SRL": 6,
    "SRA": 7, "SLT": 8, "SLTU": 9, "MUL": 10, "MULH": 11, "MULHSU": 12,
    "MULHU": 13, "DIV": 14, "DIVU": 15, "REM": 16, "REMU": 17,
    "ADDW": 28, "SUBW": 29, "SLLW": 30, "SRLW": 31, "SRAW": 32,
    "MULW": 33, "DIVW": 34, "DIVUW": 35, "REMW": 36, "REMUW": 37,
}
FUNCT_AMO = {"ADD": 0, "SWAP": 1, "XOR": 2, "AND": 3, "OR": 4,
             "MIN": 5, "MAX": 6, "MINU": 7, "MAXU": 8}
# SYSTEM funct in imm15: ECALL 0, EBREAK 1, WFI 2, ERET 3, FENCE 4,
# FENCE.I 5, SFENCE.VMA 6.
SYS = {"ECALL": 0, "EBREAK": 1, "WFI": 2, "ERET": 3, "FENCE": 4,
       "FENCE.I": 5, "SFENCE.VMA": 6}


def enc_r(op, rd, rs1, rs2, funct):
    return (OP[op] << 25) | (rd << 20) | (rs1 << 15) | (rs2 << 10) | funct


def enc_i(op, rd, rs1, imm15):
    assert -16384 <= imm15 <= 16383, (op, imm15)
    return (OP[op] << 25) | (rd << 20) | (rs1 << 15) | (imm15 & 0x7FFF)


def enc_s(op, rs2, rs1, imm15):
    assert -16384 <= imm15 <= 16383, (op, imm15)
    return (OP[op] << 25) | (rs2 << 20) | (rs1 << 15) | (imm15 & 0x7FFF)


def enc_b(op, rs1, rs2, byte_offset):
    assert byte_offset % 4 == 0
    imm = byte_offset >> 2
    assert -16384 <= imm <= 16383
    imm &= 0x7FFF
    return ((OP[op] << 25) | (((imm >> 10) & 0x1F) << 20)
            | (rs1 << 15) | (rs2 << 10) | (imm & 0x3FF))


def enc_u(op, rd, imm20):
    return (OP[op] << 25) | (rd << 20) | (imm20 & 0xFFFFF)


def sext(v, bits):
    return v - (1 << bits) if v >> (bits - 1) else v


class Untranslatable(Exception):
    pass


def translate(w):
    """One RV64 word -> one F64 word.  Raises Untranslatable."""
    if w & 0x3 != 0x3:
        raise Untranslatable(f"compressed/16-bit parcel {w:#010x}")
    opcode = w & 0x7F
    rd = (w >> 7) & 0x1F
    f3 = (w >> 12) & 0x7
    rs1 = (w >> 15) & 0x1F
    rs2 = (w >> 20) & 0x1F
    f7 = (w >> 25) & 0x7F
    imm_i = sext(w >> 20, 12)
    imm_s = sext(((w >> 25) << 5) | rd, 12)
    imm_b = sext(((w >> 31) << 12) | (((w >> 7) & 1) << 11)
                 | (((w >> 25) & 0x3F) << 5) | (((w >> 8) & 0xF) << 1), 13)
    imm_u = (w >> 12) & 0xFFFFF
    imm_j = sext(((w >> 31) << 20) | (((w >> 12) & 0xFF) << 12)
                 | (((w >> 20) & 1) << 11) | (((w >> 21) & 0x3FF) << 1), 21)

    if opcode == 0x37:    # LUI
        return enc_u("LUI", rd, imm_u)
    if opcode == 0x17:    # AUIPC
        return enc_u("AUIPC", rd, imm_u)
    if opcode == 0x6F:    # JAL
        assert imm_j % 4 == 0
        return enc_u("JAL", rd, (imm_j >> 2) & 0xFFFFF)
    if opcode == 0x67:    # JALR
        if f3 != 0:
            raise Untranslatable(f"jalr f3={f3} {w:#010x}")
        return enc_i("JALR", rd, rs1, imm_i)
    if opcode == 0x63:    # branches
        name = {0: "BEQ", 1: "BNE", 4: "BLT", 5: "BGE",
                6: "BLTU", 7: "BGEU"}.get(f3)
        if name is None:
            raise Untranslatable(f"branch f3={f3} {w:#010x}")
        return enc_b(name, rs1, rs2, imm_b)
    if opcode == 0x03:    # loads
        name = {0: "LB", 1: "LH", 2: "LW", 3: "LD",
                4: "LBU", 5: "LHU", 6: "LWU"}.get(f3)
        if name is None:
            raise Untranslatable(f"load f3={f3} {w:#010x}")
        return enc_i(name, rd, rs1, imm_i)
    if opcode == 0x23:    # stores
        name = {0: "SB", 1: "SH", 2: "SW", 3: "SD"}.get(f3)
        if name is None:
            raise Untranslatable(f"store f3={f3} {w:#010x}")
        return enc_s(name, rs2, rs1, imm_s)
    if opcode in (0x13, 0x1B):    # OP-IMM / OP-IMM-32
        w32 = opcode == 0x1B
        if f3 == 0:
            return enc_i("ADDIW" if w32 else "ADDI", rd, rs1, imm_i)
        if w32 and f3 not in (1, 5):
            raise Untranslatable(f"op-imm-32 f3={f3} {w:#010x}")
        if f3 == 1:    # SLLI / SLLIW: imm[11:6] must be 0
            if (w >> 26) != 0:
                raise Untranslatable(f"slli imm {w:#010x}")
            return enc_i("SLLIW" if w32 else "SLLI", rd, rs1, (w >> 20) & 0x3F)
        if f3 == 5:    # SRLI/SRAI (+W forms): imm[11:6] 0 or 0x10
            hi = w >> 26
            if hi == 0:
                name = "SRLIW" if w32 else "SRLI"
            elif hi == 0x10:
                name = "SRAIW" if w32 else "SRAI"
            else:
                raise Untranslatable(f"srli/srai imm {w:#010x}")
            return enc_i(name, rd, rs1, (w >> 20) & 0x3F)
        name = {2: "SLTI", 3: "SLTIU", 4: "XORI", 6: "ORI", 7: "ANDI"}[f3]
        return enc_i(name, rd, rs1, imm_i)
    if opcode in (0x33, 0x3B):    # OP / OP-32
        w32 = opcode == 0x3B
        table = {
            (0x00, 0): "ADD", (0x20, 0): "SUB", (0x00, 1): "SLL",
            (0x00, 2): "SLT", (0x00, 3): "SLTU", (0x00, 4): "XOR",
            (0x00, 5): "SRL", (0x20, 5): "SRA", (0x00, 6): "OR",
            (0x00, 7): "AND",
            (0x01, 0): "MUL", (0x01, 1): "MULH", (0x01, 2): "MULHSU",
            (0x01, 3): "MULHU", (0x01, 4): "DIV", (0x01, 5): "DIVU",
            (0x01, 6): "REM", (0x01, 7): "REMU",
        }
        table32 = {
            (0x00, 0): "ADDW", (0x20, 0): "SUBW", (0x00, 1): "SLLW",
            (0x00, 5): "SRLW", (0x20, 5): "SRAW",
            (0x01, 0): "MULW", (0x01, 4): "DIVW", (0x01, 5): "DIVUW",
            (0x01, 6): "REMW", (0x01, 7): "REMUW",
        }
        name = (table32 if w32 else table).get((f7, f3))
        if name is None:
            raise Untranslatable(f"op f7={f7:#x} f3={f3} {w:#010x}")
        return enc_r("ALU_R", rd, rs1, rs2, FUNCT_ALU[name])
    if opcode == 0x0F:    # MISC-MEM
        if f3 == 0:
            return enc_i("SYSTEM", 0, 0, SYS["FENCE"])
        if f3 == 1:
            return enc_i("SYSTEM", 0, 0, SYS["FENCE.I"])
        raise Untranslatable(f"misc-mem f3={f3} {w:#010x}")
    if opcode == 0x73:    # SYSTEM
        if f3 == 0:
            imm12 = w >> 20
            if imm12 == 0 and rd == 0 and rs1 == 0:
                return enc_i("SYSTEM", 0, 0, SYS["ECALL"])
            if imm12 == 1 and rd == 0 and rs1 == 0:
                return enc_i("SYSTEM", 0, 0, SYS["EBREAK"])
            if w == 0x10200073:    # sret
                return enc_i("SYSTEM", 0, 0, SYS["ERET"])
            if w == 0x10500073:    # wfi
                return enc_i("SYSTEM", 0, 0, SYS["WFI"])
            if f7 == 0x09:         # sfence.vma rs1, rs2
                return enc_i("SYSTEM", 0, 0, SYS["SFENCE.VMA"])
            raise Untranslatable(f"system imm12={imm12:#x} {w:#010x}")
        if f3 in (1, 2, 3, 5, 6, 7):    # CSR ops; csr number in imm12
            csr = w >> 20
            name = {1: "CSRRW", 2: "CSRRS", 3: "CSRRC",
                    5: "CSRRWI", 6: "CSRRSI", 7: "CSRRCI"}[f3]
            # F64: CSR number in imm15, rs1 (or imm5 in rs1 field).
            return enc_i(name, rd, rs1, csr)
        raise Untranslatable(f"system f3={f3} {w:#010x}")
    if opcode == 0x2F:    # AMO / LR / SC
        if f3 not in (2, 3):
            raise Untranslatable(f"amo width f3={f3} {w:#010x}")
        size = f3    # F64 size code is log2(bytes): .W=2, .D=3. Same.
        aq = (w >> 26) & 1
        rl = (w >> 25) & 1
        funct5 = w >> 27
        funct = (size << 7) | (aq << 6) | (rl << 5)
        if funct5 == 0b00010:      # LR
            if rs2 != 0:
                raise Untranslatable(f"lr rs2 {w:#010x}")
            return enc_r("LR", rd, rs1, 0, funct)
        if funct5 == 0b00011:      # SC
            return enc_r("SC", rd, rs1, rs2, funct)
        amo = {0b00000: "ADD", 0b00001: "SWAP", 0b00100: "XOR",
               0b01000: "OR", 0b01100: "AND", 0b10000: "MIN",
               0b10100: "MAX", 0b11000: "MINU", 0b11100: "MAXU"}.get(funct5)
        if amo is None:
            raise Untranslatable(f"amo funct5={funct5:#x} {w:#010x}")
        return enc_r("AMO", rd, rs1, rs2, funct | FUNCT_AMO[amo])
    raise Untranslatable(f"opcode {opcode:#x} word {w:#010x}")


def elf_exec_ranges(data):
    """Return (base_vaddr, [(vaddr, size), ...] exec sections, entry)."""
    if data[:4] != b"\x7fELF" or data[4] != 2 or data[5] != 1:
        raise SystemExit("not a 64-bit little-endian ELF")
    (entry, phoff, shoff, _flags, _ehsize, phentsize, phnum,
     shentsize, shnum, _shstrndx) = struct.unpack_from("<QQQIHHHHHH", data, 24)
    loads = []
    for i in range(phnum):
        p_type, _p_flags, p_offset, p_vaddr, _p_paddr, p_filesz, _p_memsz, _a = \
            struct.unpack_from("<IIQQQQQQ", data, phoff + i * phentsize)
        if p_type == 1 and p_filesz:
            loads.append((p_vaddr, p_offset, p_filesz))
    if not loads:
        raise SystemExit("no PT_LOAD segments")
    base = min(v for v, _o, _s in loads)
    execs = []
    for i in range(shnum):
        (_name, sh_type, sh_flags, sh_addr, _sh_offset, sh_size) = \
            struct.unpack_from("<IIQQQQ", data, shoff + i * shentsize)
        # SHT_PROGBITS=1, SHF_EXECINSTR=0x4
        if sh_type == 1 and (sh_flags & 0x4) and sh_size:
            execs.append((sh_addr, sh_size))
    if not execs:
        raise SystemExit("no executable sections")
    return base, loads, execs, entry


def main(argv):
    if len(argv) != 3:
        print("usage: rv2f64.py in.elf out.bin", file=sys.stderr)
        return 2
    data = open(argv[1], "rb").read()
    base, loads, execs, entry = elf_exec_ranges(data)
    # Flat image: lowest PT_LOAD vaddr is offset 0 (matches the
    # emulator's --image FILE --load BASE contract).
    top = max(v + s for v, _o, s in loads)
    img = bytearray(top - base)
    for vaddr, offset, filesz in loads:
        img[vaddr - base:vaddr - base + filesz] = data[offset:offset + filesz]
    n = 0
    for addr, size in execs:
        if size % 4:
            raise SystemExit(f"exec section at {addr:#x} size {size} not multiple of 4")
        for off in range(addr - base, addr - base + size, 4):
            (w,) = struct.unpack_from("<I", img, off)
            try:
                t = translate(w)
            except Untranslatable as e:
                raise SystemExit(f"rv2f64: at {base + off:#x}: {e}")
            struct.pack_into("<I", img, off, t)
            n += 1
    open(argv[2], "wb").write(img)
    print(f"rv2f64: {n} instructions translated, image {len(img)} bytes, "
          f"base {base:#x}, entry {entry:#x}, "
          f"exec sections {[hex(a) + '+' + str(s) for a, s in execs]}")
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv))
