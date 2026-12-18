#!/usr/bin/env python3
"""f00/64 ("f64") golden ISA model -- executable specification, Stage 1.

This is the reference the VHDL will be diffed against (commit trace:
PC, rd, value).  It implements the Stage 1 subset defined in
../docs/F64-ISA.md and ../docs/DECISIONS.md:

  IMPLEMENTED   ALU register/immediate (incl. mul/div, rotates, clz/ctz/
                popcnt, min/max, byte-reverse, 32-bit "W" ops), three-source
                ADDC/SUBB/MADD, LUI/AUIPC/LI20, loads/stores (byte..
                doubleword, sign/zero extend), conditional branches,
                JAL/JALR, ECALL/EBREAK/ERET, S/U modes, opt-in trap and
                interrupt dispatch to stvec, PMP (8 regions, TOR/NAPOT),
                timer/software/external interrupts, CSR file (incl.
                stimecmp, pmpcfg0/pmpaddr0-7, sarch=0), UART MMIO at
                0x10000000, precise traps for illegal instruction /
                misaligned access / access fault / PMP fault.
  STUBBED       FP scalar, 128-bit SIMD, atomics, crypto extension and
                paging/MMU/TLB: *specified* in F64-ISA.md (Stage 4+/later)
                but raise IllegalInstruction here.  Do not read stub
                behaviour as architectural intent beyond "traps for now".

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
    # FP scalar -- specified, STUB in this model
    "FLW": 0x30, "FLD": 0x31, "FSW": 0x32, "FSD": 0x33,
    "FP_R": 0x34, "FP_R3": 0x35, "FP_MV": 0x36,
    # 0x37 reserved
    # SIMD 128-bit -- specified, STUB in this model
    "VLD": 0x38, "VST": 0x39, "V_R": 0x3A, "V_R2": 0x3B,
    "V_BCAST": 0x3C, "V_I": 0x3D,
    # 0x3E, 0x3F reserved
    "SYSTEM": 0x40,
    "CSRRW": 0x41, "CSRRS": 0x42, "CSRRC": 0x43,
    "CSRRWI": 0x44, "CSRRSI": 0x45, "CSRRCI": 0x46,
    "CACHE": 0x47,
    # Atomics -- specified, STUB in this model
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

# Stage 1 boot / MMIO map (docs/DECISIONS.md #10): reset PC 0, RAM at 0,
# UART data (TX write / RX read) and status.  Board/DDR map is deferred.
UART_BASE = 0x10000000
UART_DATA = 0x10000000    # store: TX byte (low byte); load: RX byte, consumed
UART_STATUS = 0x10000008  # load: bit0 RX-ready, bit1 TX-ready (always 1)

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
    "hartid": 0xF14,
    # Feature discovery: Stage 1 has no FP/SIMD/atomics/crypto and VLEN=0,
    # so the read-only value is 0.
    "sarch": 0xF15,
}
CSR_BY_NUM = {v: k for k, v in CSR.items()}
CSR_READ_ONLY = {"cycle", "time", "instret", "hartid", "sarch"}
# CSRs readable/writable from U mode; every other CSR traps illegal in U.
CSR_U_ACCESSIBLE = {"fcsr", "cycle", "time", "instret", "hartid", "sarch"}


def _sext(value, bits):
    value &= (1 << bits) - 1
    return value - (1 << bits) if value >> (bits - 1) else value


def _s64(v):
    return _sext(v, 64)


def _s32(v):
    return _sext(v, 32)


# --------------------------------------------------------------------------
# Encoders (used by the assembler and by this file's self-tests)
# --------------------------------------------------------------------------

def enc_r(op_name, rd, rs1, rs2, funct):
    return ((OP[op_name] << 25) | (rd << 20) | (rs1 << 15)
            | (rs2 << 10) | (funct & 0x3FF))


def enc_alu_r(mnemonic, rd, rs1, rs2=0):
    return enc_r("ALU_R", rd, rs1, rs2, FUNCT_ALU[mnemonic])


def enc_r3(mnemonic, rd, rs1, rs2, rs3):
    return ((OP["ALU_R3"] << 25) | (rd << 20) | (rs1 << 15)
            | (rs2 << 10) | (rs3 << 5) | FUNCT_R3[mnemonic])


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


class F64:
    """Golden model, Stage 1.  Flat RAM at 0 plus UART MMIO; S/U modes,
    PMP, opt-in trap/interrupt dispatch.  No paging (later stage)."""

    def __init__(self, mem_size=16 * 1024 * 1024, pc=0,
                 dispatch_traps=False, uart_in=b""):
        self.mem = bytearray(mem_size)
        self.mem_size = mem_size
        self.regs = [0] * 32          # r0 hardwired zero
        self.pc = pc
        self.mode = "S"               # reset enters S, PC 0 (DECISIONS #10)
        self.dispatch_traps = dispatch_traps
        self.csrs = {name: 0 for name in CSR}
        # Reset stimecmp to "never" so no spurious timer interrupt fires
        # before software arms it (time starts at 0).
        self.csrs["stimecmp"] = MASK64
        self.instret = 0
        self.trace = []               # (pc, rd, value) commit trace
        # UART: transmitted bytes are captured; received bytes are a queue.
        # uart_in may be assigned bytes/list/bytearray at any time; loads
        # consume from the front.
        self.uart_out = bytearray()
        self.uart_in = bytearray(uart_in)
        # Externally injected pending interrupts: a set of names
        # ("SS"/"software", "ST"/"timer", "SE"/"external") and/or bit
        # numbers (1/5/9).  The timer also pends when time >= stimecmp.
        self.pending_interrupts = set()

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

    def _pmp_check(self, addr, size, kind, epc):
        """First matching region decides.  U mode is always checked;
        in S mode an unlocked matching region allows the access and
        only a locked region can deny it.  No match: U faults, S is ok.
        Every byte of the access is checked (boundaries included)."""
        perm_bit = {"fetch": 2, "load": 0, "store": 1}[kind]  # X, R, W
        cause = {"fetch": CAUSE["FETCH_ACCESS"],
                 "load": CAUSE["LOAD_ACCESS"],
                 "store": CAUSE["STORE_ACCESS"]}[kind]
        for a in range(addr, addr + size):
            i = self._pmp_region(a)
            if i is None:
                if self.mode == "U":
                    raise Trap(cause, epc, addr)
                continue
            byte = (self.csrs["pmpcfg0"] >> (8 * i)) & 0xFF
            if self.mode == "S" and not (byte & 0x80):
                continue                    # unlocked: S always allowed
            if not (byte >> perm_bit) & 1:
                raise Trap(cause, epc, addr)

    # -- memory ------------------------------------------------------------
    def load_program(self, words, base=0):
        for i, w in enumerate(words):
            self.mem[base + 4 * i: base + 4 * i + 4] = (w & 0xFFFFFFFF).to_bytes(4, "little")
        self.pc = base

    def _check(self, addr, size, kind, epc):
        if addr % size:
            cause = {"load": CAUSE["MISALIGNED_LOAD"],
                     "store": CAUSE["MISALIGNED_STORE"],
                     "fetch": CAUSE["MISALIGNED_FETCH"]}[kind]
            raise Trap(cause, epc, addr)
        self._pmp_check(addr, size, kind, epc)
        if kind in ("load", "store") and addr in (UART_DATA, UART_STATUS):
            if kind == "store" and addr == UART_STATUS:
                raise Trap(CAUSE["STORE_ACCESS"], epc, addr)  # read-only
            return
        if addr < 0 or addr + size > self.mem_size:
            # Includes every other MMIO address (only the two UART
            # registers exist in Stage 1) and fetch from MMIO.
            cause = {"load": CAUSE["LOAD_ACCESS"],
                     "store": CAUSE["STORE_ACCESS"],
                     "fetch": CAUSE["FETCH_ACCESS"]}[kind]
            raise Trap(cause, epc, addr)

    def read_mem(self, addr, size, epc=0):
        self._check(addr, size, "load", epc)
        if addr == UART_DATA:
            return self._uart_rx_pop()      # 0 if none; consumes if present
        if addr == UART_STATUS:
            return self._uart_status()
        return int.from_bytes(self.mem[addr:addr + size], "little")

    def write_mem(self, addr, size, value, epc=0):
        self._check(addr, size, "store", epc)
        if addr == UART_DATA:
            self.uart_out.append(value & 0xFF)
            return
        self.mem[addr:addr + size] = (value & ((1 << (8 * size)) - 1)).to_bytes(size, "little")

    def _wr(self, rd, value, pc):
        value &= MASK64
        if rd != 0:
            self.regs[rd] = value
        self.trace.append((pc, rd, value if rd else 0))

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
        return bits

    def _sip_read(self):
        # Stored sip holds only the software-writable SS bit; hardware
        # pending (timer/external/injected) is ORed in on read.
        return (self.csrs["sip"] & (1 << IRQ["SS"])) | self._hw_pending_bits()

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
        self._check(pc, 4, "fetch", pc)
        word = int.from_bytes(self.mem[pc:pc + 4], "little")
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
                self._pmp_check(a, 1, "store", pc)
        else:
            # STUB: FP_R/FP_R3/FP_MV/FLW/FLD/FSW/FSD, VLD/VST/V_R/V_R2/
            # V_BCAST/V_I, LR/SC/AMO, XCRYPTO and all reserved opcodes
            # trap illegal until their stages land (F64-ISA.md).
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
            return self.csrs["sepc"] & MASK64
        if funct15 == SYS_FUNCT["WFI"]:
            if self.mode == "U":
                raise Trap(CAUSE["ILLEGAL"], pc, word)
            return pc + 4  # model: no idle state; interrupt checks at step()
        if funct15 in (SYS_FUNCT["FENCE"], SYS_FUNCT["FENCE_I"],
                       SYS_FUNCT["SFENCE_VMA"]):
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
                "FP_R is a stub -> illegal for now")
    expect_trap([enc_r("V_R", 1, 2, 3, 0)], CAUSE["ILLEGAL"],
                "V_R is a stub -> illegal for now")
    expect_trap([enc_r("AMO", 1, 2, 3, 0)], CAUSE["ILLEGAL"],
                "AMO is a stub -> illegal for now")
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
    check(cpu.csrs["sepc"] == 0, "interrupt sepc = next pc")
    # sip software write: only SS sticks.
    cpu = _run_words([
        enc_u("LI20", 1, IRQ_MASK),
        enc_i("CSRRW", 0, 1, CSR["sip"]),
        enc_i("CSRRS", 10, 0, CSR["sip"]),
    ])
    check(cpu.regs[10] == (1 << IRQ["SS"]), "sip writable bit is SS only")

    # New CSRs: sarch=0 read-only, U-mode CSR rules, CFREEZE.
    cpu = _run_words([enc_i("CSRRS", 10, 0, CSR["sarch"]),
                      enc_i("CSRRS", 11, 0, CSR["hartid"])])
    check(cpu.regs[10] == 0, "sarch=0 (no FP/SIMD/atomics/crypto, VLEN 0)")
    check(cpu.regs[11] == 0, "hartid=0")
    expect_trap([enc_i("CSRRW", 1, 2, CSR["sarch"])],
                CAUSE["ILLEGAL"], "sarch is read-only")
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

    print(f"PASS {n} checks (f64_model self-test)")
    return n


if __name__ == "__main__":
    self_test()
