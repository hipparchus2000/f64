#!/usr/bin/env python3
"""Unit tests for tools/rv2f64.py: hand-encoded RV64 words in,
expected F64 words out (encodings from docs/F64-ISA.md /
golden/f64_model.py).  Run: python3 test/test_rv2f64.py"""
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))
from rv2f64 import translate, Untranslatable  # noqa: E402

# (rv word, expected f64 word, description)
CASES = [
    # addi a0, a0, 1  ->  ADDI op=0x01 rd=10 rs1=10 imm=1
    (0x00150513, (0x01 << 25) | (10 << 20) | (10 << 15) | 1, "addi"),
    # addi sp, sp, -256
    (0xF0010113, (0x01 << 25) | (2 << 20) | (2 << 15) | ((-256) & 0x7FFF), "addi neg"),
    # lui a0, 0x10000
    (0x10000537, (0x0A << 25) | (10 << 20) | 0x10000, "lui"),
    # auipc ra, 0
    (0x00000097, (0x0B << 25) | (1 << 20), "auipc"),
    # jal ra, +8
    (0x008000EF, (0x2E << 25) | (1 << 20) | 2, "jal +8"),
    # jal zero, -4
    (0xFFDFF06F, (0x2E << 25) | ((-1) & 0xFFFFF), "jal -4"),
    # jalr zero, 0(ra)  (ret)
    (0x00008067, (0x2F << 25) | (1 << 15), "ret"),
    # beq a0, a1, +16
    (0x00B50863, (0x28 << 25) | (10 << 15) | (11 << 10) | 4, "beq +16"),
    # bne a0, zero, -8
    (0xFE051CE3, (0x29 << 25) | ((((-2) & 0x7FFF) >> 10) << 20)
     | (10 << 15) | (((-2) & 0x7FFF) & 0x3FF), "bne -8"),
    # ld a0, 8(sp)
    (0x00813503, (0x1B << 25) | (10 << 20) | (2 << 15) | 8, "ld"),
    # sd ra, 0(sp)
    (0x00113023, (0x23 << 25) | (1 << 20) | (2 << 15), "sd"),
    # lbu a0, 0(a1)
    (0x0005C503, (0x1C << 25) | (10 << 20) | (11 << 15), "lbu"),
    # sb a0, 0(a1)
    (0x00A58023, (0x20 << 25) | (10 << 20) | (11 << 15), "sb"),
    # add a0, a1, a2
    (0x00C58533, (0x00 << 25) | (10 << 20) | (11 << 15) | (12 << 10) | 0, "add"),
    # sub a0, a1, a2
    (0x40C58533, (0x00 << 25) | (10 << 20) | (11 << 15) | (12 << 10) | 1, "sub"),
    # mul a0, a1, a2
    (0x02C58533, (0x00 << 25) | (10 << 20) | (11 << 15) | (12 << 10) | 10, "mul"),
    # divw a0, a1, a2
    (0x02C5C53B, (0x00 << 25) | (10 << 20) | (11 << 15) | (12 << 10) | 34, "divw"),
    # slli a0, a1, 3
    (0x00359513, (0x07 << 25) | (10 << 20) | (11 << 15) | 3, "slli"),
    # srai a0, a1, 3
    (0x4035D513, (0x09 << 25) | (10 << 20) | (11 << 15) | 3, "srai"),
    # andi a0, a1, -1
    (0xFFF5F513, (0x02 << 25) | (10 << 20) | (11 << 15) | 0x7FFF, "andi -1"),
    # csrrw sp, sscratch, sp
    (0x14011173, (0x41 << 25) | (2 << 20) | (2 << 15) | 0x140, "csrrw sscratch"),
    # csrrci zero, sstatus, 1
    (0x1000F073, (0x46 << 25) | (1 << 15) | 0x100, "csrrci sstatus,1"),
    # csrrsi zero, sstatus, 1
    (0x1000E073, (0x45 << 25) | (1 << 15) | 0x100, "csrrsi sstatus,1"),
    # ecall / ebreak / sret->ERET / wfi
    (0x00000073, (0x40 << 25) | 0, "ecall"),
    (0x00100073, (0x40 << 25) | 1, "ebreak"),
    (0x10200073, (0x40 << 25) | 3, "sret->eret"),
    (0x10500073, (0x40 << 25) | 2, "wfi"),
    # fence / fence.i
    (0x0FF0000F, (0x40 << 25) | 4, "fence"),
    (0x0000100F, (0x40 << 25) | 5, "fence.i"),
    # lr.d a0, (a1)
    (0x1005B52F, (0x48 << 25) | (10 << 20) | (11 << 15) | (3 << 7), "lr.d"),
    # sc.d a0, a2, (a1)
    (0x18C5B52F, (0x49 << 25) | (10 << 20) | (11 << 15) | (12 << 10) | (3 << 7), "sc.d"),
    # amoadd.w a0, a2, (a1)
    (0x00C5A52F, (0x4A << 25) | (10 << 20) | (11 << 15) | (12 << 10)
     | (2 << 7) | 0, "amoadd.w"),
    # amoswap.d.aqrl a0, a2, (a1)
    (0x0EC5B52F, (0x4A << 25) | (10 << 20) | (11 << 15) | (12 << 10)
     | (3 << 7) | (1 << 6) | (1 << 5) | 1, "amoswap.d.aqrl"),
]

BAD = [
    (0x0001, "compressed parcel"),
    (0x00000000, "all zero"),
    (0x02000053, "fp load (not in subset)"),       # fld-ish opcode 0x07
    (0x30200073, "mret (no M mode on F64)"),
]


def main():
    failures = 0
    for rv, expected, desc in CASES:
        got = translate(rv)
        if got != expected:
            print(f"FAIL {desc}: rv {rv:#010x} -> {got:#010x}, want {expected:#010x}")
            failures += 1
    for rv, desc in BAD:
        try:
            got = translate(rv)
            print(f"FAIL {desc}: rv {rv:#010x} translated to {got:#010x}, want error")
            failures += 1
        except Untranslatable:
            pass
    print(f"{len(CASES) + len(BAD) - failures}/{len(CASES) + len(BAD)} translator tests passed")
    return 1 if failures else 0


if __name__ == "__main__":
    sys.exit(main())
