#!/usr/bin/env python3
"""Trace-diff the Rust emulator against the Python golden model.

The golden model is the reference (DECISIONS #23/#30): same program,
same inputs, and the full commit trace (pc, rd, value), UART output
and final architectural state must match exactly.

Cases:
  * every directed program in rtl/tests/*.hex (with its .input.hex
    UART input), 256 KiB RAM, trap dispatch on;
  * randomised programs (fixed seeds) mixing integer, FP, SIMD,
    atomics, CSR and deterministic SoC MMIO;
  * boot-ROM SD boot of a small payload (F64IMG1).

Usage: python3 emulator/trace_diff.py [--random N] [--directed-only]
       [--max-steps N] [--emu PATH]
Exits non-zero on the first mismatch, printing the first differing
trace entry / state line.
"""
import argparse
import os
import random
import struct
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
from f64_model import (  # noqa: E402
    BOOTROM_BASE, CSR, F64, SYS_FUNCT, Trap, enc_amo, enc_atomic,
    enc_b, enc_fp_mv, enc_fp_r, enc_fp_r3, enc_i, enc_r, enc_r3,
    enc_s, enc_u, enc_v, enc_vbcast, enc_vi, enc_vld, enc_vst, enc_k,
    fnv1a32, make_sd_image,
)

CSR_ORDER = (["fcsr", "sstatus", "sie", "stvec", "sscratch", "sepc",
              "scause", "stval", "sip", "stimecmp", "ptbr", "pmpcfg0"]
             + [f"pmpaddr{i}" for i in range(8)]
             + ["cycle", "time", "instret", "hartid", "sarch"])
EBREAK = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])


def py_state(cpu, result, trap):
    lines = [f"result {result}"]
    if trap is not None:
        lines.append(f"trap {trap.cause} {trap.epc:x} {trap.tval:x}")
    lines.append(f"pc {cpu.pc:x} instret {cpu.instret} traps {cpu.trap_count} "
                 f"mode {cpu.mode} mtime {cpu.mtime}")
    lines += [f"r{i} {v:x}" for i, v in enumerate(cpu.regs)]
    lines += [f"v{i} {v:x}" for i, v in enumerate(cpu.vregs)]
    lines += [f"k{i} {v:x}" for i, v in enumerate(cpu.kregs)]
    lines += [f"csr{i} {cpu.csrs[name]:x}" for i, name in enumerate(CSR_ORDER)]
    lines.append(f"uart {bytes(cpu.uart_out).hex()}")
    n = min(cpu.mem_size, 1024 * 1024)
    lines.append(f"mem1m {fnv1a32(bytes(cpu.mem[:n])):x}")
    lines.append(f"disp {cpu.disp_ctrl} {cpu.disp_fb_base:x} {cpu.disp_width:x} "
                 f"{cpu.disp_height:x} {cpu.disp_stride} {cpu.disp_format} "
                 f"{cpu.disp_frame_count} {cpu.disp_frame_hash}")
    for a in cpu.accel:
        lines.append(f"accel {a['ctrl']} {int(a['done'])} "
                     f"{int(a['error'])} {a['err']} {a['ring_base']:x} "
                     f"{a['ring_size']} {a['ring_head']} "
                     f"{a['ring_tail']} {a['completed']} {a['errors']}")
    return lines


def py_trace(cpu):
    return [f"{pc:x} {rd} {v:x}" for pc, rd, v in cpu.trace]


def run_case(name, emu, tmp, *, words=None, uart_in=b"", mem=256 * 1024,
             max_steps=60_000, sd_card=None, pc=None):
    """Run one case on both models; return (ok, detail, commits)."""
    cpu = F64(mem_size=mem, dispatch_traps=True, uart_in=uart_in,
              sd_card=sd_card,
              sd_blocks=(len(sd_card) // 512) if sd_card else 1024)
    args = [emu, "--mem", str(mem), "--max-steps", str(max_steps),
            "--trace", os.path.join(tmp, "trace.txt"),
            "--state", os.path.join(tmp, "state.txt"), "--quiet"]
    if words is not None:
        cpu.load_program(words, base=0)
        blob = b"".join(struct.pack("<I", w) for w in words)
        img = os.path.join(tmp, "prog.bin")
        open(img, "wb").write(blob)
        args += ["--image", img, "--load", "0"]
    if sd_card is not None:
        sdf = os.path.join(tmp, "card.img")
        open(sdf, "wb").write(sd_card)
        args += ["--sd", sdf]
    if pc is not None:
        cpu.pc = pc
        args += ["--pc", str(pc)]
    if uart_in:
        uf = os.path.join(tmp, "uart.bin")
        open(uf, "wb").write(uart_in)
        args += ["--uart-in-file", uf]

    result, trap = None, None
    try:
        result = cpu.run(max_steps=max_steps)
    except Trap as t:
        result, trap = "trap", t

    r = subprocess.run(args, capture_output=True, text=True, timeout=120)
    if not os.path.exists(os.path.join(tmp, "state.txt")):
        return False, f"{name}: emulator produced no state: {r.stderr}", 0
    rust_trace = open(os.path.join(tmp, "trace.txt")).read().splitlines()
    rust_state = open(os.path.join(tmp, "state.txt")).read().splitlines()
    want_trace, want_state = py_trace(cpu), py_state(cpu, result, trap)
    if rust_trace != want_trace:
        for i, (a, b) in enumerate(zip(want_trace, rust_trace)):
            if a != b:
                return False, (f"{name}: trace[{i}] python={a} rust={b} "
                               f"(lens {len(want_trace)}/{len(rust_trace)})"), 0
        return False, (f"{name}: trace length python={len(want_trace)} "
                       f"rust={len(rust_trace)}"), 0
    if rust_state != want_state:
        for a, b in zip(want_state, rust_state):
            if a != b:
                return False, f"{name}: state python={a!r} rust={b!r}", 0
        return False, f"{name}: state length differs", 0
    return True, "", len(want_trace)


def directed_cases():
    tests = os.path.join(ROOT, "rtl", "tests")
    for fn in sorted(os.listdir(tests)):
        if fn.endswith(".hex") and not fn.endswith(".input.hex"):
            words = [int(l, 16) for l in open(os.path.join(tests, fn))
                     if l.strip()]
            inp = os.path.join(tests, fn[:-4] + ".input.hex")
            uart = bytes(int(l, 16) for l in open(inp) if l.strip()) \
                if os.path.exists(inp) else b""
            yield fn[:-4], words, uart


def random_program(rng):
    """Deterministic, trap-free mix. r30 = scratch 0x8000, r31 = SoC
    base 0x10000000; FS+VS enabled; FP constants seeded in scratch."""
    w = []
    w.append(enc_u("LI20", 30, 0x8000))
    w.append(enc_i("ADDI", 31, 0, 1))
    w.append(enc_i("SLLI", 31, 31, 28))
    # sstatus = FS|VS = 0x1E0 (fits imm15)
    w.append(enc_i("ADDI", 1, 0, 0x1E0))
    w.append(enc_i("CSRRW", 0, 1, CSR["sstatus"]))
    # seed scratch with interesting bit patterns
    consts = [0x3FF0000000000000, 0xBFF0000000000000, 0x400921FB54442D18,
              0x7FF0000000000000, 0x0000000000000001, 0x3F8000003F800000,
              0xDEADBEEFCAFEBABE, 0x0123456789ABCDEF]
    for i, c in enumerate(consts):
        # build constant via SLLI/ORI chunks of 11 bits
        w.append(enc_i("ADDI", 2, 0, (c >> 55) & 0x1FF))
        for sh in range(44, -1, -11):
            w.append(enc_i("SLLI", 2, 2, 11))
            w.append(enc_i("ORI", 2, 2, (c >> sh) & 0x7FF))
        w.append(enc_s("SD", 2, 30, 8 * i))
    for v in range(8):
        w.append(enc_vld(v, 30, 0))
        w.append(enc_vld(8 + v, 30, 16))
    alu = ["ADD", "SUB", "AND", "OR", "XOR", "SLL", "SRL", "SRA", "SLT",
           "SLTU", "MUL", "MULH", "MULHSU", "MULHU", "DIV", "DIVU",
           "REM", "REMU", "ROL", "ROR", "MIN", "MAX", "MINU", "MAXU",
           "ADDW", "SUBW", "SLLW", "SRLW", "SRAW", "MULW", "DIVW",
           "DIVUW", "REMW", "REMUW"]
    unary = ["CLZ", "CTZ", "POPCNT", "REV8", "SEXT_B", "SEXT_H", "SEXT_W"]
    fp_r = ["FADD", "FSUB", "FMUL", "FDIV", "FMIN", "FMAX", "FEQ",
            "FLT", "FLE", "FSGNJ", "FSGNJN", "FSGNJX"]
    fp_mv = ["FCVT.S.D", "FCVT.D.S", "FCVT.W.S", "FCVT.WU.S", "FCVT.L.S",
             "FCVT.LU.S", "FCVT.W.D", "FCVT.WU.D", "FCVT.L.D",
             "FCVT.LU.D", "FCVT.S.W", "FCVT.S.WU", "FCVT.S.L",
             "FCVT.S.LU", "FCVT.D.W", "FCVT.D.WU", "FCVT.D.L",
             "FCVT.D.LU", "FMV.X.W", "FMV.W.X", "FMV.X.D", "FMV.D.X",
             "FCLASS.S", "FCLASS.D"]
    v_r = ["VADD", "VSUB", "VMUL", "VMIN", "VMAX", "VAND", "VOR",
           "VXOR", "VSLL", "VSRL", "VSRA", "VCMP_EQ", "VCMP_LT"]
    v_r2 = ["VADD_SAT", "VSUB_SAT", "VMUL_WIDE", "VQMOVN", "VDOT_U8S8",
            "VABS", "VNOT", "VINTERLEAVE", "VDEINTERLEAVE"]
    widths = ["I8", "I16", "I32", "I64", "F32", "F64"]
    # deterministic SoC registers: (offset from SoC base, is_store_ok)
    soc_rw = [0x2000, 0x2008, 0x2018, 0x3008, 0x3010, 0x4000, 0x4008,
              0x5010, 0x5018, 0x5028, 0x6018, 0x6118, 0x8010, 0x8018,
              0x8020, 0x8028, 0x8030, 0x8038, 0x9010, 0x9028, 0xB010,
              0xB040, 0xC008, 0xC010, 0xC028, 0xC088, 0xC090, 0xC0A0,
              0xD008, 0xD010, 0xD048, 0xD088, 0xD090, 0xD0A0]
    soc_ro = [0x0008, 0x1008, 0x2010, 0x2020, 0x3100, 0x5008, 0x5020,
              0x6008, 0x6010, 0x6108, 0x6110, 0x7000, 0x7008, 0x7010,
              0x8008, 0x8040, 0x8048, 0x8050, 0x9008, 0x9038, 0x9048,
              0x9050, 0xB008, 0xB038, 0xB048, 0xC000, 0xC080, 0xC098,
              0xC0A8, 0xD000, 0xD080, 0xD0B0]
    R = lambda: rng.randrange(1, 28)          # noqa: E731
    V = lambda: rng.randrange(0, 24)          # noqa: E731
    for _ in range(300):
        k = rng.randrange(14)
        if k == 0:
            from f64_model import enc_alu_r
            w.append(enc_alu_r(rng.choice(alu), R(), R(), R()))
        elif k == 1:
            from f64_model import enc_alu_r
            w.append(enc_alu_r(rng.choice(unary), R(), R(), 0))
        elif k == 2:
            op = rng.choice(["ADDI", "ANDI", "ORI", "XORI", "SLTI",
                             "SLTIU", "ADDIW"])
            w.append(enc_i(op, R(), R(), rng.randrange(-4096, 4096)))
            op = rng.choice(["SLLI", "SRLI", "SRAI", "SLLIW", "SRLIW",
                             "SRAIW"])
            w.append(enc_i(op, R(), R(), rng.randrange(64)))
            w.append(enc_u(rng.choice(["LUI", "AUIPC", "LI20"]), R(),
                           rng.randrange(1 << 20)))
        elif k == 3:
            w.append(enc_r3(rng.choice(["ADDC", "SUBB", "MADD"]),
                            R(), R(), R(), R()))
        elif k == 4:
            off = 8 * rng.randrange(16)
            w.append(enc_s(rng.choice(["SB", "SH", "SW", "SD"]),
                           R(), 30, off))
            w.append(enc_i(rng.choice(["LB", "LH", "LW", "LD", "LBU",
                                       "LHU", "LWU"]), R(), 30, off))
        elif k == 5:
            # forward branch over one instruction
            w.append(enc_b(rng.choice(["BEQ", "BNE", "BLT", "BGE",
                                       "BLTU", "BGEU"]), R(), R(), 8))
            w.append(enc_i("ADDI", R(), 0, rng.randrange(-100, 100)))
        elif k == 6:
            fmt = rng.choice(["S", "D"])
            rm = rng.choice(["RNE", "RTZ", "RDN", "RUP", "RMM", "DYN"])
            w.append(enc_fp_r(rng.choice(fp_r), V(), V(), V(),
                              fmt=fmt, rm=rm))
            w.append(enc_fp_r("FSQRT", V(), V(), 0, fmt=fmt, rm=rm))
            w.append(enc_fp_r3(rng.choice(
                ["FMADD", "FMSUB", "FNMADD", "FNMSUB"]), V(), V(), V(),
                V(), fmt=fmt))
            w.append(enc_fp_mv(rng.choice(fp_mv), R(), V(), rm=rm)
                     if rng.random() < 0.5 else
                     enc_fp_mv(rng.choice(fp_mv), V(), R(), rm=rm))
        elif k == 7:
            width = rng.choice(widths)
            name = rng.choice(v_r)
            if name in ("VCMP_EQ", "VCMP_LT"):
                w.append(enc_v("V_R", name, rng.randrange(1, 8), V(), V(),
                               width=width, mask=rng.randrange(8)))
            elif width in ("F32", "F64") and name in ("VSLL", "VSRL",
                                                      "VSRA"):
                w.append(enc_v("V_R", "VADD", V(), V(), V(), width=width,
                               mask=rng.randrange(8)))
            else:
                w.append(enc_v("V_R", name, V(), V(), V(), width=width,
                               mask=rng.randrange(8)))
            if rng.random() < 0.4:
                w.append(enc_v("V_R", "VFMA", V(), V(), V(),
                               width=rng.choice(["F32", "F64"]),
                               mask=rng.randrange(8)))
            if rng.random() < 0.3:
                w.append(enc_v("V_R", "VSHUFFLE", V(), V(), V(),
                               width="I8", mask=rng.randrange(8)))
                w.append(enc_v("V_R", "VDOT", V(), V(), V(), width="I32",
                               mask=rng.randrange(8)))
        elif k == 8:
            name = rng.choice(v_r2)
            width = rng.choice(widths)
            if name in ("VADD_SAT", "VSUB_SAT") and width in ("F32", "F64"):
                width = "I32"
            if name == "VMUL_WIDE":
                width = rng.choice(["I8", "I16"])
            if name == "VQMOVN":
                width = "I8"
            if name == "VDOT_U8S8":
                width = "I32"
            rs2 = 0 if name in ("VABS", "VNOT", "VDEINTERLEAVE") else V()
            w.append(enc_v("V_R2", name, V(), V(), rs2, width=width,
                           mask=rng.randrange(8)))
        elif k == 9:
            w.append(enc_vbcast(V(), R(), kind="GPR",
                                width=rng.choice(widths),
                                mask=rng.randrange(8)))
            w.append(enc_vbcast(V(), V(), kind="FP",
                                width=rng.choice(widths),
                                mask=rng.randrange(8)))
            w.append(enc_vbcast(V(), V(), kind="ELEM",
                                width=rng.choice(widths),
                                mask=rng.randrange(8),
                                index=rng.randrange(16)))
            w.append(enc_vi("VSPLAT", V(), 0, rng.randrange(32),
                            width=rng.choice(widths[:4]),
                            mask=rng.randrange(8)))
            w.append(enc_vi(rng.choice(["VSLL_I", "VSRL_I", "VSRA_I"]),
                            V(), V(), rng.randrange(32),
                            width=rng.choice(widths[:4]),
                            mask=rng.randrange(8)))
            w.append(enc_vld(V(), 30, rng.choice([0, 16, 32, 48]),
                            mask=rng.randrange(8)))
            w.append(enc_vst(V(), 30, rng.choice([64, 80, 96, 112]),
                            mask=rng.randrange(8)))
        elif k == 10:
            w.append(enc_k(rng.choice(["KAND", "KOR", "KXOR"]),
                           rng.randrange(1, 8), rng.randrange(8),
                           rng.randrange(8)))
            w.append(enc_k("KNOT", rng.randrange(1, 8), rng.randrange(8)))
            w.append(enc_k("KMOV_K_X", rng.randrange(1, 8), R()))
            w.append(enc_k("KMOV_X_K", R(), rng.randrange(8)))
        elif k == 11:
            off = 8 * rng.randrange(8)
            w.append(enc_i("ADDI", 29, 30, off))
            w.append(enc_atomic("LR", R(), 29, 0,
                                size=rng.choice(["W", "D"])))
            w.append(enc_atomic("SC", R(), 29, R(),
                                size=rng.choice(["W", "D"])))
            w.append(enc_amo(rng.choice(
                ["ADD", "SWAP", "XOR", "AND", "OR", "MIN", "MAX",
                 "MINU", "MAXU"]), R(), 29, R(),
                size=rng.choice(["W", "D"])))
        elif k == 12:
            # CSR traffic (safe set) + fcsr rounding/FTZ flips
            w.append(enc_i("CSRRW", R(), R(), CSR["sscratch"]))
            w.append(enc_i("CSRRS", R(), 0, CSR["fcsr"]))
            w.append(enc_i("ADDI", 28, 0, rng.choice(
                [0, 0x20, 0x40, 0x60, 0x80, 0x100, 0x120])))
            w.append(enc_i("CSRRW", 0, 28, CSR["fcsr"]))
            w.append(enc_i("CSRRS", R(), 0, CSR["sstatus"]))
            w.append(enc_i("CSRRS", R(), 0, CSR["sarch"]))
        else:
            # deterministic SoC MMIO via r31 base; small values only
            # for config registers (display/audio never enabled here)
            off = rng.choice(soc_rw)
            w.append(enc_i("ADDI", 28, 0, rng.randrange(0, 64)))
            # imm15 cannot reach most offsets from r31; compute address.
            w.append(enc_u("LI20", 29, off >> 12))
            w.append(enc_i("SLLI", 29, 29, 12))
            w.append(enc_i("ORI", 29, 29, off & 0xFFF))
            w.append(enc_r("ALU_R", 29, 31, 29, 0))  # ADD
            w.append(enc_s("SD", 28, 29, 0))
            w.append(enc_i("LD", R(), 29, 0))
            off = rng.choice(soc_ro)
            w.append(enc_u("LI20", 29, off >> 12))
            w.append(enc_i("SLLI", 29, 29, 12))
            w.append(enc_i("ORI", 29, 29, off & 0xFFF))
            w.append(enc_r("ALU_R", 29, 31, 29, 0))
            w.append(enc_i("LD", R(), 29, 0))
            # UART TX one byte
            w.append(enc_i("ADDI", 28, 0, rng.randrange(32, 127)))
            w.append(enc_s("SB", 28, 31, 0))
    # read back counters/flags, then halt
    w.append(enc_i("CSRRS", 20, 0, CSR["fcsr"]))
    w.append(enc_i("CSRRS", 21, 0, CSR["sstatus"]))
    w.append(enc_i("CSRRS", 22, 0, CSR["instret"]))
    w.append(enc_i("CSRRS", 23, 0, CSR["cycle"]))
    w.append(EBREAK)
    return w


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--random", type=int, default=40)
    ap.add_argument("--directed-only", action="store_true")
    ap.add_argument("--max-steps", type=int, default=60_000)
    ap.add_argument("--emu", default=os.path.join(
        ROOT, "emulator", "target", "release", "f64-emu"))
    args = ap.parse_args()
    if not os.path.exists(args.emu):
        print(f"emulator binary not found: {args.emu}\n"
              "build: cargo build --release (in emulator/)")
        return 2
    total_commits = 0
    cases = 0
    with tempfile.TemporaryDirectory() as tmp:
        for name, words, uart in directed_cases():
            ok, detail, commits = run_case(
                f"directed/{name}", args.emu, tmp, words=words,
                uart_in=uart, max_steps=args.max_steps)
            cases += 1
            total_commits += commits
            if not ok:
                print("FAIL", detail)
                return 1
        print(f"directed: {cases} programs OK")
        if not args.directed_only:
            for seed in range(args.random):
                rng = random.Random(0xF64_0000 + seed)
                words = random_program(rng)
                ok, detail, commits = run_case(
                    f"random/seed{seed}", args.emu, tmp, words=words,
                    uart_in=b"xy", max_steps=args.max_steps)
                cases += 1
                total_commits += commits
                if not ok:
                    print("FAIL", detail)
                    return 1
            print(f"randomised: {args.random} programs OK")
            # Boot-ROM SD boot: payload prints 'B' via UART, halts.
            payload_words = [
                enc_i("ADDI", 1, 0, 1), enc_i("SLLI", 1, 1, 28),
                enc_i("ADDI", 2, 0, 0x42), enc_s("SB", 2, 1, 0),
                enc_i("ADDI", 2, 0, 0x0A), enc_s("SB", 2, 1, 0),
                EBREAK,
            ]
            payload = b"".join(struct.pack("<I", w) for w in payload_words)
            card = make_sd_image(payload, load_addr=0x1000)
            ok, detail, commits = run_case(
                "bootrom/sd-boot", args.emu, tmp, sd_card=card,
                pc=BOOTROM_BASE, max_steps=args.max_steps)
            cases += 1
            total_commits += commits
            if not ok:
                print("FAIL", detail)
                return 1
            print("bootrom SD boot: OK")
    print(f"TRACE-DIFF PASS: {cases} cases, {total_commits} commits, "
          "trace+UART+state identical")
    return 0


if __name__ == "__main__":
    sys.exit(main())
