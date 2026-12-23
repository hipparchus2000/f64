#!/usr/bin/env python3
"""Little-core tests: directed + seeded-random programs vs the
golden model (regs + commit trace + UART + RAM window), the
1 OOO + 3 little mixed quad (tools/run_quad_tb.py program,
LITTLE_MASK=14, plus all-little mask 15 and a wait-state run),
and MP/SB/LB litmus with the little core on each side
(LITTLE_MASK=1 and 2) checked against the TSO allowed sets.

    python3 tools/run_little_tb.py [--only directed|quad|litmus]

Simulation only; no LUT/Fmax/board claim.
"""
import os
import random
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from f64_asm import assemble  # noqa: E402
from f64_model import F64, Trap  # noqa: E402
import tso_litmus  # noqa: E402

RAM_BYTES = 262144


def ghdl_path():
    for cand in (os.path.expanduser(
            "~/workspace/tools/ghdl/root/usr/bin/ghdl"), "ghdl"):
        try:
            subprocess.run([cand, "--version"], capture_output=True,
                           check=True)
            return cand
        except Exception:
            pass
    raise SystemExit("ghdl not found")


def analyse(ghdl, td, files):
    for rel in files:
        r = subprocess.run([ghdl, "-a", "--std=08", f"--workdir={td}",
                            os.path.join(ROOT, rel)],
                           capture_output=True, text=True)
        if r.returncode:
            print(r.stdout, r.stderr)
            raise SystemExit(f"analyse failed: {rel}")


def elaborate(ghdl, td, top):
    r = subprocess.run([ghdl, "-e", "--std=08", f"--workdir={td}", top],
                       cwd=td, capture_output=True, text=True)
    if r.returncode:
        print(r.stdout, r.stderr)
        raise SystemExit(f"elaborate failed: {top}")


def run_ghdl(ghdl, td, top, generics, stop="20ms"):
    cmd = [ghdl, "-r", "--std=08", f"--workdir={td}", top]
    for k, v in generics.items():
        cmd.append(f"-g{k}={v}")
    cmd += [f"--stop-time={stop}", "--ieee-asserts=disable"]
    r = subprocess.run(cmd, capture_output=True, text=True, cwd=td,
                       timeout=600)
    return r.returncode, r.stdout + r.stderr


# ------------------------------------------------------------------
# Directed programs (golden-compared unless noted)
# ------------------------------------------------------------------
ALU_MEM_ATOMIC = """
start:
    li   t1, 0x8000
    li   t2, -123456789012345
    li   t3, 987654321
    mul  a0, t2, t3
    mulh a1, t2, t3
    mulhsu a2, t2, t3
    mulhu a3, t2, t3
    div  a4, t2, t3
    rem  a5, t2, t3
    divu a6, t2, t3
    remu a7, t2, t3
    div  s1, t2, zero
    rem  s2, t2, zero
    li   s3, -9223372036854775808
    li   s4, -1
    div  s5, s3, s4
    rem  s6, s3, s4
    divw s7, t2, t3
    remw s8, t2, t3
    divuw s9, t2, t3
    mulw s10, t2, t3
    addw s11, t2, t3
    rol  t4, t2, t3
    ror  t5, t2, t3
    clz  t6, t3
    ctz  t4, t2
    popcnt t5, t2
    min  t6, t2, t3
    max  t4, t2, t3
    minu t5, t2, t3
    maxu t6, t2, t3
    rev8 t4, t2
    sext.b t5, t2
    sext.h t6, t2
    sext.w t4, t2
    li   t5, 1
    addc t6, t2, t3, t5
    subb t4, t2, t3, t5
    madd t5, t2, t3, t5
    sd   a0, 0(t1)
    sw   a1, 8(t1)
    sh   a2, 12(t1)
    sb   a3, 14(t1)
    ld   a0, 0(t1)
    lw   a1, 8(t1)
    lwu  a2, 8(t1)
    lh   a3, 12(t1)
    lhu  a4, 12(t1)
    lb   a5, 14(t1)
    lbu  a6, 14(t1)
    li   t2, 0x1122334455667788
    sd   t2, 16(t1)
    addi t6, t1, 16
    cache clean, 0(t6)
    cache invalidate, 0(t6)
    ld   a7, 16(t1)
    cache flush, 0(t6)
    prefetch 0(t1)
    fence
    fence.i
    li   t2, 41
    amoadd.d s1, t2, (t1)
    amoswap.d s2, t2, (t1)
    amoxor.d s3, t2, (t1)
    amoand.d s4, t2, (t1)
    amoor.d s5, t2, (t1)
    amomin.d s6, t2, (t1)
    amomax.d s7, t2, (t1)
    amominu.d s8, t2, (t1)
    amomaxu.d s9, t2, (t1)
    amoadd.w s10, t2, (t1)
    lr.d s11, (t1)
    li   t3, 777
    sc.d t4, t3, (t1)
    sc.d t5, t3, (t1)
    lr.w t6, (t1)
    sd   t3, 0(t1)
    sc.w t4, t3, (t1)
    ld   a0, 0(t1)
    csrr a1, hartid
    li   t2, 0x5A5A
    csrw sscratch, t2
    csrr a2, sscratch
    li   t2, 0
    li   t3, 100
    li   t4, 0
loop:
    add  t4, t4, t2
    addi t2, t2, 1
    blt  t2, t3, loop
    sd   t4, 32(t1)
    call subr
    sd   a0, 40(t1)
    ebreak
subr:
    li   a0, 424242
    ret
"""

TRAP_PMP_USER = """
start:
    la   t1, handler
    csrw stvec, t1
    li   t1, 8191
    csrw pmpaddr0, t1
    li   t1, 0x1F
    csrw pmpcfg0, t1
    la   t1, user
    csrw sepc, t1
    csrr t2, sstatus
    ori  t2, t2, 4
    csrw sstatus, t2
    eret
user:
    li   a0, 111
    ecall
    li   a1, 222
    li   t1, 0x20000
    ld   a2, 0(t1)
    li   a3, 333
    ebreak
handler:
    csrr s1, scause
    csrr s2, stval
    li   t1, 8
    beq  s1, t1, ecall_case
    li   t1, 5
    beq  s1, t1, fault_case
    j    halt
ecall_case:
    csrr t1, sepc
    addi t1, t1, 4
    csrw sepc, t1
    csrr t2, sstatus
    ori  t2, t2, 4
    csrw sstatus, t2
    eret
fault_case:
    la   t1, halt
    csrw sepc, t1
    csrr t2, sstatus
    andi t2, t2, -5
    csrw sstatus, t2
    eret
halt:
    csrw stvec, zero
    ebreak
"""

PAGING = """
start:
    li   t1, 0x10000
    li   t2, 0x11000
    srli t2, t2, 2
    ori  t2, t2, 1
    sd   t2, 0(t1)
    li   t1, 0x11000
    li   t2, 0xCF
    sd   t2, 0(t1)
    li   t2, 0x12000
    srli t2, t2, 2
    ori  t2, t2, 1
    sd   t2, 16(t1)
    li   t1, 0x12000
    li   t2, 0x20000
    srli t2, t2, 2
    ori  t2, t2, 0xC7
    sd   t2, 0(t1)
    li   t1, 0x10000
    srli t1, t1, 12
    li   t2, 1
    slli t2, t2, 63
    or   t1, t1, t2
    csrw ptbr, t1
    sfence.vma
    li   t1, 0x400000
    li   t2, 0xCAFEBABE12345678
    sd   t2, 0(t1)
    ld   a0, 0(t1)
    li   t1, 0x8000
    sd   a0, 0(t1)
    csrw ptbr, zero
    sfence.vma
    li   t1, 0x20000
    ld   a1, 0(t1)
    li   t1, 0x8008
    sd   a1, 0(t1)
    ebreak
"""

UART_LOOP = """
start:
    li   s0, 0x10000000
    la   a0, msg
puts:
    lbu  t1, 0(a0)
    beqz t1, done
poll:
    lbu  t0, 8(s0)
    andi t0, t0, 2
    beqz t0, poll
    sb   t1, 0(s0)
    addi a0, a0, 1
    j    puts
done:
    li   t1, 0x8000
    li   t2, 0
    li   t3, 1000
    li   t4, 0
loop:
    add  t4, t4, t2
    addi t2, t2, 1
    blt  t2, t3, loop
    sd   t4, 0(t1)
    ebreak
msg:
    .asciz "little core ok\\n"
    .align 4
"""

INTERRUPT_WFI = """
start:
    la   t1, handler
    csrw stvec, t1
    li   t1, 2
    csrw sip, t1
    csrw sie, t1
    li   t1, 1
    csrw sstatus, t1
    li   a0, 1
    li   a1, 2
    li   t1, 4000
    csrw stimecmp, t1
    li   t1, 32
    csrw sie, t1
    wfi
    li   a2, 3
    csrw stvec, zero
    ebreak
handler:
    csrr s1, scause
    csrw sip, zero
    li   t1, -1
    csrw stimecmp, t1
    addi s2, s2, 1
    eret
"""

# TB-only: sarch advertises no FP/SIMD; FP opcode traps illegal
# even with FS enabled (golden would execute it, so no diff).
SARCH_FP_TRAP = """
start:
    la   t1, handler
    csrw stvec, t1
    csrr a0, sarch
    csrr t2, sstatus
    ori  t2, t2, 0x60
    csrw sstatus, t2
    .word 0xD0000000
    li   a1, 999
    csrw stvec, zero
    ebreak
handler:
    csrr a2, scause
    csrr a3, stval
    csrr t1, sepc
    addi t1, t1, 4
    csrw sepc, t1
    eret
"""

DIRECTED = {
    "alu_mem_atomic": ALU_MEM_ATOMIC,
    "trap_pmp_user": TRAP_PMP_USER,
    "paging": PAGING,
    "uart_loop": UART_LOOP,
    "interrupt_wfi": INTERRUPT_WFI,
}


def random_program(seed=20261223, n=400):
    """Seeded straight-line ALU + scratch-memory program."""
    rng = random.Random(seed)
    regs = [f"r{i}" for i in range(5, 28)]
    lines = ["start:", "    li   t3, 0x8000"]
    for r in regs[:8]:
        lines.append(f"    li   {r}, {rng.randint(-10**12, 10**12)}")
    alu = ["add", "sub", "and", "or", "xor", "sll", "srl", "sra",
           "slt", "sltu", "mul", "mulh", "mulhu", "div", "divu",
           "rem", "remu", "rol", "ror", "min", "max", "minu",
           "maxu", "addw", "subw", "mulw", "divw", "remw"]
    imm = ["addi", "andi", "ori", "xori", "slti", "sltiu"]
    for _ in range(n):
        k = rng.random()
        rd, a, b = rng.choice(regs), rng.choice(regs), rng.choice(regs)
        if k < 0.55:
            lines.append(f"    {rng.choice(alu)} {rd}, {a}, {b}")
        elif k < 0.75:
            lines.append(
                f"    {rng.choice(imm)} {rd}, {a}, "
                f"{rng.randint(-16000, 16000)}")
        elif k < 0.85:
            off = rng.randrange(0, 128, 8)
            lines.append(f"    sd   {a}, {off}(t3)")
            lines.append(f"    ld   {rd}, {off}(t3)")
        elif k < 0.93:
            off = rng.randrange(0, 128, 4)
            lines.append(f"    sw   {a}, {off}(t3)")
            lines.append(f"    lw   {rd}, {off}(t3)")
        else:
            lines.append(
                f"    {rng.choice(['slli','srli','srai'])} {rd}, {a}, "
                f"{rng.randint(0, 63)}")
    lines.append("    ebreak")
    return "\n".join(lines) + "\n"


def golden_run(words):
    cpu = F64(mem_size=RAM_BYTES, pc=0, dispatch_traps=True)
    cpu.load_program(words)
    trace = []
    for _ in range(500000):
        pc = cpu.pc
        before = len(cpu.trace)
        traps_before = cpu.trap_count
        try:
            cpu.step()
        except Trap as t:
            if t.cause == 3:
                break
            raise
        if cpu.trap_count != traps_before:
            continue  # trap/interrupt entry is not a commit
        if len(cpu.trace) > before:
            trace.append(cpu.trace[-1])
        else:
            trace.append((pc, -1, 0))
    else:
        raise AssertionError("golden step limit")
    mem = [int.from_bytes(cpu.mem[0x8000 + 8 * i:0x8008 + 8 * i],
                          "little") for i in range(32)]
    return cpu.regs, trace, bytes(cpu.uart_out), mem


def parse_output(path):
    out = {"regs": [0] * 32, "mem": [0] * 32}
    for line in open(path):
        p = line.split()
        if not p:
            continue
        if p[0] == "HALTED":
            out["halted"] = int(p[1])
        elif p[0] == "PC":
            out["pc"] = int(p[1], 16)
        elif p[0] == "CAUSE":
            out["cause"] = int(p[1], 16)
        elif p[0] == "CYCLES":
            out["cycles"] = int(p[1])
        elif p[0] in ("IC_HIT", "IC_MISS", "DC_HIT", "DC_MISS"):
            out[p[0].lower()] = int(p[1], 16)
        elif p[0] == "UART":
            out["uart"] = bytes.fromhex(p[1]) if len(p) > 1 else b""
        elif p[0].startswith("R") and p[0][1:].isdigit():
            out["regs"][int(p[0][1:])] = int(p[1], 16)
        elif p[0] == "MEM":
            out["mem"][int(p[1])] = int(p[2], 16)
    return out


def parse_trace(path):
    trace = []
    for line in open(path):
        p = line.split()
        if len(p) == 4 and p[0] == "C":
            trace.append((int(p[1], 16), int(p[2]), int(p[3], 16)))
    return trace


def run_directed(ghdl):
    ok = True
    with tempfile.TemporaryDirectory() as td:
        analyse(ghdl, td, ["rtl/little/f64_little_core.vhd",
                           "rtl/little/tb_little_core.vhd"])
        elaborate(ghdl, td, "tb_little_core")
        cases = dict(DIRECTED)
        cases["random_seeded"] = random_program()
        for name, src in cases.items():
            words, _ = assemble(src)
            waits = [0, 3] if name == "alu_mem_atomic" else [0]
            for wait in waits:
                with open(os.path.join(td, "prog.hex"), "w") as f:
                    for w in words:
                        f.write(f"{w:08x}\n")
                rc, out = run_ghdl(ghdl, td, "tb_little_core",
                                   {"MAX_CYCLES": 500000,
                                    "MEM_WAIT_CYCLES": wait})
                if not os.path.exists(os.path.join(td, "output.txt")):
                    print(out[-3000:])
                    print(f"directed {name} wait={wait}: FAIL no output")
                    ok = False
                    continue
                res = parse_output(os.path.join(td, "output.txt"))
                trace = parse_trace(os.path.join(td, "trace.txt"))
                gregs, gtrace, guart, gmem = golden_run(words)
                problems = []
                if rc or res.get("halted") != 1 or res.get("cause") != 3:
                    problems.append(
                        f"halted={res.get('halted')} "
                        f"cause={res.get('cause')} rc={rc}")
                if res["regs"] != gregs:
                    bad = [i for i in range(32)
                           if res["regs"][i] != gregs[i]]
                    problems.append(f"regs differ {bad}")
                if trace != gtrace:
                    for i, (x, y) in enumerate(zip(trace, gtrace)):
                        if x != y:
                            problems.append(
                                f"trace[{i}] rtl={x} golden={y}")
                            break
                    else:
                        problems.append(
                            f"trace len rtl={len(trace)} "
                            f"golden={len(gtrace)}")
                if res.get("uart", b"") != guart:
                    problems.append(
                        f"uart rtl={res.get('uart')!r} golden={guart!r}")
                if res["mem"] != gmem:
                    problems.append("RAM window differs")
                status = "OK" if not problems else "FAIL " + "; ".join(
                    problems)
                if problems:
                    ok = False
                    print(out[-2000:])
                print(f"directed {name} wait={wait}: {status} "
                      f"(cycles={res.get('cycles')}, "
                      f"trace={len(trace)}, ic {res.get('ic_hit')}h/"
                      f"{res.get('ic_miss')}m dc {res.get('dc_hit')}h/"
                      f"{res.get('dc_miss')}m)")
        # TB-only sarch/FP-trap case
        words, _ = assemble(SARCH_FP_TRAP)
        with open(os.path.join(td, "prog.hex"), "w") as f:
            for w in words:
                f.write(f"{w:08x}\n")
        rc, out = run_ghdl(ghdl, td, "tb_little_core",
                           {"MAX_CYCLES": 100000})
        res = parse_output(os.path.join(td, "output.txt"))
        # a0=sarch 0x14, a1=999 (skipped FP), a2=cause 2,
        # a3=stval=FP word 0xD0000000
        want = {10: 0x14, 11: 999, 12: 2, 13: 0xD0000000}
        bad = {r: (res["regs"][r], v) for r, v in want.items()
               if res["regs"][r] != v}
        good = not rc and res.get("halted") == 1 and not bad
        ok = ok and good
        print(f"directed sarch_fp_trap: {'OK' if good else 'FAIL'} "
              f"(sarch={res['regs'][10]:#x} bad={bad})")
    return ok


QUAD_FILES = ["rtl/f64_bootrom_pkg.vhd", "rtl/f64_core.vhd",
              "rtl/little/f64_little_core.vhd",
              "rtl/inference/f64_inference.vhd",
              "rtl/blitter/f64_blitter.vhd", "rtl/f64_soc.vhd",
              "rtl/quad/f64_quad_arbiter.vhd",
              "rtl/quad/f64_quad_top.vhd"]


def run_quad(ghdl):
    import run_quad_tb
    words, _ = assemble(run_quad_tb.SRC)
    ok = True
    with tempfile.TemporaryDirectory() as td:
        analyse(ghdl, td, QUAD_FILES + ["rtl/quad/tb_quad_top.vhd"])
        with open(os.path.join(td, "quad_prog.hex"), "w") as f:
            f.write("00000013\n")
        elaborate(ghdl, td, "tb_quad_top")
        with open(os.path.join(td, "quad_prog.hex"), "w") as f:
            for w in words:
                f.write(f"{w:08x}\n")
        for mask, wait in ((14, 0), (15, 0), (14, 2)):
            rc, out = run_ghdl(
                ghdl, td, "tb_quad_top",
                {"MAX_CYCLES": 600000, "LITTLE_MASK": mask,
                 "MEM_WAIT_CYCLES": wait}, stop="10ms")
            good = rc == 0 and "TB_QUAD_TOP PASS" in out
            ok = ok and good
            m = re.search(r"cycles=(\d+)", out)
            print(f"quad LITTLE_MASK={mask} wait={wait}: "
                  f"{'OK' if good else 'FAIL'}"
                  + (f" cycles={m.group(1)}" if m else ""))
            if not good:
                print(out[-3000:])
    return ok


def run_litmus(ghdl):
    import run_quad_litmus
    ok = True
    with tempfile.TemporaryDirectory() as td:
        analyse(ghdl, td, QUAD_FILES + ["rtl/quad/tb_quad_litmus.vhd"])
        with open(os.path.join(td, "quad_prog.hex"), "w") as f:
            f.write("00000013\n")
        elaborate(ghdl, td, "tb_quad_litmus")
        for mask in (1, 2):
            for name, src in run_quad_litmus.PROGRAMS.items():
                words, _ = assemble(src)
                with open(os.path.join(td, "quad_prog.hex"), "w") as f:
                    for w in words:
                        f.write(f"{w:08x}\n")
                rc, out = run_ghdl(
                    ghdl, td, "tb_quad_litmus",
                    {"MAX_CYCLES": 100000, "LITTLE_MASK": mask},
                    stop="5ms")
                m0 = re.search(r"LITMUS_RESULT0=([0-9A-Fa-f]+)", out)
                m1 = re.search(r"LITMUS_RESULT1=([0-9A-Fa-f]+)", out)
                if rc or not m0 or not m1 or "PASS" not in out:
                    print(out[-3000:])
                    print(f"litmus {name} mask={mask}: FAIL (no result)")
                    ok = False
                    continue
                r0, r1 = int(m0.group(1), 16), int(m1.group(1), 16)
                outcome = (1, r1) if name == "MP" else (r0, r1)
                good = tso_litmus.check_observed(name, outcome)
                ok = ok and good
                print(f"litmus {name} LITTLE_MASK={mask}: "
                      f"outcome={outcome} "
                      f"{'OK' if good else 'FORBIDDEN'}")
    return ok


def main():
    only = None
    if "--only" in sys.argv:
        only = sys.argv[sys.argv.index("--only") + 1]
    ghdl = ghdl_path()
    ok = True
    if only in (None, "directed"):
        ok = run_directed(ghdl) and ok
    if only in (None, "quad"):
        ok = run_quad(ghdl) and ok
    if only in (None, "litmus"):
        ok = run_litmus(ghdl) and ok
    print("LITTLE TB", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
