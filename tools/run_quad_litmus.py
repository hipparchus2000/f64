#!/usr/bin/env python3
"""Core-level MP/SB/LB litmus on the quad RTL vs TSO checker.

Two harts run the litmus, harts 2/3 halt.  No CACHE clean/
invalidate/fence in the litmus path; hart 0 cleans the result
copy line at the end for TB RAM inspection only.  Outcomes are
checked against tools/tso_litmus.py allowed sets.  A single
simulation run samples one interleaving: forbidden outcomes
fail, allowed-but-unseen outcomes are not claimed.
"""
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from f64_asm import assemble  # noqa: E402
import tso_litmus  # noqa: E402

COMMON_TAIL = """
    # store result s1 to 0x16100 + hart*8, done slot, hart0 waits
    li   t1, 0x16100
    slli t0, s0, 3
    add  t1, t1, t0
    sd   s1, 0(t1)
    cache clean, 0(t1)   # inspection only, after litmus
    li   t1, 0x16200
    slli t0, s0, 6
    add  t1, t1, t0
    li   t2, 1
    sd   t2, 0(t1)
    bnez s0, halt
done_poll:
    li   t1, 0x16240
    ld   t3, 0(t1)
    li   t2, 1
    bne  t3, t2, done_poll
    li   t1, 0x16100
    cache clean, 0(t1)
halt:
    ebreak
"""

PROGRAMS = {
    # MP: h0 data=1; flag=1.  h1 poll flag; read data -> s1.
    # TSO forbids (flag seen, data stale) i.e. result1 = 0.
    "MP": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
    li   t1, 0x17100
    sd   t2, 0(t1)
    li   s1, 1
    jal  zero, tail
h1:
    li   t1, 0x17100
poll:
    ld   t3, 0(t1)
    beqz t3, poll
    li   t1, 0x17000
    ld   s1, 0(t1)
tail:
""" + COMMON_TAIL,
    # SB: h0 x=1; read y.  h1 y=1; read x.  TSO allows (0,0).
    "SB": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
    li   t1, 0x17100
    ld   s1, 0(t1)
    jal  zero, tail
h1:
    li   t1, 0x17100
    li   t2, 1
    sd   t2, 0(t1)
    li   t1, 0x17000
    ld   s1, 0(t1)
tail:
""" + COMMON_TAIL,
    # LB: h0 read x; y=1.  h1 read y; x=1.  Forbids (1,1).
    "LB": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    ld   s1, 0(t1)
    li   t1, 0x17100
    li   t2, 1
    sd   t2, 0(t1)
    jal  zero, tail
h1:
    li   t1, 0x17100
    ld   s1, 0(t1)
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
tail:
""" + COMMON_TAIL,
}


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


def run_one(name, src, ghdl, td):
    words, _ = assemble(src)
    with open(os.path.join(td, "quad_prog.hex"), "w") as f:
        for w in words:
            f.write(f"{w:08x}\n")
    r = subprocess.run(
        [ghdl, "-r", "--std=08", f"--workdir={td}",
         "tb_quad_litmus", "-gMAX_CYCLES=20000",
         "-gCOH_TRACE=" + os.environ.get("QUAD_COH_TRACE", "false"),
         "--stop-time=1ms", "--ieee-asserts=disable"],
        cwd=td, capture_output=True, text=True)
    out = r.stdout + r.stderr
    m0 = re.search(r"LITMUS_RESULT0=([0-9A-Fa-f]+)", out)
    m1 = re.search(r"LITMUS_RESULT1=([0-9A-Fa-f]+)", out)
    if r.returncode or not m0 or not m1 or "PASS" not in out:
        print(out)
        return False
    r0, r1 = int(m0.group(1), 16), int(m1.group(1), 16)
    # MP checker outcome is (flag,data); h1 polls flag to 1,
    # so outcome is (1, data).  SB/LB are (r0, r1) directly.
    outcome = (1, r1) if name == "MP" else (r0, r1)
    allowed = tso_litmus.allowed_outcomes(tso_litmus.LITMUS[name])
    ok = tso_litmus.check_observed(name, outcome)
    if os.environ.get("QUAD_COH_TRACE"):
        print(out)
    print(f"{name}: outcome={outcome} allowed={sorted(allowed)} "
          f"{'OK' if ok else 'FORBIDDEN'}")
    return ok


def main():
    ghdl = ghdl_path()
    files = ["rtl/f64_bootrom_pkg.vhd", "rtl/f64_core.vhd",
             "rtl/inference/f64_inference.vhd",
             "rtl/blitter/f64_blitter.vhd", "rtl/f64_soc.vhd",
             "rtl/quad/f64_quad_arbiter.vhd",
             "rtl/little/f64_little_core.vhd",
             "rtl/quad/f64_quad_top.vhd",
             "rtl/quad/tb_quad_litmus.vhd"]
    with tempfile.TemporaryDirectory() as td:
        for rel in files:
            r = subprocess.run([ghdl, "-a", "--std=08",
                                f"--workdir={td}",
                                os.path.join(ROOT, rel)],
                               capture_output=True, text=True)
            if r.returncode:
                print(r.stdout, r.stderr)
                return r.returncode
        with open(os.path.join(td, "quad_prog.hex"), "w") as f:
            f.write("00000013\n")
        r = subprocess.run([ghdl, "-e", "--std=08",
                            f"--workdir={td}", "tb_quad_litmus"],
                           cwd=td, capture_output=True, text=True)
        if r.returncode:
            print(r.stdout, r.stderr)
            return r.returncode
        only = os.environ.get("LITMUS_ONLY")
        items = [(n, s) for n, s in PROGRAMS.items()
                 if not only or n == only]
        ok = all([run_one(n, s, ghdl, td) for n, s in items])
    print("QUAD LITMUS PASS" if ok else "QUAD LITMUS FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    raise SystemExit(main())
