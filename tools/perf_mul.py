#!/usr/bin/env python3
"""MUL kernel for the lane-B multiplier slice (#41).

256 iterations x 8 independent MUL (distinct destinations, same
sources) + ADDI + BLT, then the eight perf counters (#38) read
into r20-r27.  Independent MULs are the issue-width test: with
MUL on lane A only they issue 1/cycle; with a lane-B multiplier
they should issue 2/cycle until fetch/dispatch/commit (2-wide)
or the loop branch binds.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ghdl_harness import EBREAK, Ghdl, Prog, csrrs  # noqa: E402
from f64_model import enc_alu_r, enc_i  # noqa: E402

COUNTERS = ["perf_rob_full", "perf_iq_full", "perf_lsq_full",
            "perf_icache_miss", "perf_dcache_miss", "perf_mispredict",
            "perf_fetch_bubble", "perf_slow_busy"]


def build():
    p = Prog()
    p.li20(1, 0).li20(2, 256).li20(13, 12345).li20(14, 6789)
    p.label("loop")
    for rd in [4, 5, 6, 7, 8, 9, 11, 12]:
        p.emit(enc_alu_r("MUL", rd, 13, 14))
    p.emit(enc_i("ADDI", 1, 1, 1))
    p.branch("BLT", 1, 2, "loop")
    for reg, csr in enumerate(COUNTERS, start=20):
        p.emit(csrrs(reg, csr))
    p.emit(EBREAK)
    return p.build()


if __name__ == "__main__":
    r = Ghdl().run(build(), max_cycles=100000)
    print(f"cycles {r['cycles']} halted {r['halted']} cause {r['cause']}")
    for reg, csr in enumerate(COUNTERS, start=20):
        print(f"  r{reg} {csr} = {r['regs'][reg]}")
