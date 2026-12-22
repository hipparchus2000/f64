#!/usr/bin/env python3
"""Load-stream kernel for the D-cache read-port pipeline (#40).

256 iterations x 8 LD (stride 16 from 0x8000, four D-cache lines,
2,048 loads) + ADDI + BLT, then the eight perf counters (#38)
read into r20-r27 (rob_full, iq_full, lsq_full, icache_miss,
dcache_miss, mispredict, fetch_bubble, slow_busy).  Total cycles
include setup, the counter reads and EBREAK.

Before #40: 4,407 cycles, perf_iq_full 1,784, dcache_miss 4
(loads capped at 0.5/cycle by the single read port).
After  #40: 2,365 cycles, perf_iq_full 0, dcache_miss 4
(9 cycles/iteration: 8 load consumes + 1 branch).
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ghdl_harness import EBREAK, Ghdl, Prog, csrrs  # noqa: E402
from f64_model import enc_i  # noqa: E402

COUNTERS = ["perf_rob_full", "perf_iq_full", "perf_lsq_full",
            "perf_icache_miss", "perf_dcache_miss", "perf_mispredict",
            "perf_fetch_bubble", "perf_slow_busy"]


def build():
    p = Prog()
    p.li20(10, 0x8000).li20(1, 0).li20(2, 256)
    p.label("loop")
    for i, rd in enumerate([4, 5, 6, 7, 8, 9, 11, 12]):
        p.emit(enc_i("LD", rd, 10, i * 16))
    p.emit(enc_i("ADDI", 1, 1, 1))
    p.branch("BLT", 1, 2, "loop")
    for reg, csr in enumerate(COUNTERS, start=20):
        p.emit(csrrs(reg, csr))
    p.emit(EBREAK)
    return p.build()


if __name__ == "__main__":
    r = Ghdl().run(build(), max_cycles=100000)
    print(f"cycles {r['cycles']} halted {r['halted']} cause {r['cause']} "
          f"dc {r['dcache_hits']}h/{r['dcache_misses']}m "
          f"ic {r['icache_hits']}h/{r['icache_misses']}m")
    for reg, csr in enumerate(COUNTERS, start=20):
        print(f"  r{reg} {csr} = {r['regs'][reg]}")
