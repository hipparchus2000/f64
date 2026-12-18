#!/usr/bin/env python3
"""Run programs/*.hex in the GHDL RTL and assert exact UART output.

Same cases as programs/run_programs.py (golden model), so a pass here
means golden model and RTL agree on hello/fib/hangman transcripts.
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "tools"))
sys.path.insert(0, os.path.join(ROOT, "programs"))
from ghdl_harness import Ghdl  # noqa: E402
from run_programs import CASES  # noqa: E402


def main():
    ghdl = Ghdl()
    failures = 0
    for name, uart_in, expected in CASES:
        with open(os.path.join(ROOT, "programs", name + ".hex")) as f:
            words = [int(line, 16) for line in f if line.strip()]
        result = ghdl.run(words, input_bytes=uart_in, max_cycles=200000)
        got = result["uart"].decode("latin-1")
        ok = result["halted"] == 1 and got == expected
        def rate(h, m):
            return f"{100.0 * h / (h + m):.1f}%" if h + m else "n/a"
        print(f"GHDL {name} input={uart_in!r}: {'ok' if ok else 'MISMATCH'} "
              f"(halted={result['halted']}, cause={result['cause']}, "
              f"cycles={result['cycles']}, "
              f"icache {result['icache_hits']}h/{result['icache_misses']}m "
              f"({rate(result['icache_hits'], result['icache_misses'])} hit), "
              f"dcache {result['dcache_hits']}h/{result['dcache_misses']}m "
              f"({rate(result['dcache_hits'], result['dcache_misses'])} hit))")
        if not ok:
            failures += 1
            print(f"  expected: {expected!r}")
            print(f"  got:      {got!r}")
    if failures:
        print(f"FAIL {failures} GHDL program case(s)")
        return 1
    print(f"PASS {len(CASES)} GHDL program cases (exact UART output)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
