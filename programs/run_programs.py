#!/usr/bin/env python3
"""Run the f64 Stage 1 UART programs in the golden model.

Each program is assembled, run with scripted UART input, and its exact
UART output asserted.  A .hex image (one 8-hex-digit 32-bit word per
line, address order from 0) is (re)emitted next to each .s file for
the GHDL harness.  Exits non-zero on any mismatch.
"""

import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "golden"))
from f64_asm import assemble   # noqa: E402
from f64_model import F64      # noqa: E402

HANGMAN_WIN = (
    "HANGMAN\n"
    "_____ lives=6\n"
    "Guess: X\n"
    "Miss!\n"
    "_____ lives=5\n"
    "Guess: A\n"
    "Hit!\n"
    "A____ lives=5\n"
    "Guess: P\n"
    "Hit!\n"
    "APP__ lives=5\n"
    "Guess: L\n"
    "Hit!\n"
    "APPL_ lives=5\n"
    "Guess: E\n"
    "Hit!\n"
    "APPLE lives=5\n"
    "You win!\n"
)

HANGMAN_LOSE = (
    "HANGMAN\n"
    "_____ lives=6\n"
    "Guess: B\n"
    "Miss!\n"
    "_____ lives=5\n"
    "Guess: C\n"
    "Miss!\n"
    "_____ lives=4\n"
    "Guess: D\n"
    "Miss!\n"
    "_____ lives=3\n"
    "Guess: F\n"
    "Miss!\n"
    "_____ lives=2\n"
    "Guess: G\n"
    "Miss!\n"
    "_____ lives=1\n"
    "Guess: H\n"
    "Miss!\n"
    "_____ lives=0\n"
    "You lose! Word was APPLE\n"
)

# (name, scripted UART input, exact expected UART output)
CASES = [
    ("hello", b"", "Hello from f64!\n"),
    ("fib", b"", "fib(20) = 6765\n"),
    ("hangman", b"XAPLE", HANGMAN_WIN),
    ("hangman", b"BCDFGH", HANGMAN_LOSE),
]


def main():
    failures = 0
    emitted = set()
    for name, uart_in, expected in CASES:
        src_path = os.path.join(HERE, name + ".s")
        with open(src_path) as f:
            words, _labels = assemble(f.read())
        if name not in emitted:
            hex_path = os.path.join(HERE, name + ".hex")
            with open(hex_path, "w") as f:
                for w in words:
                    f.write(f"{w & 0xFFFFFFFF:08x}\n")
            emitted.add(name)
            print(f"{name}: {len(words)} words ({4 * len(words)} bytes) "
                  f"-> programs/{name}.hex")
        cpu = F64(mem_size=1 << 20, uart_in=uart_in)
        cpu.load_program(words)
        result = cpu.run(max_steps=1_000_000)
        got = bytes(cpu.uart_out).decode("latin-1")
        ok = result == "ebreak" and got == expected
        print(f"{name} input={uart_in!r}: {'ok' if ok else 'MISMATCH'} "
              f"(halt={result}, {cpu.instret} instructions retired)")
        if not ok:
            failures += 1
            print(f"  expected: {expected!r}")
            print(f"  got:      {got!r}")
    if failures:
        print(f"FAIL {failures} program case(s)")
        return 1
    print(f"PASS {len(CASES)} program cases (exact UART output)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
