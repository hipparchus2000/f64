#!/bin/sh
# f64 tests: golden model + assembler self-tests.
# When RTL lands, add GHDL analyse/elaborate/run steps here,
# following the pattern from polished f00.
set -e
cd "$(dirname "$0")/.."
python3 golden/f64_model.py
python3 golden/f64_asm.py
