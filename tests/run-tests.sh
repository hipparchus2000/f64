#!/bin/sh
# f64 tests: golden model + assembler self-tests, per-instruction
# directed suite, and UART programs (exact output, .hex emission).
set -e
cd "$(dirname "$0")/.."
python3 tools/make_bootrom.py --check
python3 golden/f64_model.py
python3 golden/f64_asm.py
python3 tests/instruction_suite.py
python3 programs/run_programs.py
python3 tools/ghdl_harness.py --self-test
python3 tests/run_programs_ghdl.py
echo "ALL TESTS PASS (model + assembler + instruction suite + programs + GHDL RTL)"
