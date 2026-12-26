#!/bin/bash
# Build and run the full test: translator unit tests, native F64
# emulator run with DOS shell commands over UART, transcript checks.
# F64_EMU overrides the emulator path; default is the f64 repo build.
set -euo pipefail
cd "$(dirname "$0")/.."

python3 test/test_rv2f64.py
./build.sh

EMU=${F64_EMU:-$HOME/workspace/your_files/f64-work/emulator/target/release/f64-emu}
if [ ! -x "$EMU" ]; then
  echo "emulator not found at $EMU (set F64_EMU)" >&2
  exit 1
fi

timeout 120 "$EMU" --image build/freertos-f64.bin --load 0x100000 \
  --max-steps 40M \
  --uart-in $'DIR\rHELP\rVER\rTYPE README.TXT\rTASKS\rHEAP\rUPTIME\rECHO hello-f64\rBOGUS\r' \
  > build/transcript.txt 2> build/emu-stderr.txt
cat build/transcript.txt
grep -E "result=" build/emu-stderr.txt || true

fail=0
check() {
  if ! grep -qF "$1" build/transcript.txt; then
    echo "MISSING in transcript: $1" >&2
    fail=1
  fi
}
check "ALL TESTS PASSED"
check "PASS queue 1000 items"
check "PASS mutex counter exact"
check "PASS periodic software timer"
check "PASS equal-priority time slicing"
check "PASS semaphore ping-pong"
check "PASS tick interrupt running, no missed ticks"
check "PASS ethernet MAC TX"
check "PASS BSD UDP socket echo"
check "PASS BSD TCP socket echo"
check "PASS ICMP echo"
check "READY"
check "20 file(s)"
check "hello-f64"
check "Bad command or file name: BOGUS"
if grep -q "^FAIL" build/transcript.txt; then
  echo "FAIL lines in transcript" >&2
  fail=1
fi
pass_count=$(grep -c "^PASS" build/transcript.txt)
echo "transcript PASS lines: $pass_count"
[ "$pass_count" -ge 15 ] || fail=1
exit $fail
