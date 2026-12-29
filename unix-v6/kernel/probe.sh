#!/bin/bash
# Compile-probe every portable bkunix kernel C file for riscv64.
# "OK" means it compiles (gnu89, warnings shown as a count), NOT
# that it is semantically correct on LP64 -- see BLOCKERS.md.
set -uo pipefail
cd "$(dirname "$0")"
SRC=${SRC:-../../v6-f64-feasibility-20261229/bkunix/src/sys}
mkdir -p build
out=build/probe.txt
: > "$out"
ok=0; fail=0
for f in "$SRC"/*.c "$SRC"/dev/*.c; do
  name=${f#"$SRC"/}
  log=$(clang --target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64 \
        -mcmodel=medany -std=gnu89 -ffreestanding -fno-builtin \
        -Wall -I"$SRC" -DKERNEL -c "$f" -o build/probe.o 2>&1)
  if [ $? -eq 0 ]; then
    w=$(printf '%s' "$log" | grep -c 'warning:' || true)
    echo "OK   $name warnings=$w" | tee -a "$out"; ok=$((ok+1))
  else
    first=$(printf '%s' "$log" | grep -m1 'error:' || true)
    echo "FAIL $name $first" | tee -a "$out"; fail=$((fail+1))
  fi
done
echo "probe: $ok ok, $fail fail" | tee -a "$out"
