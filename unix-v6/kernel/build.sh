#!/bin/bash
# Build the stage-B V6/F64 skeleton and (optionally) run it in the
# F64 emulator.  Route: clang riscv64 -> ld.lld flat -> rv2f64.py
# word-for-word translation to F64 encoding.  No Jeff PC/Gowin.
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build

RV2F64=${RV2F64:-../../f64-freertos/tools/rv2f64.py}
EMU=${EMU:-../../f64-tang-top/emulator/target/release/f64-emu}
CFLAGS="--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64 \
  -mcmodel=medany -msmall-data-limit=0 -O2 -g0 -ffreestanding \
  -fno-builtin -fno-stack-protector -Wall -Wextra -Werror"

OBJS=""
for src in boot.S trap.S main.c trap.c uart.c timer.c ramdisk.c; do
  obj="build/$(echo "$src" | tr '/' '_').o"
  clang $CFLAGS -c "$src" -o "$obj"
  OBJS="$OBJS $obj"
done
ld.lld -T link.ld --no-undefined -o build/v6-rv64.elf $OBJS
python3 "$RV2F64" build/v6-rv64.elf build/v6-f64.bin
ls -l build/v6-f64.bin

if [ "${1:-}" = "run" ]; then
  # Preload UART input so the PLIC RX path is exercised too.
  "$EMU" --image build/v6-f64.bin --load 0x100000 \
         --uart-in "hi" --max-steps 5000000 \
         > build/transcript.txt 2> build/emu-stderr.txt || true
  cat build/transcript.txt
  cat build/emu-stderr.txt >&2
fi
