#!/bin/bash
set -euo pipefail
cd "$(dirname "$0")"; mkdir -p build/user
RV2F64=${RV2F64:-../../../f64-freertos/tools/rv2f64.py}
EMU=${EMU:-../../../f64-tang-top/emulator/target/release/f64-emu}
CFLAGS="--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64 -mcmodel=medany -mno-relax -msmall-data-limit=0 -O2 -g0 -ffreestanding -fno-builtin -fno-stack-protector -Wall -Wextra -Werror"
for prog in init sh echo cat; do
  clang $CFLAGS -fPIE -c ../user/$prog.c -o build/user/$prog.o
  ld.lld --no-relax --image-base=0 -Ttext=0x0 --no-undefined -o build/user/$prog.elf build/user/$prog.o
  python3 "$RV2F64" build/user/$prog.elf build/user/$prog.bin
done
python3 ../tools/mkroot.py build/user build/root.img
printf '.section .rodata\n.globl root_image\n.globl root_image_end\n.align 4\nroot_image:\n.incbin "build/root.img"\nroot_image_end:\n' > build/root.S
OBJS=""
for src in boot.S trap.S build/root.S main.c trap.c sys.c fs.c proc.c uart.c timer.c ramdisk.c; do
  obj="build/$(echo "$src" | tr '/' '_').o"
  clang $CFLAGS -c "$src" -o "$obj"; OBJS="$OBJS $obj"
done
ld.lld -T link.ld --no-undefined -o build/v6-rv64.elf $OBJS
python3 "$RV2F64" build/v6-rv64.elf build/v6-f64.bin
ls -l build/v6-f64.bin build/root.img build/user/*.bin
if [ "${1:-}" = "run" ]; then
  "$EMU" --image build/v6-f64.bin --load 0x100000 --uart-in "echo hello-v6
cat /etc/motd
exit
" --max-steps 60000000 > build/transcript.txt 2> build/emu-stderr.txt || true
  cat build/transcript.txt; cat build/emu-stderr.txt >&2
  grep -q "hello-v6" build/transcript.txt
  grep -q "root mounted" build/transcript.txt
  grep -q "shell exited" build/transcript.txt
  echo "STAGE C EMULATOR TEST PASS"
fi
