#!/bin/bash
# Build master + listener firmware images for the F64 Ethernet/IP
# simulation proof.  Reuses the parent freertos/ tree (FreeRTOS kernel,
# lwIP, F64 port, console/libc, linker script, rv2f64 translator);
# only firmware/main.c + firmware/eth_net.c are new, compiled twice
# (ROLE_MASTER / listener) with -Werror.
set -euo pipefail
cd "$(dirname "$0")"
RT=..
mkdir -p build
# Fetch pinned FreeRTOS-Kernel / lwIP if absent (same pins as ../build.sh).
if [ ! -d "$RT/kernel/include" ]; then
  git clone https://github.com/FreeRTOS/FreeRTOS-Kernel.git "$RT/kernel"
  git -C "$RT/kernel" checkout c47de1b5fa835d94dca33d393ff0cd9a24fa4945
fi
if [ ! -d "$RT/lwip/src" ]; then
  git clone https://github.com/lwip-tcpip/lwip.git "$RT/lwip"
  git -C "$RT/lwip" checkout af676ca4fc19cdd4f2950a0ec3c8c2828ee7ef75
fi

CLANG=${CLANG:-clang}
CFLAGS="--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64 \
  -mcmodel=medany -msmall-data-limit=0 -O2 -g0 -ffreestanding \
  -fno-builtin -fno-stack-protector -Wall -Wextra \
  -Wno-unused-parameter -Wno-sign-compare \
  -I$RT/app/include -I$RT/app -I$RT/port -I$RT/kernel/include \
  -I$RT/app/lwip -I$RT/lwip/src/include \
  -I$RT/lwip/contrib/ports/freertos/include -Ifirmware"

KERNEL_SRCS="$RT/kernel/tasks.c $RT/kernel/queue.c $RT/kernel/list.c \
  $RT/kernel/timers.c $RT/kernel/event_groups.c $RT/kernel/stream_buffer.c \
  $RT/kernel/portable/MemMang/heap_4.c"
PORT_SRCS="$RT/port/port.c $RT/port/portASM.S"
COMMON_APP_SRCS="$RT/app/console.c $RT/app/libc.c"
LWIP_SRCS="$(ls $RT/lwip/src/core/*.c $RT/lwip/src/core/ipv4/*.c $RT/lwip/src/api/*.c) \
  $RT/lwip/src/netif/ethernet.c $RT/lwip/contrib/ports/freertos/sys_arch.c"

COMMON_OBJS=""
for src in $KERNEL_SRCS $PORT_SRCS $COMMON_APP_SRCS $LWIP_SRCS; do
  obj="build/common_$(echo "$src" | tr '/' '_').o"
  $CLANG $CFLAGS -c "$src" -o "$obj"
  COMMON_OBJS="$COMMON_OBJS $obj"
done

for role in master listener; do
  def=""
  [ "$role" = master ] && def="-DROLE_MASTER"
  $CLANG $CFLAGS $def -Werror -c firmware/main.c -o "build/${role}_main.o"
  $CLANG $CFLAGS $def -Werror -c firmware/eth_net.c -o "build/${role}_eth_net.o"
  ld.lld -T $RT/app/link.ld --no-undefined \
    -o "build/${role}-rv64.elf" \
    "build/${role}_main.o" "build/${role}_eth_net.o" $COMMON_OBJS
  python3 $RT/tools/rv2f64.py "build/${role}-rv64.elf" "build/${role}-f64.bin"
  ls -l "build/${role}-f64.bin"
done
