#!/bin/bash
# Build FreeRTOS+lwIP on F64: clang RV64 -> ld.lld -> rv2f64 translate.
# See tools/rv2f64.py for why, and README.md for the design.
#
# Dependencies are fetched at pinned commits if absent:
#   FreeRTOS-Kernel  c47de1b5fa835d94dca33d393ff0cd9a24fa4945 (MIT)
#   lwIP             af676ca4fc19cdd4f2950a0ec3c8c2828ee7ef75 (BSD-3)
set -euo pipefail
cd "$(dirname "$0")"
mkdir -p build

if [ ! -d kernel/include ]; then
  git clone https://github.com/FreeRTOS/FreeRTOS-Kernel.git kernel
  git -C kernel checkout c47de1b5fa835d94dca33d393ff0cd9a24fa4945
fi
if [ ! -d lwip/src ]; then
  git clone https://github.com/lwip-tcpip/lwip.git lwip
  git -C lwip checkout af676ca4fc19cdd4f2950a0ec3c8c2828ee7ef75
fi

CLANG=${CLANG:-clang}
CFLAGS="--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64 \
  -mcmodel=medany -msmall-data-limit=0 -O2 -g0 -ffreestanding \
  -fno-builtin -fno-stack-protector -Wall -Wextra \
  -Wno-unused-parameter -Wno-sign-compare \
  -Iapp/include -Iapp -Iport -Ikernel/include \
  -Iapp/lwip -Ilwip/src/include -Ilwip/contrib/ports/freertos/include"

KERNEL_SRCS="kernel/tasks.c kernel/queue.c kernel/list.c \
  kernel/timers.c kernel/event_groups.c kernel/stream_buffer.c \
  kernel/portable/MemMang/heap_4.c"
PORT_SRCS="port/port.c port/portASM.S"
APP_SRCS="app/main.c app/console.c app/libc.c app/dos_shell.c app/net_test.c"
LWIP_SRCS="$(ls lwip/src/core/*.c lwip/src/core/ipv4/*.c lwip/src/api/*.c) \
  lwip/src/netif/ethernet.c lwip/contrib/ports/freertos/sys_arch.c"

OBJS=""
for src in $KERNEL_SRCS $PORT_SRCS $APP_SRCS $LWIP_SRCS; do
  obj="build/$(echo "$src" | tr '/' '_').o"
  $CLANG $CFLAGS -c "$src" -o "$obj"
  OBJS="$OBJS $obj"
done

ld.lld -T app/link.ld --no-undefined -o build/freertos-rv64.elf $OBJS
python3 tools/rv2f64.py build/freertos-rv64.elf build/freertos-f64.bin
ls -l build/freertos-f64.bin
