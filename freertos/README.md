# FreeRTOS + lwIP + DOS shell on F64

Built 26 Dec 2026. The official FreeRTOS kernel (MIT, pinned commit
`c47de1b`) running on the F64 emulator, with a new F64 port layer,
lwIP (BSD-3, pinned `af676ca`) providing BSD sockets, a driver for
the F64 Ethernet MAC, and a DOS-style shell as a FreeRTOS task.

**Honest status: emulator only. F64 silicon does not exist; the RTL
is simulation-verified, and this image has run on the native Rust
emulator (golden-model port) and on the browser-simulator WASM
emulator under Node. Nothing here has run on FPGA or hardware.**

## Measured (native emulator, this VM)

- Image: 176,894 bytes flat (157,356 bytes of code, 39,339
  instructions translated), loaded at `0x100000`. Kernel + lwIP +
  demo + shell. Heap 512 KiB (heap_4), of which ~442 KiB still free
  with everything running.
- Boot → all self-tests → `READY`: tick count 2,044 at 1 kHz
  (emulator mtime counts instructions at a nominal 10 MHz, so
  1 tick = 10,000 instructions; ~16M instructions retired to reach
  the shell answering commands, 1.29 s in the WASM emulator at
  12.4 MIPS, native emulator ~20 MIPS before idle tick burn).
- 15/15 checks PASS: queue (1,000 items in order, checksum), mutex
  counter exact (2×20,000), counting semaphore, periodic software
  timer (10 fires, max gap 10 ticks), one-shot timer, task
  notifications, `vTaskDelayUntil` jitter 0 ticks, equal-priority
  time slicing (96,935 vs 97,310 iterations in 100 ticks), semaphore
  ping-pong, heap_4 accounting, tick interrupt with 0 missed ticks,
  Ethernet MAC TX, BSD UDP echo, BSD TCP echo 4 KiB, ICMP echo.
- Context switch cost: 574 mtime units per switch measured by
  semaphore ping-pong (2,000 rounds / 4,000 switches), including the
  semaphore give/take kernel path on both sides. In the emulator
  mtime units are instructions; on a 50 MHz FPGA clock with a real
  10 MHz timer that figure would need re-measuring, not converting.
- Port counters at end of tests: 1,679 tick interrupts, 6,591 yield
  traps, 1 external interrupt (UART RX batch), 0 missed ticks.

## How C runs on F64 at all: rv2f64

There is a Cranelift backend emitting F64 from Rust, but no C
compiler targets F64, and FreeRTOS/lwIP are C. F64 is deliberately
RISC-V-shaped (same register ABI, same supervisor CSR numbers, same
trap causes, wider immediates), so the build is:

1. clang `--target=riscv64 -march=rv64ima_zicsr_zifencei -mabi=lp64`
   (no compressed instructions, soft-float: no FP instructions are
   ever emitted, `sstatus.FS/VS` stay 0 and stray FP would trap);
2. `ld.lld` flat link at `0x100000`;
3. `tools/rv2f64.py` translates every instruction word in the
   executable ELF sections to the F64 encoding of the same
   operation — 1:1, size-preserving, so addresses and PC-relative
   offsets are unchanged. Anything outside the supported subset is
   a hard build error, never a guess. 37 unit tests cover the
   encodings including LR/SC/AMO, CSR ops, `sret`→ERET.

Semantic deltas, checked: F64 immediates are wider than RV's (all
offsets representable); JALR does not clear bit 0 on F64 (compiled
targets are 4-aligned); `sstatus` bit positions differ (F64
SIE=bit0/SPIE=bit1/SPP=bit2, SPP polarity opposite RISC-V) so the
port is written for F64 bits; misaligned accesses trap on F64
(clang only emits naturally-aligned accesses except where it cannot
prove alignment, where it uses byte accesses). This translator is a
bring-up bridge, not a toolchain: a real C compiler for F64 would
replace it, and the port layer would not change.

## The port (`port/`)

- Supervisor mode only (F64 has S/U, no M). Trap entry swaps
  `sp`/`sscratch` to a dedicated trap stack, saves all 30 integer
  registers + `sepc` + `sstatus` in a 256-byte frame on the task
  stack (`pxTopOfStack` points at it), runs the C handler, restores
  whichever task is current, `ERET`. Initial frames are fabricated
  by `pxPortInitialiseStack` with SPIE set so interrupts come on at
  first `ERET`; a returning task function hits a fatal handler.
- Yield = `ECALL` from S (cause 9, resume pc += 4). Tick = SoC
  timer `mtime`/`mtimecmp[0]` MMIO (DECISIONS #17) at 1 kHz from
  the nominal 10 MHz timer, supervisor timer interrupt; the handler
  catches up elapsed periods and counts missed ticks (0 measured).
- External interrupts via the PLIC-like controller: source 1 UART
  RX, source 7 Ethernet, claim/complete in the handler, application
  hooks (`vApplicationUARTInterruptHandler`,
  `vApplicationEthernetInterruptHandler`) do the device work and
  wake tasks with `...FromISR` calls.
- Critical sections: `csrrci/csrrsi sstatus, 1` (SIE is bit 0) with
  a global nesting count — correct under kernel rules (no blocking
  or yielding inside a critical section). ISR mask save/restore
  preserves the previous SIE.
- Idle hook executes `WFI`; in the emulator that fast-forwards
  mtime to the next tick instead of burning host CPU.
- No FP/vector context: tasks are integer-only by construction
  (see above). A task needing FP needs the frame extended and
  FS enabled first — not done, not claimed.
- Single hart. SMP (quad/little cores exist in simulation) would
  need per-hart trap stacks, `sscratch`, tick and PLIC contexts;
  the SoC map shapes four contexts but only hart 0 is wired.

## Network stack: lwIP, not FreeRTOS+TCP

Assessment: both are feasible against the F64 MAC (PIO windows, no
DMA, so no cache maintenance around packet buffers). lwIP was
chosen because it is BSD-3-Clause, ships a maintained FreeRTOS
`sys_arch` in its contrib tree, and provides the actual BSD sockets
API; FreeRTOS+TCP has its own API and would need a
NetworkInterface + BufferAllocation shim written from scratch. If a
future product wants the AWS-supported stack, the driver below is
the same work either way.

What runs: lwIP threaded (`tcpip` thread on the contrib FreeRTOS
sys_arch), IPv4, ARP, ICMP, UDP, TCP, netconn + BSD sockets,
loopback interface, and a real netif driver for the F64 Ethernet
MAC (DECISIONS #27, `0x10009000`, PLIC source 7) at 192.168.64.2/24.
Verified: ARP request transmitted through the PIO TX window (MAC
counters tx=2, errors 0), UDP echo, TCP echo of 4 KiB, and ICMP
echo, all over BSD sockets to 127.0.0.1. RX was verified on
29 Dec 2026 in simulation only, by the two-device proof in
`ethernet-sim-proof/`: two emulated F64 devices running
FreeRTOS + lwIP exchanged ARP, ICMP, UDP and TCP over a paced
virtual wire through the real MAC driver and PLIC interrupt path,
pcap recorded, fault injection included. That proof found and
fixed a real RX bug: `ETH_MAC_HI` was byte-swapped, so the MAC
filter rejected all unicast RX (broadcast still arrived). Not
hardware: no FPGA, PHY or line-rate claim. No DHCP/DNS (compiled out), IPv4 only, `errno` is
one global, no TLS.

## DOS on top

`app/dos_shell.c` is a DOS-style shell (DIR/HELP/VER/CLS/TYPE/ECHO
plus TASKS/HEAP/UPTIME into the RTOS) running as an ordinary
FreeRTOS task, blocking on the UART RX queue the PLIC handler
fills. The file table mirrors the F00 DOS directory; only
README.TXT has contents in this image. This is **not** the full
32-program F00 DOS (that is the standalone `f64-dos-browser`
image): hosting those programs as tasks would need them rebuilt as
relocatable task images with a DOS-services shim over queues, which
is feasible but not done or claimed here.

## Build and test

```
./build.sh            # fetches pinned FreeRTOS-Kernel + lwIP if absent
./test/run_test.sh    # translator tests + native emulator transcript checks
node test/wasm_test.mjs   # same image in the browser-sim WASM emulator
```

Needs clang with the riscv64 target, `ld.lld`, python3, and the F64
emulator (`F64_EMU` overrides its path). Run manually:

```
f64-emu --image build/freertos-f64.bin --load 0x100000 \
        --max-steps 40M --uart-in $'DIR\rTASKS\r'
```

The image then sits in the DOS shell; the step budget is what stops
it (idle ticks keep firing, as an RTOS should).

## Layout

- `port/` — the F64 FreeRTOS port (portmacro.h, port.c, portASM.S)
- `app/` — demo/self-test, console, DOS shell, net test + lwIP
  config (`app/lwip/`), minimal freestanding headers, linker script
- `tools/rv2f64.py` — RV64→F64 instruction translator
- `test/` — translator unit tests, native + WASM harnesses
- `kernel/`, `lwip/` — fetched at pinned commits, not vendored
  (FreeRTOS MIT, lwIP BSD-3; licences in those trees)

Our code is MIT, same as the kernel.
