# F64 Ethernet/IP stack simulation proof (29 Dec 2026)

Two emulated F64 devices, each running FreeRTOS + lwIP, talking over
a paced virtual wire through the real MAC driver and PLIC interrupt
path. Built per
the 29 Dec 2026 plan. It lives in the F64 repo at
`freertos/ethernet-sim-proof/`; the harness depends on the repo
emulator at `../emulator` relative to `freertos/`.

**Claim ceiling: proved in simulation between two emulated F64
devices.** Not hardware: no FPGA, no PHY, no line rate, no
DHCP/DNS, and no third-party-stack interoperability (both ends are
lwIP; a host-stack peer cross-check is phase 2).

## Result: all proof-matrix rows 1–7 pass

`./run.sh` builds both firmware images, runs the proof twice,
requires byte-identical evidence, verifies the pcap with an
independent Python reader, and records sha256 hashes. One run:
390 frames in the pcap, 11,860 harness rounds, 6.63 s simulated
time, master 10.45M / listener 7.04M instructions retired, ~1 s
wall clock per run on this VM. Full per-check detail in
`evidence/results.txt`; every frame and UART line in
`evidence/transcript.txt`; frames (incl. FCS, simulated
timestamps) in `evidence/wire.pcap` (committed base64-encoded as
`evidence/wire.pcap.b64`; `run.sh` regenerates `wire.pcap`, or
decode with `base64 -d evidence/wire.pcap.b64 > evidence/wire.pcap`); hashes in
`evidence/hashes.txt`.

| Row | Result |
|---|---|
| 1 MAC/driver RX | PASS — ARP request via PLIC source 7 (claims 1→2), listener rx 1→2, error/filter/overflow deltas 0; unicast ARP reply accepted by master (rx 1→2, filter delta 0) |
| 2 ARP | PASS resolve + cache = 02:00:00:64:00:01; PASS re-resolution after poisoning attempt. **Informational FAIL**: a wrong-MAC ARP reply is *not* rejected — lwIP follows RFC 826 and updates the existing cache entry. Observed standard behaviour, recorded, not treated as a bug |
| 3 ICMP | PASS echo ×3 across the wire, payload pattern intact; all 368 device-originated IP/ICMP/UDP/TCP checksums in the pcap valid (harness-checked; independent reader agrees) |
| 4 UDP | PASS echo 1/64/512/1472 B zero loss paced; burst of 8 unpaced replays: 1 accepted, overflow 0→7 exactly; UDP works after burst |
| 5 TCP | PASS SYN/SYN-ACK/ACK, 4 KiB and 64 KiB echo pattern-verified, FIN both directions each connection; one harness-dropped data frame recovered by retransmission (exactly 1 duplicate data segment, ~2.15 s simulated RTO) |
| 6 Faults | PASS bad FCS / runt / oversize each `rx_errors++` and undelivered; other-unicast `rx_filtered++`; broadcast accepted and answered; IP-checksum corruption accepted by MAC, dropped by lwIP (`ip_drop` 0→1), no reply; stack alive afterwards; link-down TX: `tx_errors++`, no frame on wire; link restored: TX works |
| 7 Soak | PASS 40×(UDP 512 echo + TCP 1024 echo) + 4×ICMP on a persistent TCP connection; missed RTOS ticks 0 both ends; heap delta 0 bytes both ends across soak, `mem.err` unchanged, pbuf pool back to 0 used (max 1 master / 2 listener); pcap reconciles exactly: 390 = 375 device TX + 15 harness-injected, and all 389 delivered frames classified exactly once by MAC counters (master rx/rxerr/filt/ovf 186/0/0/0, listener 192/3/1/7) |

Determinism: rerun pcap + transcript + results byte-identical
(`evidence/rerun/`, compared by `run.sh`).

## RX bug found and fixed (the point of the exercise)

The RX path had never been exercised, and it was broken. The driver
programmed `ETH_MAC_HI = 0x0001` for MAC bytes `00:01`, but the
register is byte-4 = LSB (DECISIONS #27; golden model and the Rust
BSP both do it that way), so the hardware filter was set for
`02:00:00:64:01:00` while lwIP used `02:00:00:64:00:01`. Broadcast
frames arrived fine; **every unicast frame was filtered**. First
run of this proof reproduced it exactly: listener answered the ARP
request, master filtered the reply (`filt` climbing), ARP resolve
timed out, nothing above ARP worked. That failing evidence is kept
in `evidence/repro-mac-hi-bug/`.

Fix: `ETH_MAC_HI = 0x0100` (in general `mac_last << 8`), applied in
`firmware/eth_net.c` here and in the original driver
`../app/net_test.c`. This harness is the
regression test: row 1/2 fail with the old value, pass with the
fix. The existing freertos test suite still passes after the
fix (15/15 PASS lines, `./test/run_test.sh`, 29 Dec 2026). The
emulator needed no changes: `eth_inject`, `eth_out`
and MMIO counter/status reads were sufficient for pacing.

## How it works

- `firmware/` — one codebase, two builds (`ROLE_MASTER` /
  listener). Driver is the freertos MAC driver parametrised by
  role: master 192.168.64.1 / 02:00:00:64:00:02, listener
  192.168.64.2 / 02:00:00:64:00:01. Listener runs UDP echo :7 and
  TCP echo :8 bound to the Ethernet address (not loopback). Master
  runs one test phase per UART command byte from the harness, so
  fault injection can be armed between phases. Firmware compiles
  with `-Werror`; kernel/lwIP/port/console/libc/linker/translator
  are reused from the parent `freertos/` tree unchanged.
- `harness/` — Rust, uses the repo emulator (`../../../emulator`) as a library.
  Steps both CPUs in deterministic slices synchronised on simulated
  time (mtime quantum 2000 = 0.2 tick; synchronising on mtime, not
  instruction count, stops an idle device's WFI fast-forward racing
  its clock ahead of the peer). Drains `eth_out` into per-peer
  queues, injects at most one frame per round and only when the
  peer's single RX slot is free (paced wire). Records every frame
  to pcap with simulated timestamps, validates checksums, injects
  faults (drop, bad FCS, runt, oversize, other-unicast, broadcast
  replay, IP-checksum corruption, burst, link-down, wrong-MAC ARP),
  and asserts MAC-counter reconciliation.
- `tools/verify_pcap.py` — independent pcap reader: structure,
  monotonic timestamps, protocol counts, FCS (388 ok / 2 bad = the
  two fault frames), IP checksums.

## Gaps / not claimed

- Wrong-MAC ARP poisoning is accepted by lwIP (RFC 826 cache
  update) — see row 2. Re-resolution restores the correct entry.
- Both ends are the same stack (lwIP): a shared misunderstanding
  would not be caught. Host-stack peer cross-check is phase 2, as
  are DHCP/DNS.
- Emulator MAC semantics are the golden model's; RTL MAC/PHY/Tang
  fit untouched by this proof. Simulated time is mtime-based;
  throughput/latency numbers are not hardware predictions.
- TCP ISNs repeat across connections (lwIP ISN from the fixed-seed
  rand); harmless here, noted because duplicate-segment detection
  must key on ports as well as sequence numbers.

## Claim wording (simulation ceiling)

"F64 Ethernet proved in simulation: two emulated F64 devices, each
running FreeRTOS + lwIP, exchanged ARP, ICMP, UDP and TCP over a
virtual wire through the real MAC driver and interrupt path, pcap
recorded, fault injection included. Not yet run on FPGA hardware;
PHY and board integration remain."
