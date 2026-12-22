# F64 2-core coherence — first slice plan (draft 22 Dec 2026)

Basis: masterplan §7 (MESI snooping, shared L2 coherence point, TSO,
1x OOO + 1x in-order little, shoot 8 fallback 6/4, memory first).
Jeff sequence: counters -> single-core -> 2-core coherence -> replicate.

## Slice C1 (simulation only, no LUT/Fmax claim)
- Extract memory port interface from f64_core: req {addr, kind
  RFO/read/writeback, line data, id} / rsp {data, grant, invalidate}.
  Single-core behaviour byte-identical: gate 99/99 directed etc.
- Shared L2 model in TB/SoC: 256KiB, 8-way, inclusive of L1s,
  snoop filter = L2 directory bits per line (present-in-core mask).
- MESI states in L1 D-cache tags (2 bits/line): I/S/E/M.
  I-cache: S/I only, invalidate on snoop.
- Transactions: PrRd miss -> BusRd; PrWr miss -> BusRdX;
  PrWr hit S -> BusUpgr; evict M -> writeback; snoop BusRd on M -> flush+share;
  BusRdX/BusUpgr on S/E/M -> invalidate (+flush if M).
- LR/SC: reservation lost on snoop invalidate of reserved line.
  AMO: execute at L2 (serialised), return old value.
- IPI: mailbox MMIO per hart + software interrupt; hartid CSR.
  Boot: hart1 held reset, released by hart0 mailbox write.
- TLB shootdown: SFENCE.VMA + IPI handler flush (software protocol,
  RTL provides IPI + per-core SFENCE).
- DMA (blitter/inference/SD): through L2, coherent; document per device.

## Verification
- Litmus: MP, SB, LB, IRIW, lock handover vs TSO allowed outcomes.
- Invariants: SWMR, no stale read after invalidate ack, reservation
  progress under hammering, queue ping-pong integrity.
- Deterministic arbitration seed mode for repro.
- Single-core gate unchanged (99 directed/24 random/8 paging/8 SoC
  at #39 basis, +regressions since).

## Replication to 8 (fallback 6/4)
- Snooping scales to 8 in simulation; FPGA fit is the constraint
  (Tang Mega 138K PnR with Jeff decides). Directory only if >8 or
  measured snoop traffic offends.
- Little-core replication: same coherence port, N instances.
