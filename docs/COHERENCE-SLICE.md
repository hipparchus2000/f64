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

## C1 status (22 Dec 2026)

C1 coherence point implemented simulation-grade in
rtl/coherence/: f64_coherence_pkg (MESI/transaction/port
contract), f64_l2_directory (present-mask directory,
round-robin arbitration, one transaction serialised to
completion, BusRd share/flush, BusRdX/BusUpgr invalidate-
then-grant, writeback/evict, AMO serialised at L2 returning
old value, reservation-clear pulse on invalidate-class
transactions, N_HARTS 2..8), tb_coherence self-checking
(SWMR after every op, MP/SB/LB transaction sequences,
LR/SC lock ping-pong, reservation lost on snoop, AMO
serialisation, directory conflict, 200-op pseudo-random
mix vs shadow memory, 8-hart parameterisation):
TB_COHERENCE PASS checks=1712 via tools/run_coherence_tb.py.

Honest limits: not yet wired into f64_core (L1s do not
speak the protocol; payload one 64-bit word slot per line,
widening at integration), litmus is transaction-sequence
level (core TSO store-buffer outcomes are C2), no MSHRs/
pipelining, no IPI/mailbox/boot release, TLB shootdown or
DMA coherence yet, backing store is a DRAM stand-in.
C2: extract memory port in f64_core behind this contract
with single-core gate byte-identical, MESI bits in L1
D-tags, I-cache invalidate on snoop, 2-core SoC + IPI.
No LUT/Fmax claim.


## C2 status (23 Dec 2026)

Implemented in the quad top + core (feature/coherence-c2):
MESI bits in D-tags, BusRd/BusRdX/BusUpgr blocking grants
from a direct-mapped directory fabric, snoop ack +
dirty-flush-land before grant, install-ack ownership hold,
speculative-request cancellation on flush, halted-hart
snoop service, reservation loss on invalidate, AMO
serialisation through ownership, DMA as directory
pseudo-hart (read share / write invalidate), MMIO stall
instead of drop.  Quad TB passes with no CACHE clean/
invalidate/fence in the handover path (checks=20,
cycles=1192).  The C1 L2 directory remains the contract
reference; the quad fabric is a simpler serialising
directory with the same guarantees for 4 harts + DMA.
Remaining: multi-hart golden diffing, memory wait states, no
LUT/Fmax claim.
