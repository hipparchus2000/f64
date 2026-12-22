# F64 width study: 3-wide and 4-wide vs replicating the 2-wide core

Design note only, 22 Dec 2026. No RTL change and no decision change is
made or implied by this document. It exists so Jeff can decide, with
numbers and their basis labelled, whether a wider single core is ever
worth doing, and if so when, against the standing plan: counters ->
single-core improvements -> 2-core coherence -> replicate the 2-wide
core, shooting for 8 cores with fallback to 6 or 4
(`docs/COHERENCE-SLICE.md`).

**Labelling convention.** Anything measured in simulation is marked
*measured* with its source. Everything about a 3- or 4-wide machine is
an *estimate*: there is no such RTL, no synthesis netlist for the
current core, no LUT/FF/BRAM count and no Fmax (`rtl/SYNTHESIS.md`).
Area and IPC figures below are scaling estimates derived from port,
comparator and scan counts in the current RTL, not synthesis results.

## Recommendation up front

**Do not widen now. Keep the 2-wide core, do 2-core coherence and the
Tang Mega 138K place-and-route first, and add width-occupancy
measurement. Revisit 3-wide only if the decision gate in the last
section passes. 4-wide is not recommended on present evidence.**

Reasons in one paragraph: the measured kernels show the current core
is width-bound only on independent simple-ALU/multiply streams. Loads
are capped by the single D-cache read port, divide/FP/vector by the
shared slow unit, branches/stores/FP by lane A alone, and general code
measured earlier ran at IPC 1.2-1.37, well under the 2-wide ceiling.
Widening therefore buys an estimated 5-15% IPC on general code at
3-wide and 8-25% at 4-wide (*estimates*, §9), before any Fmax loss,
while multiplying exactly the structures that already dominate
synthesis difficulty in this design (ROB-as-rename operand capture,
IQ wakeup broadcast, oldest-ready select, and the single-cycle
phase chain of one clocked process). The same area spent on
replicated 2-wide cores buys near-linear throughput on parallel work
and is the standing plan; widening every replicated core would
multiply its cost by the core count and put the 8-core Tang Mega fit
at risk before we even know whether one 2-wide core fits.

## 1. Basis: the current 2-wide core

From `rtl/f64_core.vhd`, `docs/ARCHITECTURE.md` and DECISIONS
#36-#41:

| Structure | Current |
|---|---|
| Fetch | 2/cycle into an 8-entry fetch queue; fixed 32-bit instructions, no compressed subset; 64-entry BTB + 512-entry gshare (9-bit GHR); fetch stops after a predicted-taken transfer, a serialising instruction or a fetch fault |
| Rename/dispatch | 2/cycle, in program order; three RATs (GPR 32, FP/vector 32, mask 8) mapping to ROB tags; ROB-as-rename, architectural files written only at commit |
| ROB | 96 entries, each carrying PC, instruction, 128-bit result, predicted-next PC, trap state, memory state, serial operands (roughly 600+ bits/entry by field count, *arithmetic from the record definition*) |
| Issue queue | 32 entries, unified; up to 4 sources/entry (3 x 128-bit values + 16-bit mask), each with ready bit and ROB tag; operand values captured at dispatch or on wakeup broadcast |
| Issue | 2/cycle, oldest-ready: lane A full (ALU, load, store, branch/jump, FP, vector, slow-unit ops), lane B simple ALU + integer multiply (#41); div/rem, FP, vector, loads, stores, branches are lane-A only |
| LSQ | 32 entries; loads bypass older stores once store addresses are known, store-to-load forwarding merges over D-cache data, stores write memory only at commit |
| Commit | 2/cycle in order; precise traps/interrupts at the head; serialising instructions (CSR/SYSTEM/CACHE/FENCE.I, LR/SC/AMO atomics), MMIO accesses and traps commit alone; at most one store commits per cycle (single D-cache RAM write port, read-modify-write through the single read port) |
| Caches | Split 8 KiB I/D, 128 sets x 2 ways x 32-byte lines; D-cache data is a synchronous RAM with one arbitrated read port (walker / serial head / load / store-commit / dirty-victim) and one write port (#37); load-read lookahead sustains 1 hitting load/cycle (#40); one blocking fill/writeback FSM, no miss-under-miss, no MSHRs |
| Slow unit | One shared iterative unit: integer div/rem (radix-4, #39), FP div/sqrt, scalar FP via a synthetic vector lane, vector ops lane-serial (16 cycles) (#36) |
| Broadcast | Result wakeup queued (4-deep) and applied once per cycle after execute; dependents issue the next cycle (1-cycle execute latency, no same-cycle bypass chain) |
| Structure style | One clocked process, state in variable arrays (registers + muxes, not inferred BRAM except cache data RAMs); each cycle runs phases commit -> issue/execute -> broadcast -> load-prefetch -> dispatch -> fetch combinationally in sequence |

Two facts in that table drive everything below:

1. **ROB-as-rename with capture-at-dispatch.** There is no physical
   register file with a free list. A source operand is captured at
   dispatch from the architectural file (32-entry mux), from a
   completed ROB entry (96-entry, 128-bit mux), or waits in the IQ
   on a ROB tag and captures the broadcast value. Every dispatch
   slot therefore needs wide read ports into both the architectural
   files and the ROB, and every IQ entry stores full operand values.
2. **The phase chain is one combinational path.** Commit, select,
   execute (including cache lookup, LSQ forwarding scan, multiply),
   broadcast apply (full IQ scan), load-prefetch scan, rename/
   dispatch capture and fetch prediction all happen in one clock
   cycle, in that order, written as sequential variable loops. The
   loops are unrolled by synthesis; their iterations are
   *serially dependent* through variables (RAT contents, fetch-queue
   count, ROB head/tail/count, GHR, next fetch PC). Naively changing
   a loop bound from 2 to 3 or 4 does not create balanced parallel
   hardware; it lengthens a serial combinational chain. Any widening
   is therefore a refactor to parallel group logic (and probably to
   registered pipeline boundaries), not a parameter change.

## 2. Measured evidence: where the 2-wide core actually binds

From the #38 counters and the kernel slices #39-#41 (*measured*,
simulation, zero-latency testbench RAM):

| Kernel | Measured result | Binding limit |
|---|---|---|
| Independent ALU loop | 3,048 cycles, no structural stalls (#39) | Width ceiling: fetch/dispatch/issue/commit at 2 |
| Independent MUL, 8 MUL + ADDI + BLT per iteration | 2,349 cycles with MUL on lane A only -> 1,329 cycles (5 cycles/iteration, the 2-wide floor for 10 instructions) after lane-B multiply (#41) | Was lane-A-only multiply; now width ceiling, MUL at 2/cycle |
| Load stream, 8 LD + ADDI + BLT per iteration, 2,048 loads | 4,407 -> 2,365 cycles after the load-read lookahead (#40); 0.87 loads/cycle overall, 8 load consumes + 1 branch = 9 cycles/iteration steady-state; `perf_iq_full` 0, 4 D-cache misses | Single D-cache read port (1 load/cycle) and branch sharing lane A. Not width |
| DIV/REM loop | 25,653 -> 12,853 cycles after radix-4 divider (#39); `perf_slow_busy` 12,800 of 12,853 | Shared slow unit. Not width |
| Branchy kernel | 8,068 cycles, 7 mispredicts (#39) | Not mispredict-bound in this kernel; no width conclusion available from the recorded numbers |
| General programs (hello/fib/hangman, earlier Stage 3 measurement, `rtl/README.md`) | IPC 1.20-1.37 | Below the 2-wide ceiling: dependencies, branches, loads, serialising ops. Predates #36-#41, so treat as indicative, not current |

The pattern is consistent: **width binds only when the instruction
mix is almost all independent simple ALU/multiply.** Every other
measured limit is a single shared resource (D-cache port, slow unit,
lane A) that extra simple lanes do not duplicate. There is no
profile of LenaOS running on F64 in the repository, and no counter
today that measures how often dispatch/issue/commit actually fill
both slots on general code (the #38 counters measure full-structure
stalls, misses, mispredicts, fetch bubbles and slow-unit busy, not
slot occupancy). That missing measurement is part of the decision
gate (§12).

## 3. The options, defined precisely

"Wider" can mean two very different machines. Conflating them is how
width studies go wrong, so they are separated here.

**Option W3 / W4, width-only (the only incremental option).**
Fetch, dispatch, issue and commit widen to 3 or 4. Lane A stays the
only full lane. Lanes B/C/D are simple-ALU lanes like today's lane B
(simple ALU, shifts, LUI/AUIPC/LI20, ADDIW, ALU_R3, optionally
multiply). Loads, stores, branches, jumps, FP, vector and slow-unit
ops still issue at most 1/cycle on lane A. One D-cache read port, one
store commit/cycle, one slow unit, one branch/cycle. ROB/IQ/LSQ
sizes either unchanged (96/32/32) or scaled proportionally
(144/48/48 at 3-wide, 192/64/64 at 4-wide) to preserve the same
time-window of in-flight instructions; both sizings are costed in §8.

**Option W4-balanced (a redesign, not an increment).** In addition
to width, duplicate the lane-A resources that actually cap general
code: a second load port (banked or replicated D-cache, second
D-TLB/PMP lookup, second forwarding scan), a second branch lane
(second predictor update port, oldest-mispredict priority), possibly
a second store path. This is comparable in size and verification
risk to the coherence slice, and it still leaves the slow unit,
store commit and miss FSM single. It is analysed only to show where
the ceilings move; it is not recommended as a single step.

**Option R, replicate (standing plan).** Keep the 2-wide core,
prove 2-core coherence (MESI snooping, shared L2 coherence point,
TSO), then replicate to 8 cores, fallback 6/4 if Tang Mega fit or
memory bandwidth says so (`docs/COHERENCE-SLICE.md`).

A hybrid worth naming: **one wider core plus replicated 2-wide
cores** (e.g. 1x W3 + 7x W2) spends the width cost once, where
single-thread latency matters, instead of eight times. It complicates
the coherence story slightly (heterogeneous L1 behaviour is fine;
the coherence port is the same) and the verification story (two core
variants to keep correct). It is the only form of widening that does
not directly trade against core count, and it is noted in the gate.

## 4. Ceilings that width-only does not move

For an instruction mix with fraction `a` of lane-A-only instructions
(loads, stores, branches, jumps, FP, vector, slow-unit ops), IPC is
capped at `1/a` no matter how wide fetch/dispatch/commit become,
because lane A retires at most one such instruction per cycle
(*arithmetic, not estimate*):

| Lane-A-only fraction `a` | IPC ceiling, any width |
|---|---|
| 0.25 | 4.0 |
| 0.33 | 3.0 |
| 0.40 | 2.5 |
| 0.50 | 2.0 (no gain over today) |

Loads alone are commonly a fifth to a third of integer code, before
stores and branches are counted, so a realistic general-code mix
sits in the middle rows: 3-wide is near the lane-A ceiling and
4-wide is past it. The load-stream kernel is the extreme case
(`a` = 9/10 counting the branch): width-only gain is zero, because
8 load consumes and 1 branch already serialise on lane A and the
D-cache port. The DIV kernel is the other extreme: gain zero, the
slow unit is busy 99.6% of cycles (*measured*, #39). Store-heavy
code is capped separately at 1 store commit/cycle by the D-cache
write port, and serialising instructions still drain the machine
(fetch and dispatch stop behind them, they execute at the commit
head) at any width. A cache miss still blocks the memory port with
no miss-under-miss; a wider core only fills the ROB faster behind
the miss and then stalls in the same place.

Dependent chains are also width-immune: with 1-cycle execute latency
and next-cycle wakeup, a chain of dependent ALU ops issues 1/cycle
at any width. Sustaining more would need same-cycle bypass into
execute inputs plus speculative wakeup-select, which is the classic
hard timing loop in wide OOO design and is explicitly not proposed
here.

## 5. Subsystem-by-subsystem scaling

### 5.1 Fetch and decode

Today fetch is a sequential loop: per instruction, translate
(I-TLB, 16-entry fully associative), PMP-check (8 regions, both
endpoints), I-cache tag lookup (2 ways), extract 32 bits from the
256-bit line by shift, decode op/branch/serial, BTB lookup
(64-entry) and gshare PHT lookup (512-entry), update the speculative
GHR, and stop if predicted-taken/serial/fault. The next PC depends
on this instruction's prediction, so the W iterations form a serial
chain of W x (TLB + PMP + cache + predict) combinational delays if
the loop is merely re-bounded. That is the single worst scaling
trap in the current code style.

A real W-wide fetch is a block fetch, and it is a redesign:

- One I-cache line read supplies up to 8 instructions (32-byte
  line), so raw I-cache bandwidth is not the problem. The fetch
  group must be aligned to a W-instruction block (discarding
  instructions before a branch target in the first group) or the
  design needs dual-line read / a next-line buffer, because an
  unaligned W-group crosses a line boundary with probability
  roughly (W-1)/8 for a uniform start offset (*arithmetic*):
  1/8 at W2, 2/8 at W3, 3/8 at W4.
- Translation and PMP checks collapse to once per block, plus a
  page-crossing check (4 KiB) and PMP-region-boundary check; a
  fault truncates the group at the faulting instruction, which must
  be identified by position.
- Prediction becomes W parallel BTB/PHT lookups, with the GHR
  speculation chained across the conditional branches inside the
  block: branch *i*'s PHT index depends on the predicted outcomes
  of branches before it in the same block. With up to W branches
  per block this is a small but serial dependence, or it needs
  speculative GHR variants. Fetch still stops after the first
  predicted-taken transfer, so average fetch bandwidth is capped by
  taken-branch spacing: a taken branch every N instructions caps
  fetch at roughly N instructions per cycle in the cycle it is
  fetched, whatever W is, unless fetch continues past predicted
  branches into a deeper queue with multiple predicted blocks in
  flight (a bigger predictor/fetch redesign).
- Decode (op, dest kind, source kinds, serial/branch/load/store
  classification) replicates W times. It is combinational and
  modest per copy, but it feeds rename, so its delay adds to the
  rename chain.
- The 8-entry fetch queue is only 4 cycles of buffer at W2, 2.7 at
  W3 and 2 at W4 (*arithmetic*). It is implemented as a shift
  register (pop = shift all entries), so W pops per cycle chain W
  shifts of ~235-bit entries (field count). A wider design needs a circular queue
  with head/tail pointers and probably 16-24 entries (*estimate*)
  to decouple fetch from dispatch across taken branches and
  dispatch stalls.

### 5.2 Rename and dispatch ports

Dispatch is where ROB-as-rename costs ports. Per dispatched
instruction, up to 4 sources each need: RAT read (which of three
RATs depends on source kind), then either an architectural-file read
(GPR 32x64, vector 32x128, mask 8x16) or a ROB-result read
(96-entry 128-bit mux) or a tag wait. Worst-case source slots per
cycle:

| Width | Source slots/cycle | Of which 128-bit | RAT writes/cycle | ROB allocations/cycle |
|---|---|---|---|---|
| 2 (today) | 8 | 6 | 2 | 2 |
| 3 | 12 | 9 | 3 | 3 |
| 4 | 16 | 12 | 4 | 4 |

Typical integer instructions use 2 GPR sources, so the typical port
count is lower than the worst case, but the hardware must be built
for the worst case (vector ops use 3 wide sources + mask). DECISIONS
#36 already spent a slice reducing dispatch capture to one read port
per source slot; widening multiplies that port count by W/2.

Intra-group dependences are the new logic. Within one dispatch
group, a younger instruction's source may be written by an older
instruction in the same group (must capture that ROB tag, not the
stale RAT entry), and multiple instructions may write the same
register (youngest RAT write wins; older writers still commit in
order and must not clear the RAT). Today the sequential loop gets
all of this for free from variable-update order. In parallel
hardware it needs source-vs-earlier-dest comparisons:
W(W-1)/2 instruction pairs (1 at W2, 3 at W3, 6 at W4), each across
up to 4 sources and 3 register classes, feeding capture muxes. The
comparator count is small; the routing into every capture mux is
the cost.

Allocation also parallelises: free-IQ and free-LSQ search is today a
linear scan per dispatched instruction (32 entries each, chained).
W-wide dispatch needs W distinct free slots per structure per cycle
(priority encoders with masking, or free lists), ROB tail/count
arithmetic for W allocations, sequence numbers for W instructions,
and partial-group handling: if only 1 of 3 slots can dispatch
(ROB/IQ/LSQ nearly full, serial instruction mid-group, capture stall
on a serial operand), the fetch queue must pop exactly the
dispatched prefix and retry the rest next cycle. Every truncation
reason must work at every group position.

### 5.3 RAT, ROB and register-file ports

The RATs themselves are small (72 entries total) and scale fine;
their read ports (per source slot) and write ports (W dispatch
writes + W commit releases, with same-register priority) are the
cost, as above. Mispredict recovery rebuilds the RAT by scanning
the surviving ROB oldest-to-youngest; that scan is 96 iterations of
serial variable updates today and does not get wider, but it is
already a long combinational path that a pipelined redesign would
have to register or checkpoint.

The ROB is the port bottleneck of the whole design, because values
live in it:

- **Write ports:** W result writes/cycle (128-bit each) into a
  96-entry array, plus done/trap/flags updates, plus W allocation
  writes at dispatch. Write decode is 96 x W enables.
- **Read ports:** W commit reads (head, head+1, ... each a 96:1 mux
  of a ~600-bit entry), W execute reads (the issuing instruction's
  ROB entry), up to 4W dispatch-capture result reads, plus the
  issue-select scan reading fields (instruction, is_load, is_store,
  seq) of the ROB entry behind every one of the 32 IQ entries, plus
  flush/rebuild scans. Select's 32 ROB reads already exist today;
  widening adds execute/commit/capture ports on top.
- **Architectural files:** W commit writes/cycle into each file in
  the worst case (all W committing instructions write GPRs, or all
  write vector regs), with same-register youngest-wins priority,
  on top of the dispatch-capture read ports. These are register
  arrays with mux trees, not multiport BRAM; port count translates
  directly into mux area and routing.

This is the structural reason width is expensive here specifically:
a physical-register-file design pays for width in PRF ports too, but
it does not also need a 96-entry 128-bit result read per source slot
at dispatch, nor W wide ROB-entry reads at commit. If width were
ever pursued seriously, moving values out of the ROB into a PRF
with free list and retirement RAT would be on the table — and that
is a rename redesign that gives up the precise-recovery simplicity
ROB-as-rename was chosen for (`rtl/README.md`). It should not be
undertaken as a side effect of a width increment.

### 5.4 IQ wakeup and select

Wakeup is a broadcast-and-compare network: every result broadcast
(tag + 128-bit value) is compared against every waiting source tag
in the IQ, and matching sources capture the value. Tag-comparator
counts (*arithmetic* from IQ size x 4 sources x broadcasts):

| Configuration | Broadcasts/cycle (issue only) | Tag comparators | Incl. slow-unit + MMIO completions |
|---|---|---|---|
| W2, IQ 32 (today) | 2 | 256 | 4 broadcasts, 512 comparators (queue is 4-deep today) |
| W3, IQ 32 | 3 | 384 | 5 broadcasts, 640 |
| W4, IQ 32 | 4 | 512 | 6 broadcasts, 768 |
| W3, IQ 48 (proportional) | 3 | 576 | 5 broadcasts, 960 |
| W4, IQ 64 (proportional) | 4 | 1,024 | 6 broadcasts, 1,536 |

The comparators are 7-bit and cheap individually; the expensive
part is the value network: W buses of 128 bits routed to all 32-64
IQ entries, each source value register (3 x 128 bits per entry)
selecting among W broadcast values. Routing congestion, not gate
count, is the expected timing limiter (*qualitative estimate*).
Stub profiling in #36 already found wakeup replication one of the
two largest synthesis-memory contributors at W2; that was before
any widening.

Select is oldest-ready per lane class. Today it is a 32-entry scan
with 12-bit sequence compares, eligibility decode per entry
(is_simple_alu on the ROB instruction), and, for ready loads/stores,
an inner scan of the 32-entry LSQ (older-store address known /
paging rules) — up to 32x32 sequence comparisons in the worst case
in one cycle. W-wide select needs the W oldest ready entries
partitioned by class (1 full + W-1 simple, with simple ops allowed
to spill onto lane A when no full-lane work is ready, as today).
Naive repeated scanning is W x 32 sequence compares (64/96/128 at
W2/W3/W4 with IQ 32; 64/144/256 with proportional IQ), chained if
written as sequential loops, plus exclusion of already-selected
entries and the D-cache load-grant priority override (#40: a load
holding the read grant must issue first). The load-grant override
and the slow-unit-busy exclusion must interact correctly with W
selections, not 2. An age-matrix select (IQ^2 bits) is the textbook
alternative; at IQ 64 that is 4,096 age bits updated by W dispatches
per cycle, which trades scan delay for update routing.

### 5.5 Broadcast queue and bypass

The broadcast queue is 4-deep today because a cycle can produce
lane-A, lane-B, slow-unit and MMIO-load completions. At width W the
worst case is W lane completions + slow + MMIO = W+2, so the queue
must grow to 5 (W3) or 6 (W4), or wakeups must be arbitrated and
delayed, which adds a cycle of dependent-issue latency exactly when
the machine is busiest. Growing the queue grows the comparator and
value-mux counts in §5.4 by the same factor. There is no same-cycle
execute-to-execute bypass today and none is proposed: dependents
issue next cycle at any width (§4). The "bypass network" of this
design *is* the broadcast value network plus dispatch capture, and
both scale with W.

### 5.6 Execute lanes

Each extra simple lane is a 64-bit ALU with shifts/rotates, CLZ/
CTZ/POPCNT, MIN/MAX and the immediate/LUI/AUIPC paths, plus
optionally a 64x64 multiplier (128-bit products for the H forms).
The multiplier is the expensive part: #41 already added a second
one and flagged it as exactly what Tang Mega PnR must judge, with a
MUL-only fallback if it does not fit the clock. A third and fourth
multiplier buy throughput only on multiply-dense independent code,
which is already at 2/cycle; the cheaper W3 shape is lane C simple
*without* multiply (MUL stays 2/cycle, ALU goes to 3/cycle), adding
the multiplier only if measurement shows multiply saturation. Lane
A (FP datapath, vector lane, slow unit, load/store address and
forwarding, branch) is unchanged in width-only options and remains
the longest execute path.

### 5.7 LSQ and cache ports

Width-only changes nothing here, which is precisely the problem for
memory-bound code:

- D-cache: one synchronous read port, arbitrated among five
  clients, one write port. Hitting loads sustain 1/cycle only
  because of the #40 lookahead; store commit needs the read port
  for read-modify-write and the write port, so loads and store
  commits contend for the same port in adjacent cycles. A second
  load port means banked cache (conflicts when both loads hit the
  same bank), replicated data RAM (two copies, writes to both,
  tag arrays duplicated), or a wider read with same-line dual
  extraction (helps only when both loads share a 32-byte line).
  Each also needs a second D-TLB lookup (16-entry fully
  associative), second PMP check, second store-forwarding scan
  (32 LSQ entries x 128-bit byte merge), and a miss path that can
  have two loads outstanding — i.e. MSHRs, which do not exist yet.
  That bundle is the W4-balanced redesign, not a width increment.
- LSQ: dispatch allocates up to W entries/cycle (worst case all
  loads/stores), execute writes address/data for lane-A memory ops
  only (1/cycle), commit releases up to W. Load readiness and
  forwarding scans are O(LSQ) per load; proportional LSQ growth
  (48/64) lengthens both scans and the select inner loop (§5.4).
- I-cache: one line read per fetch block (§5.1); fill FSM shared
  with D-side, blocking, 8 beats I-fill / 4 beats D-fill or
  writeback. Wider fetch empties the fetch queue faster after a
  miss but does not shorten the miss.
- TLBs: I-TLB once per fetch block (better than today), D-TLB once
  per load/store execute (unchanged at 1/cycle lane A). Page walks
  read PTEs through the D-cache port and serialise against loads;
  unchanged by width, but a wider core reaches the walk stall with
  more instructions in flight.

### 5.8 Commit

Commit widens to W consecutive ROB heads, with truncation rules that
already exist at W2 and must now work at every position: trap,
serialising instruction, MMIO access and store-miss stall commit;
at most one store commits per cycle (write port), so a group
containing two stores commits only up to the first store plus that
store; MMIO completion commits alone and suppresses the rest of the
cycle (SoC side-effect ordering). Consequences: commit width W is
only realised by groups of plain ALU/load/FP instructions; store-
dense or serial-dense code sees effective commit width near 1-2
regardless. Commit also drives W architectural-file writes, W RAT
releases (tag compare per RAT, same-register priority), W LSQ
releases, instret += up to W, FP flag/FS/VS dirty updates OR-ed
across the group, and the commit-trace ports, which are 2 slots
today and must widen to W slots in the core, testbench and harness
(a verification-surface change, §11). Interrupt sampling at the
commit boundary must define which head of a W-group is the
interrupt point (the oldest uncommitted instruction, as today, but
now with W-1 younger instructions also ready to commit in the same
cycle that must *not* commit).

### 5.9 Branch prediction and fetch bandwidth

Predictor state (64 BTB, 512 PHT, 9-bit GHR) does not need to grow
for width, but its ports do: W BTB+PHT lookups per fetch block
(§5.1), GHR speculation chained within the block, and pred_next/
pred_ghr stored per ROB entry as today. Predictor *update* stays
1/cycle in width-only options because branches issue only on lane
A; a second branch lane (balanced option) needs a second update
port, same-index write priority, and oldest-mispredict-wins flush
arbitration when two branches resolve in one cycle. Mispredict
cost grows with width in one specific way: the flush discards up to
a full ROB of wrong-path work either way, but a wider front end
refills the ROB faster, so the *fraction* of cycles spent on
wrong-path fetch/dispatch rises if mispredict rate per instruction
is unchanged (*qualitative estimate*). There is still no
return-address stack; JALR returns predict through the BTB. If
single-thread performance is the goal, predictor improvements
(RAS, larger BTB) and fetch-block redesign are prerequisites for
width to pay, not alternatives to it — a 4-wide fetch that stops at
every taken branch and mispredicts returns will rarely deliver
4 instructions/cycle to dispatch.

## 6. Window size: same structures vs proportional

Keeping ROB 96 / IQ 32 / LSQ 32 while widening shrinks the
in-flight window measured in cycles: the ROB holds 48 cycles of
dispatch at W2, 32 at W3, 24 at W4 (*arithmetic*). Latency hiding
(cache miss, slow unit, dependent chain at the head) is bounded by
window-in-cycles once dispatch is width-saturated, so same-size
widening gives back part of its gain on any code with stalls: the
machine reaches ROB-full sooner behind a miss or a DIV. Scaling
structures proportionally (ROB 144/192, IQ 48/64, LSQ 48/64)
preserves the window but squares the wakeup/select costs (§5.4:
comparators go 512 -> 960 -> 1,536 including ancillary broadcasts)
and grows ROB storage from ~96 to ~192 entries of ~600 bits
(*arithmetic from field counts*), all in registers and muxes until
the synchronous-RAM decomposition of ROB/IQ/LSQ is done. Neither
sizing is free; same-size is the only sane first step if width is
ever tried, accepting the smaller window.

## 7. What does not scale, and why that matters

For balance: the slow unit, FP/vector datapath, cache data RAMs,
fill FSM, walker, SoC, inference accelerator and blitter are all
fixed cost that width does not multiply. On a whole-SoC basis the
percentage area growth from widening is therefore smaller than the
core-only figures in §8. But those fixed blocks are also the
measured bottlenecks for DIV/FP/vector/memory code, so their
fixedness caps the gain at the same time as it dilutes the cost.
Width is a bet that the workload is simple-ALU-bound; the measured
evidence (§2) says only synthetic ALU/MUL kernels are.

## 8. Area and timing risk (estimates)

No baseline LUT/FF count or Fmax exists for the current core
(`rtl/SYNTHESIS.md`: GHDL `--synth` netlist not completed, ROB/IQ/
LSQ/tag arrays still variable arrays, Gowin PnR for the Tang Mega
138K needs Jeff). All figures here are therefore *relative scaling
estimates* for core logic and routing, derived from the port/
comparator/scan counts in §5, excluding cache data RAM, slow unit,
FP/vector lane and SoC:

| Option | Core logic/routing vs W2 (*estimate*) | Main contributors |
|---|---|---|
| W3, same ROB/IQ/LSQ, lane C simple, no 3rd multiplier | +35-60% | Fetch block + circular FQ, parallel rename/capture ports (12 source slots), wakeup comparators 512->640 and 3-wide value broadcast, select 2->3 oldest, commit 3-wide with truncation, extra ALU lane |
| W3, proportional ROB 144/IQ 48/LSQ 48 | +60-100% | Above, plus wakeup comparators ->960, select scans, ROB storage/ports at 144 entries |
| W4, same structures, lanes C/D simple | +70-120% | 16 source slots, comparators ->768, 4-wide broadcast routing, 6 intra-group dependence pairs, commit/fetch group logic |
| W4, proportional ROB 192/IQ 64/LSQ 64 | +110-190% | Comparators ->1,536, age/select at IQ 64, ROB 192 entries; routing congestion likely dominates |
| W4-balanced (2nd load port + 2nd branch) | Above W4 figures, plus a second D-cache lookup/forwarding/TLB path and MSHRs | Effectively a second memory pipeline; not estimated as a percentage because it changes the memory system design |

Timing risk is **high** for all widened options, for a structural
reason: the current design's critical path is already the whole
phase chain in one cycle (commit -> select scan -> execute ->
broadcast apply scan -> dispatch capture -> fetch predict), written
as serially-dependent loops. Widening lengthens every scan and mux
tree in that chain and adds routing congestion from W broadcast
buses and 4W capture muxes. Realistically, widening forces the
pipelining refactor that synthesis already needs (registered
boundaries between select/execute, wakeup, dispatch and fetch;
synchronous-RAM ROB/IQ/LSQ or a PRF), and that refactor changes
hit latency, wakeup latency and cycle counts everywhere. Doing the
pipelining refactor *and* widening in one step would make
regressions unattributable; doing pipelining first at W2, measuring
Fmax on the Tang Mega, and only then deciding on width is the
sequence that keeps each step verifiable.

Break-even arithmetic (*arithmetic*): if widening gains G% IPC, an
Fmax loss of more than G/(1+G) wipes it out. For the general-code
estimates in §9, W3 (+5-15% IPC) tolerates only a 5-13% Fmax loss;
W4 (+8-25%) tolerates 7-20%. On an FPGA, where routing congestion
from broadcast/capture networks is exactly what eats Fmax, that is
a thin margin.

## 9. Expected IPC gain (estimates)

Model: if a fraction `f` of cycles is width-bound at W2 (dispatch/
issue/commit saturated with ready simple work), widening to W cuts
those cycles by up to a factor 2/W, giving overall speedup
`1 / ((1-f) + f*2/W)`, before lane-A ceilings (§4), window shrinkage
(§6) and Fmax loss (§8) are applied (*arithmetic*):

| Width-bound fraction `f` | W3 speedup | W4 speedup |
|---|---|---|
| 0.25 | 1.09x | 1.14x |
| 0.40 | 1.15x | 1.25x |
| 0.50 | 1.20x | 1.33x |
| 0.75 | 1.33x | 1.60x |
| 1.00 (pure ALU/MUL kernel) | 1.50x | 2.00x |

Applying the measured ceilings per workload class (*estimates*,
Fmax assumed unchanged, width-only option, same ROB/IQ/LSQ):

| Workload | W3 IPC gain (*estimate*) | W4 IPC gain (*estimate*) | Why |
|---|---|---|---|
| Independent ALU/MUL kernels (measured at ceiling) | +25-45% | +50-85% | Kernel loop branch and fetch truncation eat part of the ideal 1.5x/2x; the 10-instruction MUL loop body has a 4-cycle floor at W3 and 3 at W4 vs 5 today (*arithmetic*), approaching ideal only with longer unrolled bodies. Lane C without multiply caps MUL at 2/cycle, so MUL-kernel gain needs the 3rd multiplier |
| General integer code (hello/fib/hangman class, IPC 1.2-1.37 measured earlier) | +5-15% | +8-25% | Not at ceiling today; dependencies, branches, loads and lane-A fraction cap gains (§4). Upper end needs fetch-block + predictor work (§5.9) |
| Load-stream / memory-bound | 0-3% | 0-3% | 1 load/cycle D-cache port and branch on lane A (§2). Gain requires the balanced redesign (2nd load port + MSHRs), not width |
| DIV/FP/vector/slow-unit bound | ~0% | ~0% | Slow unit busy ~100% of cycles in the DIV kernel (*measured*); wider dispatch only fills the IQ faster |
| Store-heavy | 0-5% | 0-8% | 1 store commit/cycle; commit groups truncate at the second store |
| Serial/CSR/MMIO-heavy (trap handlers, drivers) | ~0% | ~0% | Serialising ops drain the machine at any width |
| LenaOS desktop/browser on F64 | Unknown; +5-20% at W3, +10-30% at W4 as an upper-bound guess | — | No LenaOS-on-F64 profile exists. Browser/desktop mixes are branch/load/serial heavy, which argues for the low end; this row is a placeholder for measurement, not evidence |

The honest summary: width pays in proportion to how synthetic the
workload is. On the workloads F64 is being built for (LenaOS
desktop/browser, inference offloaded to the accelerator), the
expected gain is single-digit to low-double-digit percent at W3,
with Fmax risk of the same order.

## 10. Wider core vs replicating 2-wide cores to 8 (fallback 6/4)

| Axis | Widen one core (W3/W4) | Replicate W2 cores (8, fallback 6/4) |
|---|---|---|
| Single-thread latency | Improves by the §9 estimates (+5-15% / +8-25% general code). The only option that helps a lone thread: boot, UI main thread, serial code | Unchanged per core; can worsen slightly under shared L2/DDR contention |
| Parallel throughput | Same factor as single-thread (one core) | Up to ~8x / 6x / 4x single-core throughput on parallel work, minus coherence traffic, L2/DDR bandwidth sharing and serial fraction (Amdahl). Background/inference/UI separation improves responsiveness even when total throughput is bandwidth-capped |
| Area | +35-60% (W3) or +70-120% (W4) core logic per core (*estimates*, §8). If every replicated core is widened, multiply by core count | Linear in core count for core+L1+TLB+predictor; shared L2, SoC, DDR, display, accelerator and blitter amortised. Each core brings 2 multipliers, a slow unit, FP/vector lane and 16 KiB of L1 |
| Fixed-area trade (*illustrative estimate*) | At W3 ~1.5x core area, an 8-core area budget holds ~5 W3 cores; at W4 ~2x, ~4 W4 cores (shared SoC excluded, mid-range §8 factors). Widening all cores trades core count for per-core IPC at roughly even throughput and worse parallel scaling | 8x W2 maximises throughput per area on parallel work; fallback 6/4 is already the agreed relief valve if fit/bandwidth fails |
| Memory system | Unchanged demand per core, but a wider core generates misses/loads faster in bursts; single miss FSM and 1 load/cycle remain the cap | Aggregate demand scales with cores; shared L2 coherence point, snoop traffic and DDR bandwidth become the cap. Masterplan's standing warning applies: memory, not issue width, is the bottleneck at FPGA clocks |
| Verification | One core design, but every group-composition corner (§11) is new; replicated widened cores inherit it once verified | Coherence verification (litmus, SWMR, reservation progress, shootdown) is the known hard part and is already planned; core itself unchanged |
| Risk concentration | Fmax/routing risk in every core; failure mode is a slower clock for everything | Fit/bandwidth risk at 8 cores; failure mode is the pre-agreed fallback to 6/4, with per-core performance intact |

The asymmetry that decides it: replication's failure mode is
graceful (fewer cores, same core), while widening's failure mode is
a global Fmax or area regression multiplied by however many cores
were widened. And the workloads that need single-thread latency
(LenaOS UI) also need the memory system, predictor and serial-op
costs fixed first, because those cap IPC below the width ceiling
today (§2, §4).

## 11. Tang Mega 138K fit and verification cost

**Fit.** Unknown, for the baseline as much as for any widened
variant: no core netlist, LUT/FF/BRAM count or Fmax exists yet, and
Gowin place-and-route on the Tang Mega 138K (GW5AST-LV138PG484A)
needs Jeff (`rtl/SYNTHESIS.md`, DECISIONS #37-#41 each repeat the
caveat). ROB/IQ/LSQ and cache tag arrays are still registers +
muxes; two 64x64 multipliers per core already exist at W2. Eight
replicated cores mean eight copies of all of that plus L2 and
coherence; eight widened cores mean eight copies of a core that is
an estimated 1.4-2.2x larger with worse routing. No fit claim is
made here for any configuration. The sequencing conclusion is the
only firm one: **get one W2 core through PnR and measure area/Fmax
before spending area on width**, because every width decision
depends on headroom that is currently unmeasured, and the fallback
ladder (8 -> 6 -> 4 cores) is the agreed mechanism for spending
whatever headroom exists.

**Verification.** The architectural contract is unchanged (same ISA,
golden model, precise traps), and the commit-trace diff remains a
strong oracle. But the microarchitectural state space grows
combinatorially with group composition, and the existing directed
suite (101 programs at #41) plus randomised trace-diff will not
cover it without new directed tests and biased random generation:

- Intra-group RAW/WAW/WAR at every position pair, for GPR, FP/vector
  and mask classes, every source slot; same-register triple writes
  in one group; source = earlier dest with the producer completing
  in the dispatch cycle.
- Truncation at every group position: serial instruction, fetch
  fault, predicted-taken branch, trap at commit, MMIO, second
  store, ROB/IQ/LSQ nearly full (partial dispatch/commit prefixes).
- Fetch block crossing I-cache line, page and PMP boundaries;
  multiple branches per block, GHR speculation chain, mispredict of
  a branch with younger same-block instructions in flight.
- Broadcast queue saturation: W lane completions + slow-unit +
  MMIO completion in one cycle; load-grant priority against W
  selections; slow-unit busy exclusion with W candidates.
- Commit-group corners: same rd committed twice, RAT release when
  the youngest writer is mid-group, FP flags/FS/VS OR across the
  group, interrupt sampled with a full ready group, instret and
  perf-counter semantics (dispatch-stall and fetch-bubble counting
  must be redefined for partial groups).
- Commit-trace format widening (2 slots -> W) across core ports,
  testbench and harness, keeping golden-model diff exact.
- Coverage instrumentation: group-occupancy histograms for fetch/
  dispatch/issue/commit and truncation-reason counts, so "random
  tests pass" also proves the wide paths were exercised. Unbiased
  random programs rarely fill a 4-wide group with interesting
  dependences.

Effort (*estimate*): width-only W3 is several slices — fetch block +
circular queue, parallel rename/dispatch, select/broadcast/commit
widening, trace/counter changes, directed + biased-random
verification — comparable to a major single-core programme phase,
and it invalidates the cycle-count expectations of existing perf
kernels. W4 after a working W3 is cheaper than 2->4 direct but
still reopens every group-composition test. W4-balanced adds a
memory-pipeline redesign and MSHR verification on top, comparable
to the coherence slice. All of it delays coherence, which is on the
critical path to the 8-core goal, and none of it is needed to prove
coherence.

## 12. Recommendation and decision gate for Jeff

**Recommendation: stay 2-wide. Sequence: (1) add width-occupancy
measurement, (2) 2-core coherence, (3) Tang Mega PnR of the W2 core
to establish area/Fmax headroom, (4) replicate toward 8 with the
6/4 fallback. Revisit 3-wide only through the gate below. Do not
do 4-wide, and do not do balanced widening, on current evidence.**

Cheaper single-core work that attacks measured caps before width,
in rough order of measured payoff: miss-under-miss/MSHRs and a
second load path or banked D-cache (load cap, §2), store-commit
decoupling from the load read port (store cap), return-address
stack and fetch-block redesign (fetch bandwidth, prerequisite for
any width), pipelining/synchronous-RAM decomposition for Fmax
(prerequisite for trusting any area/timing estimate), and only then
width. Each is a separate decision; none is authorised by this note.

**Decision gate — revisit 3-wide only if all of these hold:**

1. **Measured width-bound fraction.** Slot-occupancy counters (or
   testbench instrumentation) on representative code — at minimum
   hello/fib/hangman plus a LenaOS-like integer workload, not just
   ALU/MUL kernels — show dispatch/issue/commit saturated at 2 for
   a fraction `f >= ~0.4` of cycles, with lane-A-only fraction low
   enough that the §4 ceiling is above 3. At `f = 0.4` the model
   predicts ~+15% IPC at W3 before Fmax loss (*arithmetic*, §9);
   below that, expected gain is inside Fmax noise.
2. **PnR headroom.** One W2 core place-and-routes on the Tang Mega
   138K at a clock Jeff accepts, with area headroom that survives
   the §8 W3 estimate (+35-60% core logic) at the intended core
   count — or Jeff explicitly accepts trading core count for width
   (e.g. 6x W3 or 4-5x W4 instead of 8x W2, *illustrative estimate*
   §10), or accepts the hybrid (1x W3 + replicated W2 cores).
3. **Single-thread priority.** Jeff judges LenaOS single-thread
   latency (UI/browser main thread, boot) worth more than the
   parallel throughput and schedule cost, knowing general-code gain
   is estimated at +5-15%, not 1.5x.
4. **Pipelining first.** The synthesis/pipelining refactor has
   landed at W2 with measured Fmax, so widening is not stacked on
   an unmeasured timing baseline.

If the gate passes, the recommended shape is **W3 width-only, same
ROB/IQ/LSQ (96/32/32), lane C simple without multiply initially**,
fetch-block + circular fetch queue, parallel rename with
intra-group forwarding, broadcast queue grown to 5, commit 3 with
existing truncation rules, no second load/branch lane. Measure
against the §9 predictions; only then consider a third multiplier,
proportional structures, or W4. If the gate fails on measurement
(`f` small, lane-A fraction high), the money is in the memory
system and predictor, and width should be dropped rather than
deferred indefinitely.

**Questions only Jeff can answer** (not decided here): single-thread
latency vs core count if area forces the trade; whether a
heterogeneous 1-wide-plus-many-2-wide machine is acceptable
complexity; target clock for Tang Mega PnR, which sets how much
Fmax loss width may spend; and whether LenaOS-on-F64 profiling
should be brought forward to supply the gate's measurement, since
kernel-only evidence will always favour width.
