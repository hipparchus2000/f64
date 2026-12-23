#!/usr/bin/env python3
"""Multi-hart golden model + LenaOS SMP dispatch simulation foothold.

Why this exists (23 Dec 2026, docs/LENAOS-SMP.md "Not done"):
the golden model already takes ``hart_id`` (hartid CSR) and the
SoC map shapes four harts (msip/mtimecmp[0..4], four PLIC
contexts), but each ``F64`` instance owns private RAM and private
SoC state, and ``F64._hw_pending_bits`` hardcodes hart 0's
msip/mtimecmp/PLIC context -- so ``F64(hart_id=2)`` alone never
sees its own IPI.  The Rust emulator is single-hart with hartid
hardwired 0.  This module is the collision-free foothold: new
files only, no golden/emulator/RTL edits.

Semantics -- read before diffing anything against RTL:

* Scheduling is a serialised instruction interleaving: one hart
  retires one instruction (or takes one interrupt) per step, in
  round-robin, seeded-random or explicit order.  Shared RAM is
  therefore sequentially consistent.  That is *stronger* than
  the quad RTL's TSO store buffers: SB both-read-old is allowed
  by tools/tso_litmus.py and reachable on RTL, but unreachable
  here.  Exact global-trace diffing against RTL is invalid;
  diff outcomes against the TSO allowed set, or diff exact
  traces only against another SC-interleaved model running the
  same schedule (a future multi-hart emulator slice).
* Time is serialised too: shared ``mtime`` ticks once per
  retired instruction across all harts; per-hart cycle/time
  CSRs tick only on that hart's steps.  WFI is a NOP here (no
  clock gating, no fast-forward): a parked hart polls, exactly
  as bsp/tests/smp_boot_check.py already relies on.  Wakeup
  correctness is modelled; idle power/timing is not.
* One shared SoC: msip/mtimecmp/PLIC/UART/accel/... state is
  aliased or synchronised across hart instances, so an MMIO
  store by hart 2 is visible to hart 0.  Simultaneous MMIO
  cannot occur under serialised stepping, so the C2 "MMIO
  stalls instead of dropping" behaviour is not exercised.
* Reservations: any RAM write (store, AMO, SC, vector store,
  DMA completion record -- all funnel through the shared
  memory's write log) or CACHE invalidate drops every hart's
  LR reservation on that 32-byte line, per DECISIONS #21
  snoop-invalidate.  Same-value writes count; the log records
  writes, not value changes.
* Caches/coherence are not modelled: shared RAM is the
  coherence point, which is the C2 architectural contract
  (dirty writer visible to peers, no CACHE clean needed).
  Cache geometry, MESI states and snoop traffic remain RTL/TB
  territory (tools/run_quad_tb.py, run_quad_litmus.py).

Also here: ``SmpDispatchSim``, a deterministic policy-level
simulation of the first LenaOS SMP dispatch slice (mailbox
release, submit-time placement over per-hart queues, affinity,
steal-on-idle, RESCHEDULE/TLB-shootdown IPI bits with
generation-tagged acks mirroring bsp/src/smp.rs), and
``DISPATCH_SRC``, the same dispatch shape as real F64 code
(mailbox release + amoadd work claim) running on the
multi-hart golden model.  Neither is LenaOS; both are the
foothold LenaOS arch/f64 work can be diffed against.

Run the tests: python3 tools/test_multihart_golden.py
"""
import os
import random
import struct
import sys
from collections import deque

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
from f64_model import (  # noqa: E402
    CACHE_LINE, CAUSE, F64, IRQ, SparseMem, Trap,
)

MAX_HARTS = 4

# F64 attributes that are per-hart architectural state.  Everything
# else in the instance dict is SoC/device state and is shared:
# mutable containers are aliased, scalars synchronised around
# each step.  Deriving the shared set (instead of listing SoC
# fields) means a new device register in the golden model is
# shared automatically; a new per-hart field must be added here.
_PER_HART_ATTRS = frozenset({
    "mem", "mem_size", "regs", "vregs", "kregs", "pc", "mode",
    "csrs", "hart_id", "reservation", "itlb", "dtlb",
    "_itlb_rr", "_dtlb_rr", "instret", "trace",
    "pending_interrupts", "trap_count", "dispatch_traps",
    "_mh",  # back-reference installed by MultiHartGolden
})


class SharedMem(SparseMem):
    """SparseMem that logs written ranges [(addr, length)].

    The harness drains the log after each step to drop peer LR
    reservations.  Logging writes (not diffing values) is what
    makes a same-value peer store lose the reservation, as a
    snoop invalidate would.
    """

    def __init__(self, size):
        super().__init__(size)
        self.writes = []

    def __setitem__(self, key, value):
        super().__setitem__(key, value)
        if isinstance(key, slice):
            start, stop, _ = key.indices(self.size)
            if stop > start:
                self.writes.append((start, stop - start))
        else:
            addr = key + self.size if key < 0 else key
            self.writes.append((addr, 1))

    def drain_writes(self):
        writes, self.writes = self.writes, []
        return writes


class _Hart(F64):
    """F64 with per-hart interrupt pins.

    Overrides only the two places the golden model hardcodes
    hart 0 (``_hw_pending_bits`` msip[0]/mtimecmp[0]/PLIC ctx 0,
    and the WFI fast-forward).  If the golden model grows real
    per-hart pins, delete these overrides; the tests in
    tools/test_multihart_golden.py pin the behaviour either way.
    """

    _mh = None  # MultiHartGolden, set after construction

    def _hw_pending_bits(self):
        # Mirror of F64._hw_pending_bits with this hart's slots.
        bits = 0
        for item in self.pending_interrupts:
            if isinstance(item, int):
                if item in IRQ.values():
                    bits |= 1 << item
            else:
                from f64_model import _IRQ_ALIASES
                n = _IRQ_ALIASES.get(str(item).upper())
                if n is not None:
                    bits |= 1 << n
        if self.csrs["time"] >= self.csrs["stimecmp"]:
            bits |= 1 << IRQ["ST"]
        h = self.hart_id
        if self.msip[h]:
            bits |= 1 << IRQ["SS"]
        if self.mtime >= self.soc_mtimecmp[h]:
            bits |= 1 << IRQ["ST"]
        if self._plic_claim_candidate(h):
            bits |= 1 << IRQ["SE"]
        return bits

    def _wfi_fast_forward(self):
        # No time skip under serialised scheduling: peers must
        # get steps to ring msip / advance shared mtime.  WFI
        # retires as a NOP and the park loop re-checks.
        return

    def _drop_reservation(self, pa):
        # CACHE invalidate (and every store path) lands here;
        # cross-hart, the snoop drops all reservations on the
        # line, not just the actor's.
        if self._mh is not None:
            self._mh._drop_reservations(pa)
        else:
            super()._drop_reservation(pa)


class MultiHartGolden:
    """1..4 golden harts, shared RAM + SoC, serialised steps.

    ``schedule`` for run(): "round-robin" (default), an int seed
    for seeded-random choice among live harts, or an iterable of
    hart ids cycled (halted harts skipped).  A hart halts on
    EBREAK with no trap vector taken; any other undelivered trap
    faults that hart and is reported in the run result, never
    silently swallowed.
    """

    def __init__(self, harts=4, mem_size=256 * 1024,
                 dispatch_traps=False, **soc_kwargs):
        if not 1 <= harts <= MAX_HARTS:
            raise ValueError(f"harts {harts} outside 1..{MAX_HARTS}")
        self.mem = SharedMem(mem_size)
        self.mem_size = mem_size
        self.cpus = []
        for h in range(harts):
            cpu = _Hart(mem_size=mem_size, hart_id=h,
                        dispatch_traps=dispatch_traps, **soc_kwargs)
            cpu.mem = self.mem
            cpu._mh = self
            self.cpus.append(cpu)
        owner = self.cpus[0]
        self._shared_scalars = []
        for name, value in vars(owner).items():
            if name in _PER_HART_ATTRS:
                continue
            if isinstance(value, (list, dict, bytearray, set)):
                for cpu in self.cpus[1:]:
                    setattr(cpu, name, value)
            else:
                self._shared_scalars.append(name)
        self._sync_scalars_from(owner)
        self.halted = [False] * harts
        self.faults = {}          # hart -> Trap
        self.global_trace = []    # (seq, hart, pc, rd, value)
        self._trace_seen = [0] * harts
        self.steps = 0
        self.mem.drain_writes()

    # -- shared-state plumbing ------------------------------------
    def _sync_scalars_from(self, src):
        for name in self._shared_scalars:
            value = getattr(src, name)
            for cpu in self.cpus:
                if cpu is not src:
                    setattr(cpu, name, value)

    def sync_all(self):
        """Push canonical (hart 0's copy of) shared scalars to
        every hart, for inspection after a run."""
        self._sync_scalars_from(self.cpus[0])

    def _drop_reservations(self, pa):
        line = pa & ~(CACHE_LINE - 1)
        for cpu in self.cpus:
            if cpu.reservation == line:
                cpu.reservation = None

    def _apply_write_log(self):
        for addr, length in self.mem.drain_writes():
            for cpu in self.cpus:
                res = cpu.reservation
                if res is not None and addr < res + CACHE_LINE \
                        and res < addr + length:
                    cpu.reservation = None

    # -- setup helpers ---------------------------------------------
    def load_program(self, words, base=0):
        """Load one image at ``base``; every hart starts there
        (hartid CSR distinguishes them, as in the quad TB)."""
        for i, w in enumerate(words):
            self.mem[base + 4 * i:base + 4 * i + 4] = \
                (w & 0xFFFFFFFF).to_bytes(4, "little")
        for cpu in self.cpus:
            cpu.pc = base
        self.mem.drain_writes()

    def poke64(self, addr, value):
        self.mem[addr:addr + 8] = struct.pack(
            "<Q", value & ((1 << 64) - 1))
        self.mem.drain_writes()

    def peek64(self, addr):
        return struct.unpack("<Q", bytes(self.mem[addr:addr + 8]))[0]

    def peek32(self, addr):
        return struct.unpack("<I", bytes(self.mem[addr:addr + 4]))[0]

    # -- execution --------------------------------------------------
    def step_hart(self, hart):
        """Retire one instruction (or take one interrupt) on
        ``hart``.  Returns False if the hart was already halted."""
        if self.halted[hart]:
            return False
        cpu = self.cpus[hart]
        # Canonical shared scalars live on hart 0 between steps.
        if hart != 0:
            for name in self._shared_scalars:
                setattr(cpu, name, getattr(self.cpus[0], name))
        try:
            cpu.step()
        except Trap as t:
            self.halted[hart] = True
            if t.cause != CAUSE["BREAKPOINT"]:
                self.faults[hart] = t
        if hart != 0:
            for name in self._shared_scalars:
                setattr(self.cpus[0], name, getattr(cpu, name))
        self._apply_write_log()
        trace = cpu.trace
        for pc, rd, value in trace[self._trace_seen[hart]:]:
            self.global_trace.append(
                (len(self.global_trace), hart, pc, rd, value))
        self._trace_seen[hart] = len(trace)
        self.steps += 1
        return True

    def run(self, max_steps=1_000_000, schedule="round-robin"):
        """Step until all harts halt/fault or ``max_steps``
        aggregate steps.  Returns a result dict; ``complete``
        is True only when every hart halted with no faults."""
        if isinstance(schedule, int):
            rng = random.Random(schedule)
            pick = lambda alive: rng.choice(alive)  # noqa: E731
        elif schedule == "round-robin":
            state = {"next": 0}

            def pick(alive):
                for _ in range(len(self.cpus)):
                    hart = state["next"] % len(self.cpus)
                    state["next"] += 1
                    if hart in alive:
                        return hart
                return alive[0]
        else:
            order = list(schedule)
            if not order or any(not 0 <= h < len(self.cpus)
                                 for h in order):
                raise ValueError(f"bad schedule {schedule!r}")
            state = {"i": 0}

            def pick(alive):
                for _ in range(len(order)):
                    hart = order[state["i"] % len(order)]
                    state["i"] += 1
                    if hart in alive:
                        return hart
                return alive[0]
        budget = max_steps
        while budget > 0:
            alive = [h for h in range(len(self.cpus))
                     if not self.halted[h]]
            if not alive:
                break
            self.step_hart(pick(alive))
            budget -= 1
        self.sync_all()
        return {
            "complete": all(self.halted) and not self.faults,
            "halted": list(self.halted),
            "faults": dict(self.faults),
            "steps": self.steps,
            "instret": [c.instret for c in self.cpus],
        }


# ------------------------------------------------------- trace diffing
def format_trace(global_trace):
    """Hart-tagged commit trace, one line per commit:
    ``seq hart pc rd value`` (pc/value hex).  This is the format
    a multi-hart emulator slice should emit for exact diffing."""
    return [f"{seq} {hart} {pc:x} {rd} {value:x}"
            for seq, hart, pc, rd, value in global_trace]


def parse_trace(lines):
    out = []
    for line in lines:
        line = line.strip()
        if not line:
            continue
        seq, hart, pc, rd, value = line.split()
        out.append((int(seq), int(hart), int(pc, 16),
                    int(rd), int(value, 16)))
    return out


def diff_traces(a, b, mode="exact"):
    """First mismatch between two global traces, or None.

    ``exact``: same commits in the same global order -- only
    meaningful for the same schedule on another SC-interleaved
    model.  ``per-hart``: each hart's commit subsequence must
    match, global interleaving ignored -- still exact values,
    so still not an RTL comparison (shared-read values differ
    under TSO); use the TSO outcome checker for RTL.
    """
    if mode == "per-hart":
        def project(trace):
            by_hart = {}
            for _, hart, pc, rd, value in trace:
                by_hart.setdefault(hart, []).append((pc, rd, value))
            return by_hart
        a, b = project(a), project(b)
        for hart in sorted(set(a) | set(b)):
            la, lb = a.get(hart, []), b.get(hart, [])
            for i, (x, y) in enumerate(zip(la, lb)):
                if x != y:
                    return (f"hart {hart} commit {i}: {x} != {y} "
                            f"(lens {len(la)}/{len(lb)})")
            if len(la) != len(lb):
                return (f"hart {hart} trace length "
                        f"{len(la)} != {len(lb)}")
        return None
    if mode != "exact":
        raise ValueError(f"bad diff mode {mode!r}")
    for i, (x, y) in enumerate(zip(a, b)):
        if x != y:
            return f"commit {i}: {x} != {y} (lens {len(a)}/{len(b)})"
    if len(a) != len(b):
        return f"trace length {len(a)} != {len(b)}"
    return None


# ------------------------------------------- LenaOS dispatch (F64 code)
# Mailbox layout mirrors bsp/src/smp.rs MailboxSlot (64-byte slot:
# state, entry, arg, stack_top, generation, ack_generation,
# magic, reserved) at a simulation address; job queue claim is
# one amoadd per job (exactly-once by construction, counted).
DISPATCH_JOBS = 16
DISPATCH_JOBS_ADDR = 0x10000     # 16B/job: arg, affinity(unused)
DISPATCH_RESULTS_ADDR = 0x11000  # 16B/job: value, executed_by+1
DISPATCH_COUNTS_ADDR = 0x11800   # 8B/job claim count
DISPATCH_HEAD_ADDR = 0x12000
DISPATCH_DONE_ADDR = 0x12008
DISPATCH_MAILBOX_ADDR = 0x13000

DISPATCH_SRC = """
start:
    csrr s0, hartid
    li   sp, 0x1F000
    slli t0, s0, 12
    sub  sp, sp, t0
    bnez s0, secondary_wait
    # hart 0: publish jobs (arg = i+3), then release secondaries
    li   s1, 0
    li   s2, 16
    li   s3, 0x10000
init_jobs:
    addi t0, s1, 3
    slli t1, s1, 4
    add  t1, s3, t1
    sd   t0, 0(t1)
    addi s1, s1, 1
    bne  s1, s2, init_jobs
    fence
    li   s1, 1
    li   s2, 4
    li   s3, 0x13000
release_loop:
    slli t1, s1, 6
    add  t1, s3, t1
    la   t0, work_loop
    sd   t0, 8(t1)          # entry
    sd   s1, 16(t1)         # arg = hartid
    li   t0, 1
    sd   t0, 32(t1)         # generation
    li   t0, 0x0031504d53343646
    sd   t0, 48(t1)         # magic
    fence
    li   t0, 2
    sd   t0, 0(t1)          # state = RELEASED (published last)
    li   t1, msip0
    slli t0, s1, 3
    add  t1, t1, t0
    li   t0, 1
    sd   t0, 0(t1)          # ring msip[hart]
    addi s1, s1, 1
    bne  s1, s2, release_loop
    jal  zero, work_loop
secondary_wait:
    li   t1, 0x13000
    slli t0, s0, 6
    add  t1, t1, t0
    li   t4, 0x0031504d53343646
mbox_poll:
    ld   t3, 48(t1)
    bne  t3, t4, mbox_poll
    ld   t3, 0(t1)
    li   t2, 2
    bne  t3, t2, mbox_poll
    ld   t3, 32(t1)         # generation
    sd   t3, 40(t1)         # ack_generation
    li   t3, 3
    sd   t3, 0(t1)          # state = RUNNING
    li   t1, msip0          # clear own msip
    slli t0, s0, 3
    add  t1, t1, t0
    sd   zero, 0(t1)
work_loop:
    li   t1, 0x12000
    li   t2, 1
    amoadd.d s1, t2, (t1)   # claim job index s1
    li   t0, 16
    bge  s1, t0, finish
    li   t1, 0x11800        # per-job claim count += 1
    slli t0, s1, 3
    add  t1, t1, t0
    li   t2, 1
    amoadd.d t3, t2, (t1)
    li   t1, 0x10000        # arg
    slli t0, s1, 4
    add  t1, t1, t0
    ld   s2, 0(t1)
    mul  s3, s2, s2         # result = arg*arg + arg
    add  s3, s3, s2
    li   t1, 0x11000
    slli t0, s1, 4
    add  t1, t1, t0
    sd   s3, 0(t1)
    addi t0, s0, 1
    sd   t0, 8(t1)          # executed_by = hartid+1
    fence
    li   t1, 0x12008        # done += 1
    li   t2, 1
    amoadd.d t3, t2, (t1)
    jal  zero, work_loop
finish:
    li   t1, msip0          # clear own msip before idle/halt:
    slli t0, s0, 3          # the release ring may have landed
    add  t1, t1, t0         # after the claim-time clear
    sd   zero, 0(t1)
    bnez s0, halt
    li   t1, 0x12008        # hart 0 joins: wait done == 16
    li   t2, 16
join_poll:
    ld   t3, 0(t1)
    bne  t3, t2, join_poll
halt:
    ebreak
"""


def run_dispatch(schedule="round-robin", max_steps=200_000):
    """Assemble DISPATCH_SRC and run it on 4 golden harts.
    Returns (machine, result_dict) for inspection/diffing."""
    from f64_asm import assemble
    words, _ = assemble(DISPATCH_SRC)
    machine = MultiHartGolden(harts=4)
    machine.load_program(words)
    result = machine.run(max_steps=max_steps, schedule=schedule)
    return machine, result


# -------------------------------------- LenaOS dispatch (policy sim)
IPI_RESCHEDULE = 1 << 0
IPI_TLB_SHOOTDOWN = 1 << 1
IPI_ACCEL_COMPLETE = 1 << 2


class SmpDispatchSim:
    """Deterministic policy sim for the first LenaOS SMP slice.

    Shape decisions being footholded (docs/LENAOS-SMP.md step 2):
    per-hart queues with submit-time placement to the
    least-loaded eligible hart, steal-on-idle respecting
    affinity, RESCHEDULE IPI to an idle target, generation-
    tagged TLB shootdown acks (bsp/src/smp.rs protocol), parked
    secondaries that run nothing until mailbox release.
    One tick = each released hart handles its inbox, then runs
    its current task for one unit.  Not a timing model.
    """

    def __init__(self, harts=4):
        if not 1 <= harts <= MAX_HARTS:
            raise ValueError(f"harts {harts} outside 1..{MAX_HARTS}")
        self.harts = harts
        self.released = [False] * harts
        self.release_generation = [0] * harts
        self.queues = [deque() for _ in range(harts)]
        self.current = [None] * harts   # [task_id, units_left, mask]
        self.inbox = [0] * harts
        self.ipis_sent = 0
        self.completed = []             # (task_id, hart, tick)
        self.tick_count = 0
        self._next_task = 0
        self.shootdown_generation = 0
        self._shootdown_targets = 0
        self._ack_generation = [0] * harts
        self.released[0] = True         # boot hart

    # -- mailbox release (mirrors MailboxSlot state machine) ----
    def release_secondary(self, hart):
        if not 0 <= hart < self.harts:
            raise ValueError(f"bad hart {hart}")
        if self.released[hart]:
            raise RuntimeError(f"hart {hart} already released/running")
        self.released[hart] = True
        self.release_generation[hart] += 1
        # A hart parked through a shootdown must flush before
        # running: releasing acks the current generation.
        self._ack_generation[hart] = self.shootdown_generation
        return self.release_generation[hart]

    # -- submission ----------------------------------------------
    def submit(self, units, affinity_mask=None):
        """Queue a task; returns its id.  Placement: least
        loaded released hart in the affinity mask; if none is
        released yet, least loaded affinity hart (it runs after
        release -- the queue is the mailbox-era holding pen)."""
        if units <= 0:
            raise ValueError("units must be positive")
        mask = (1 << self.harts) - 1 if affinity_mask is None \
            else affinity_mask & ((1 << self.harts) - 1)
        if mask == 0:
            raise ValueError("affinity mask selects no hart")
        eligible = [h for h in range(self.harts) if mask >> h & 1]
        released = [h for h in eligible if self.released[h]]
        pool = released or eligible
        hart = min(pool, key=lambda h: (
            len(self.queues[h]) + (self.current[h] is not None), h))
        task_id = self._next_task
        self._next_task += 1
        self.queues[hart].append([task_id, units, mask])
        if self.released[hart] and self.current[hart] is None:
            self.inbox[hart] |= IPI_RESCHEDULE
            self.ipis_sent += 1
        return task_id

    # -- TLB shootdown --------------------------------------------
    def shootdown(self, mask):
        """Begin a shootdown to released harts in ``mask``;
        returns the generation.  Complete when every target
        acks (next tick's inbox handling); pages must not be
        reused before ``shootdown_complete()``."""
        targets = 0
        for h in range(self.harts):
            if mask >> h & 1 and self.released[h]:
                targets |= 1 << h
        self.shootdown_generation += 1
        self._shootdown_targets = targets
        for h in range(self.harts):
            if targets >> h & 1:
                self.inbox[h] |= IPI_TLB_SHOOTDOWN
                self.ipis_sent += 1
        return self.shootdown_generation

    def shootdown_complete(self):
        gen = self.shootdown_generation
        return all(self._ack_generation[h] == gen
                   for h in range(self.harts)
                   if self._shootdown_targets >> h & 1)

    def shootdown_missing(self):
        gen = self.shootdown_generation
        return [h for h in range(self.harts)
                if self._shootdown_targets >> h & 1
                and self._ack_generation[h] != gen]

    # -- execution --------------------------------------------------
    def _pick(self, hart):
        if self.queues[hart]:
            return self.queues[hart].popleft()
        # Steal: longest queue first, oldest task this hart is
        # affine to.  Affinity is never violated by stealing.
        donors = sorted((h for h in range(self.harts) if h != hart),
                        key=lambda h: (-len(self.queues[h]), h))
        for donor in donors:
            for task in list(self.queues[donor]):
                if task[2] >> hart & 1:
                    self.queues[donor].remove(task)
                    return task
        return None

    def tick(self):
        self.tick_count += 1
        for hart in range(self.harts):
            if not self.released[hart]:
                continue
            kinds, self.inbox[hart] = self.inbox[hart], 0
            if kinds & IPI_TLB_SHOOTDOWN:
                # SFENCE.VMA, then ack this generation.
                self._ack_generation[hart] = \
                    self.shootdown_generation
        for hart in range(self.harts):
            if not self.released[hart]:
                continue
            if self.current[hart] is None:
                self.current[hart] = self._pick(hart)
            task = self.current[hart]
            if task is None:
                continue
            task[1] -= 1
            if task[1] == 0:
                self.completed.append(
                    (task[0], hart, self.tick_count))
                self.current[hart] = None

    def run_until_idle(self, max_ticks=100_000):
        for _ in range(max_ticks):
            if all(c is None for c in self.current) and \
                    all(not q for q in self.queues):
                return self.tick_count
            self.tick()
        raise RuntimeError("dispatch sim did not quiesce "
                           f"in {max_ticks} ticks")
