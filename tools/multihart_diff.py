#!/usr/bin/env python3
"""Exact multi-hart RTL-vs-golden trace diffing (23 Dec 2026).

Method -- read docs/MULTIHART-DIFF.md for the full argument.
Short version: the quad RTL is TSO, the multi-hart golden model
(tools/multihart_golden.py) is a serialised SC interleaving, so
neither a fixed golden schedule nor a naive global-order diff
is a valid exact comparison.  Two comparisons *are* exact:

1. Replay.  tb_quad_trace captures every RTL commit
   (cycle, hart, slot, pc, rd, value) plus store-commits,
   external RAM write beats, final GPRs/PC/cause and a RAM
   dump.  The golden scheduler is then driven in the RTL's own
   commit order (deterministic tie-breaks within a cycle:
   stores last -- a load committing in the same cycle as a peer
   store sampled memory before that store landed -- with
   hart-asc/desc and stores-first as fallbacks).  Every golden
   step must produce exactly the RTL commit entry for that
   hart: per-hart instret index, PC, rd and value all match,
   then final registers, PC, cause, instret, store-address
   trace and the cleaned RAM window must match.  A run that
   replays exactly is thereby proved SC-serialisable in commit
   order with identical architectural state at every commit.
   A run that does not (e.g. SB both-read-old, or a load that
   sampled before a peer store that committed earlier) is
   reported as a divergence with its first mismatch, never
   silently passed: classify it against the TSO allowed set
   (tools/tso_litmus.py) before calling it a bug.

2. Exhaustive small interleavings (golden side).  For the
   two-hart litmus programs, DFS over scheduler choices with
   state deduplication enumerates every distinct outcome and
   per-hart trace the SC model can produce (MP modulo
   poll-loop repetitions, which cannot change the outcome).
   An RTL litmus trace must be in that set, or be a documented
   TSO-only outcome (SB (0,0)).

Deterministic RTL interleavings come from per-hart boot
release delays (tb_quad_trace REL0..REL3), chosen from fixed
vectors or a seed.  Programs used here synchronise through
RAM only (mailbox/AMO/LR-SC/spinlock/barrier): MMIO status
polling (accel BUSY, mtime) is timing-observable and excluded
from exact diffing, as are cycle/time CSR reads.

Final RAM comparison covers a dump window the program
CACHE-cleans before halt on every hart (dirty lines otherwise
stay in cache; clean-by-non-owner is a no-op and the owner
cleans after its last store, so the landed image is exact).

CLI: python3 tools/multihart_diff.py [--quick]
Tests: python3 tools/test_multihart_diff.py
"""
import copy
import os
import random
import subprocess
import sys
import tempfile
from concurrent.futures import ThreadPoolExecutor

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
sys.path.insert(0, os.path.join(ROOT, "tools"))
from f64_asm import assemble  # noqa: E402
from multihart_golden import DISPATCH_SRC, MultiHartGolden  # noqa: E402
import tso_litmus  # noqa: E402

RAM_BYTES = 262144
DUMP_LO, DUMP_HI = 0x10000, 0x18000
GHDL_FILES = [
    "rtl/f64_bootrom_pkg.vhd", "rtl/f64_core.vhd",
    "rtl/inference/f64_inference.vhd", "rtl/blitter/f64_blitter.vhd",
    "rtl/f64_soc.vhd", "rtl/quad/f64_quad_arbiter.vhd",
    "rtl/quad/f64_quad_top.vhd", "rtl/quad/tb_quad_trace.vhd",
]


def ghdl_path():
    for cand in (os.path.expanduser(
            "~/workspace/tools/ghdl/root/usr/bin/ghdl"), "ghdl"):
        try:
            subprocess.run([cand, "--version"], capture_output=True,
                           check=True)
            return cand
        except Exception:
            pass
    raise RuntimeError("ghdl not found")


# ------------------------------------------------------------ RTL capture
class RtlRun:
    """Parsed tb_quad_trace output."""

    def __init__(self, trace_text, state_text):
        self.commits = []        # (cycle, hart, slot, pc, rd, value)
        self.store_commits = []  # (cycle, hart, addr)
        self.ext_writes = []     # (cycle, hart, addr, size, data)
        self.flushes = []        # (cycle, hart, addr, data256)
        self.dma_writes = []     # (cycle, addr, data32)
        for line in trace_text.splitlines():
            p = line.split()
            if not p:
                continue
            if p[0] == "C":
                self.commits.append((int(p[1]), int(p[2]), int(p[3]),
                                     int(p[4], 16), int(p[5]),
                                     int(p[6], 16)))
            elif p[0] == "S":
                self.store_commits.append(
                    (int(p[1]), int(p[2]), int(p[3], 16)))
            elif p[0] == "W":
                self.ext_writes.append((int(p[1]), int(p[2]),
                                        int(p[3], 16), int(p[4]),
                                        int(p[5], 16)))
            elif p[0] == "F":
                self.flushes.append((int(p[1]), int(p[2]),
                                     int(p[3], 16), int(p[4], 16)))
            elif p[0] == "D":
                self.dma_writes.append(
                    (int(p[1]), int(p[2], 16), int(p[3], 16)))
            else:
                raise ValueError(f"bad trace line {line!r}")
        self.halted = ""
        self.cycles = 0
        self.mmio_conflicts = 0
        self.pc = {}
        self.cause = {}
        self.regs = {}
        self.ram = {}
        self.coh_state = ""
        for line in state_text.splitlines():
            p = line.split()
            if not p:
                continue
            if p[0] == "HALTED":
                self.halted = p[1]
            elif p[0] == "CYCLES":
                self.cycles = int(p[1])
            elif p[0] == "MMIO_CONFLICTS":
                self.mmio_conflicts = int(p[1], 16)
            elif p[0] == "PC":
                self.pc[int(p[1])] = int(p[2], 16)
            elif p[0] == "CAUSE":
                self.cause[int(p[1])] = int(p[2], 16)
            elif p[0] == "REG":
                self.regs.setdefault(int(p[1]), [0] * 32)
                self.regs[int(p[1])][int(p[2])] = int(p[3], 16)
            elif p[0] == "COH_STATE":
                self.coh_state = line
            elif p[0] == "M":
                self.ram[int(p[1], 16)] = int(p[2], 16)
            else:
                raise ValueError(f"bad state line {line!r}")

    def per_hart_trace(self, hart):
        return [(pc, rd, value)
                for _, h, _, pc, rd, value in self.commits
                if h == hart]

    def instret(self, hart):
        return sum(1 for c in self.commits if c[1] == hart)


class GhdlQuadTrace:
    """Analyse tb_quad_trace once; run many images/delays."""

    def __init__(self):
        self.ghdl = ghdl_path()
        self._td = tempfile.TemporaryDirectory()
        self.workdir = self._td.name
        for rel in GHDL_FILES:
            r = subprocess.run(
                [self.ghdl, "-a", "--std=08",
                 f"--workdir={self.workdir}", os.path.join(ROOT, rel)],
                capture_output=True, text=True)
            if r.returncode:
                raise RuntimeError(f"ghdl analyse {rel}:\n"
                                   f"{r.stdout}{r.stderr}")
        with open(os.path.join(self.workdir, "quad_prog.hex"),
                  "w") as f:
            f.write("00000013\n")
        r = subprocess.run(
            [self.ghdl, "-e", "--std=08",
             f"--workdir={self.workdir}", "tb_quad_trace"],
            cwd=self.workdir, capture_output=True, text=True)
        if r.returncode:
            raise RuntimeError(f"ghdl elaborate:\n{r.stdout}{r.stderr}")

    def run(self, words, delays=(0, 0, 0, 0), dump_lo=DUMP_LO,
            dump_hi=DUMP_HI, max_cycles=300000):
        with tempfile.TemporaryDirectory() as td:
            with open(os.path.join(td, "quad_prog.hex"), "w") as f:
                for w in words:
                    f.write(f"{w & 0xFFFFFFFF:08x}\n")
            cmd = [self.ghdl, "-r", "--std=08",
                   f"--workdir={self.workdir}", "tb_quad_trace",
                   f"-gMAX_CYCLES={max_cycles}",
                   f"-gDUMP_LO={dump_lo}", f"-gDUMP_HI={dump_hi}",
                   "--stop-time=10ms", "--ieee-asserts=disable"]
            for h in range(4):
                cmd.append(f"-gREL{h}={delays[h]}")
            r = subprocess.run(cmd, cwd=td, capture_output=True,
                               text=True, timeout=600)
            out = r.stdout + r.stderr
            if r.returncode or "TB_QUAD_TRACE PASS" not in out:
                raise RuntimeError(
                    f"tb_quad_trace failed delays={delays}:\n{out}")
            with open(os.path.join(td, "quad_trace.txt")) as f:
                trace = f.read()
            with open(os.path.join(td, "quad_state.txt")) as f:
                state = f.read()
            return RtlRun(trace, state)

    def run_many(self, jobs, workers=4):
        """jobs: list of dicts for run(); results in order."""
        with ThreadPoolExecutor(max_workers=workers) as ex:
            return list(ex.map(lambda j: self.run(**j), jobs))


# ------------------------------------------------------------ exact golden
class ExactGolden(MultiHartGolden):
    """MultiHartGolden recording the exact per-step commit entry
    (pc, rd, value) with (pc, -1, 0) padding for instructions
    that write no register -- the same convention as
    tools/ghdl_harness.golden_trace, so entries compare
    directly against RTL trace ports -- plus the architectural
    RAM write trace per hart [(addr, size, bytes)]."""

    def __init__(self, *args, **kwargs):
        super().__init__(*args, **kwargs)
        self.exact_trace = [[] for _ in self.cpus]
        self.write_trace = [[] for _ in self.cpus]
        self._pending_writes = []

    def _apply_write_log(self):
        # Record (addr, size, landed bytes) before the parent
        # drains the log to drop reservations.
        for addr, length in self.mem.writes:
            self._pending_writes.append(
                (addr, length,
                 bytes(self.mem[addr:addr + length])))
        super()._apply_write_log()

    def step_exact(self, hart):
        """Step one hart; return its exact commit entry, or None
        if the step halted it (EBREAK / fault / interrupt entry
        with no commit).  Raises on unexpected trace growth."""
        cpu = self.cpus[hart]
        if self.halted[hart]:
            return None
        pc_before = cpu.pc
        trace_before = len(cpu.trace)
        instret_before = cpu.instret
        self._pending_writes = []
        self.step_hart(hart)
        self.write_trace[hart].extend(self._pending_writes)
        self._pending_writes = []
        grew = cpu.trace[trace_before:]
        if len(grew) > 1:
            raise RuntimeError(
                f"hart {hart} step at pc={pc_before:#x} produced "
                f"{len(grew)} trace entries")
        if grew:
            entry = grew[0]
        elif self.halted[hart]:
            return None
        elif cpu.instret == instret_before:
            return None  # interrupt/trap entry: no commit
        else:
            entry = (pc_before, -1, 0)
        if cpu.instret != instret_before + 1:
            raise RuntimeError(
                f"hart {hart} pc={pc_before:#x}: entry {entry} "
                f"but instret {instret_before}->{cpu.instret}")
        self.exact_trace[hart].append(entry)
        return entry


def _commit_order(rtl, strategy):
    """RTL commits in replay order.  Within a cycle, per-hart
    slot order is architectural; cross-hart order is the
    tie-break under test."""
    store_cycles = {(c, h) for c, h, _ in rtl.store_commits}

    def is_write(commit):
        cycle, hart, slot, pc, rd, value = commit
        if (cycle, hart) not in store_cycles:
            return False
        # One store-commit per hart-cycle: it belongs to the
        # rd=-1 slot (plain store) if present, else slot 0
        # (AMO/SC writing rd).
        same = [c for c in rtl.commits
                if c[0] == cycle and c[1] == hart]
        neg = [c for c in same if c[4] == -1]
        return commit == (neg[0] if neg else same[0])

    by_cycle = {}
    for commit in rtl.commits:
        by_cycle.setdefault(commit[0], []).append(commit)
    ordered = []
    for cycle in sorted(by_cycle):
        group = by_cycle[cycle]
        if strategy == "hart-asc":
            key = lambda c: (c[1], c[2])  # noqa: E731
        elif strategy == "hart-desc":
            key = lambda c: (-c[1], c[2])  # noqa: E731
        elif strategy == "stores-first":
            key = lambda c: (0 if is_write(c) else 1, c[1], c[2])  # noqa: E731
        elif strategy == "stores-last":
            key = lambda c: (1 if is_write(c) else 0, c[1], c[2])  # noqa: E731
        else:
            raise ValueError(f"bad strategy {strategy!r}")
        # Stable sort keeps slot order within equal keys; the
        # write flag must not reorder a hart's own slots, so
        # sort only across harts: group by hart first.
        per_hart = {}
        for c in group:
            per_hart.setdefault(c[1], []).append(c)
        for hart in per_hart:
            per_hart[hart].sort(key=lambda c: c[2])
        # Merge hart streams by key of their head commit.
        heads = {h: 0 for h in per_hart}
        while len([1 for h in per_hart
                   if heads[h] < len(per_hart[h])]):
            cand = [per_hart[h][heads[h]] for h in per_hart
                    if heads[h] < len(per_hart[h])]
            nxt = min(cand, key=key)
            ordered.append(nxt)
            heads[nxt[1]] += 1
    return ordered


class ReplayResult:
    def __init__(self, ok, strategy, machine=None, divergence=None):
        self.ok = ok
        self.strategy = strategy
        self.machine = machine
        self.divergence = divergence

    def __repr__(self):
        return (f"ReplayResult(ok={self.ok}, "
                f"strategy={self.strategy!r}, "
                f"divergence={self.divergence!r})")


def replay(words, rtl, harts=4,
           strategies=("stores-last", "hart-asc", "hart-desc",
                       "stores-first")):
    """Drive the golden model in RTL commit order; exact-match
    every commit, then require every hart to halt on its next
    step (EBREAK).  Returns the first exact ReplayResult, or
    the stores-last divergence if none replay exactly.

    One bounded serialisation search: an SC that fails in RTL
    but succeeds in commit-order replay implies a peer write
    to the reserved line acquired ownership (snoop-invalidating
    the reservation) before the SC, but committed after it.
    SC success is decided at ownership acquisition, not at
    commit, so the writer serialises before the failing SC
    even though the commit trace orders it later.  On that
    exact divergence shape, step the intervening commits up
    to and including the earliest peer write to the line
    (window 128 commits), then retry the SC.  Every stepped
    commit must still match exactly; anything else is a
    divergence, reported as such."""
    first_failure = None
    for strategy in strategies:
        machine = ExactGolden(harts=harts)
        machine.load_program(words)
        divergence = None
        order = _commit_order(rtl, strategy)
        # (cycle, hart) -> store-commit addrs, for write lookup
        store_addrs = {}
        for cyc, h, addr in rtl.store_commits:
            store_addrs.setdefault((cyc, h), []).append(addr)
        i = 0
        searches = 0
        while i < len(order):
            cycle, hart, slot, pc, rd, value = order[i]
            word = words[pc // 4] if pc % 4 == 0 \
                and pc // 4 < len(words) else 0
            is_sc = (word >> 25) == 0x49
            snapshot = copy.deepcopy(machine) if is_sc else None
            sc_addr = None
            if is_sc:
                rs1 = (word >> 15) & 0x1F
                sc_addr = machine.cpus[hart].regs[rs1]
            entry = machine.step_exact(hart)
            want = (pc, rd, value)
            if entry == want:
                i += 1
                continue
            # SC-fail serialisation search (see docstring):
            # move the writer hart's intervening commits
            # (ending in its write to the reserved line)
            # before this SC and continue; nested SC fails
            # among the intervening commits are then handled
            # by the same rule when the loop reaches them.
            if is_sc and value == 1 and entry == (pc, rd, 0) \
                    and searches < 64:
                cand = None
                for j in range(i + 1, min(len(order), i + 129)):
                    cyc2, hart2 = order[j][0], order[j][1]
                    if hart2 == hart:
                        continue
                    if any(a >> 5 == sc_addr >> 5
                           for a in store_addrs.get((cyc2, hart2),
                                                    [])):
                        cand = j
                        break
                if cand is not None:
                    writer = order[cand][1]
                    moved = [order[j] for j in range(i + 1, cand + 1)
                             if order[j][1] == writer]
                    rest = [order[j] for j in range(i + 1, cand + 1)
                            if order[j][1] != writer]
                    order[i + 1:cand + 1] = rest
                    order[i:i] = moved
                    machine = snapshot
                    searches += 1
                    continue
            divergence = (
                f"commit {i} cycle {cycle} hart {hart} "
                f"instret {len(machine.exact_trace[hart])}: "
                f"rtl pc={pc:#x} rd={rd} val={value:#x} != "
                f"golden {entry}")
            break
        if divergence is None:
            for hart in range(harts):
                entry = machine.step_exact(hart)
                if entry is not None or not machine.halted[hart] \
                        or hart in machine.faults:
                    divergence = (
                        f"hart {hart} did not halt on EBREAK "
                        f"after its last RTL commit: entry={entry} "
                        f"halted={machine.halted[hart]} "
                        f"faults={machine.faults}")
                    break
        result = ReplayResult(divergence is None, strategy,
                              machine, divergence)
        result.sc_searches = searches
        if result.ok:
            return result
        if first_failure is None:
            first_failure = result
    return first_failure


def compare_final(machine, rtl, dump_lo=DUMP_LO, dump_hi=DUMP_HI,
                  harts=4):
    """Final-state exact compare after a successful replay:
    regs, PC, cause, instret, cleaned RAM window, MMIO
    conflicts.  Returns list of mismatch strings."""
    errors = []
    if rtl.halted != "1111":
        errors.append(f"rtl halted={rtl.halted}")
    if rtl.mmio_conflicts != 0:
        errors.append(f"mmio_conflicts={rtl.mmio_conflicts}")
    for hart in range(harts):
        cpu = machine.cpus[hart]
        if rtl.regs.get(hart) != list(cpu.regs):
            for r in range(32):
                if rtl.regs[hart][r] != cpu.regs[r]:
                    errors.append(
                        f"hart {hart} r{r}: rtl "
                        f"{rtl.regs[hart][r]:#x} != golden "
                        f"{cpu.regs[r]:#x}")
        if rtl.pc.get(hart) != cpu.pc:
            errors.append(f"hart {hart} pc: rtl "
                          f"{rtl.pc.get(hart):#x} != golden "
                          f"{cpu.pc:#x}")
        if rtl.cause.get(hart) != 3:
            errors.append(f"hart {hart} cause={rtl.cause.get(hart)}")
        if rtl.instret(hart) != cpu.instret:
            errors.append(f"hart {hart} instret: rtl commits "
                          f"{rtl.instret(hart)} != golden "
                          f"{cpu.instret}")
        if rtl.per_hart_trace(hart) != machine.exact_trace[hart]:
            errors.append(f"hart {hart} per-hart trace mismatch")
    for addr in range(dump_lo, dump_hi, 8):
        golden = machine.peek64(addr)
        if rtl.ram.get(addr) != golden:
            errors.append(f"ram {addr:#x}: rtl "
                          f"{rtl.ram.get(addr)} != golden {golden:#x}")
            if len(errors) > 20:
                break
    return errors


def compare_store_trace(machine, rtl, harts=4,
                        exclude_ranges=()):
    """Per-hart architectural store-address trace: RTL
    store-commit addresses vs golden RAM write addresses
    (plain stores, AMO, successful SC; MMIO stores excluded on
    both sides, DMA/accel writes excluded by range)."""
    errors = []
    for hart in range(harts):
        rtl_addrs = [a for _, h, a in rtl.store_commits if h == hart]
        gold_addrs = [a for a, _, _ in machine.write_trace[hart]
                      if a < RAM_BYTES and not any(
                          lo <= a < hi
                          for lo, hi in exclude_ranges)]
        if rtl_addrs != gold_addrs:
            errors.append(
                f"hart {hart} store trace: rtl {len(rtl_addrs)} "
                f"addrs, golden {len(gold_addrs)}; first diff "
                f"{next((i for i, (x, y) in enumerate(zip(rtl_addrs, gold_addrs)) if x != y), None)}")
    return errors


def check_ext_write_trace(words, rtl, dump_lo=DUMP_LO,
                          dump_hi=DUMP_HI):
    """Replay external RAM landing beats (W/F/D) onto the
    initial image; the result must reproduce the TB RAM dump.
    Catches lost/duplicated writebacks and flushes that the
    architectural compare cannot see."""
    mem = bytearray(RAM_BYTES)
    for i, w in enumerate(words):
        mem[4 * i:4 * i + 4] = (w & 0xFFFFFFFF).to_bytes(4, "little")
    events = []
    for cycle, hart, addr, size, data in rtl.ext_writes:
        events.append((cycle, 0, hart, addr, size, data))
    for cycle, hart, addr, data in rtl.flushes:
        events.append((cycle, 1, hart, addr, 32, data))
    for cycle, addr, data in rtl.dma_writes:
        events.append((cycle, 2, 0, addr, 4, data))
    # File order within a cycle is hart-asc W-then-F per hart,
    # DMA last: sort by (cycle, hart, kind) with DMA hart=4.
    events.sort(key=lambda e: (e[0], 4 if e[1] == 2 else e[2],
                               e[1]))
    for _, _, _, addr, size, data in events:
        if addr + size <= RAM_BYTES:
            mem[addr:addr + size] = \
                data.to_bytes(size, "little")[:size]
    errors = []
    for addr in range(dump_lo, dump_hi, 8):
        landed = int.from_bytes(mem[addr:addr + 8], "little")
        if rtl.ram.get(addr) != landed:
            errors.append(f"ext-write replay ram {addr:#x}: dump "
                          f"{rtl.ram.get(addr)} != landed "
                          f"{landed:#x}")
            if len(errors) > 20:
                break
    return errors


def diff_run(words, rtl, dump_lo=DUMP_LO, dump_hi=DUMP_HI,
             harts=4, exclude_ranges=()):
    """Full exact diff of one RTL run.  Returns (ok, report)."""
    result = replay(words, rtl, harts=harts)
    if not result.ok:
        return False, f"replay divergence: {result.divergence}"
    errors = compare_final(result.machine, rtl, dump_lo, dump_hi,
                           harts)
    errors += compare_store_trace(result.machine, rtl, harts,
                                  exclude_ranges)
    errors += check_ext_write_trace(words, rtl, dump_lo, dump_hi)
    if errors:
        return False, "; ".join(errors[:8])
    commits = len(rtl.commits)
    return True, (f"exact replay ({result.strategy}, "
                  f"sc-searches={result.sc_searches}) "
                  f"{commits} commits, cycles={rtl.cycles}")


# ------------------------------------------------------------ programs
CLEAN_EPILOGUE = """
clean_epilogue:
    li   t1, {lo:#x}
    li   t2, {hi:#x}
clean_loop:
    cache clean, 0(t1)
    addi t1, t1, 32
    bne  t1, t2, clean_loop
    ebreak
"""

def clean_ranges_epilogue(ranges, suffix=""):
    """Cache-clean only the given [lo, hi) ranges (lines the
    program may have dirtied), then halt.  Cleaning a whole
    dump window costs ~500 serialising CACHE ops per hart and
    dominates GHDL time; written lines are what final-RAM
    exactness needs (unwritten dump words are zero both sides)."""
    out = [f"clean_epilogue{suffix}:"]
    for i, (lo, hi) in enumerate(ranges):
        out.append(f"    li   t1, {lo:#x}")
        out.append(f"    li   t2, {hi:#x}")
        out.append(f"clean_loop{suffix}_{i}:")
        out.append("    cache clean, 0(t1)")
        out.append("    addi t1, t1, 32")
        out.append(f"    bne  t1, t2, clean_loop{suffix}_{i}")
    out.append("    ebreak")
    return "\n".join(out) + "\n"


LITMUS_TAIL = """
tail:
    li   t1, 0x16100
    slli t0, s0, 3
    add  t1, t1, t0
    sd   s1, 0(t1)
    fence
    li   t1, 0x16100
    cache clean, 0(t1)
    li   t1, 0x17000
    cache clean, 0(t1)
    li   t1, 0x17100
    cache clean, 0(t1)
    ebreak
"""

# Two active harts; harts 2/3 halt.  No done-polling tail
# (unlike tools/run_quad_litmus.py): replay + exhaustive
# interleavings need the whole trace, and the TB waits for
# all-halted.  Data x=0x17000, y/flag=0x17100 (separate lines),
# results at 0x16100+hart*8.
LITMUS_SRC = {
    "MP": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
    fence
    li   t1, 0x17100
    sd   t2, 0(t1)
    li   s1, 1
    jal  zero, tail
h1:
    li   t1, 0x17100
poll:
    ld   t3, 0(t1)
    beqz t3, poll
    li   t1, 0x17000
    ld   s1, 0(t1)
""" + LITMUS_TAIL + """
halt:
    ebreak
""",
    "SB": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
    li   t1, 0x17100
    ld   s1, 0(t1)
    jal  zero, tail
h1:
    li   t1, 0x17100
    li   t2, 1
    sd   t2, 0(t1)
    li   t1, 0x17000
    ld   s1, 0(t1)
""" + LITMUS_TAIL + """
halt:
    ebreak
""",
    "LB": """
start:
    csrr s0, hartid
    li   t1, 2
    bge  s0, t1, halt
    bnez s0, h1
    li   t1, 0x17000
    ld   s1, 0(t1)
    li   t1, 0x17100
    li   t2, 1
    sd   t2, 0(t1)
    jal  zero, tail
h1:
    li   t1, 0x17100
    ld   s1, 0(t1)
    li   t1, 0x17000
    li   t2, 1
    sd   t2, 0(t1)
""" + LITMUS_TAIL + """
halt:
    ebreak
""",
}


def litmus_outcome(name, machine):
    r0 = machine.peek64(0x16100)
    r1 = machine.peek64(0x16108)
    return (1, r1) if name == "MP" else (r0, r1)


def exhaustive_interleavings(words, active=(0, 1), harts=2,
                             window=(0x16000, 0x17200),
                             outcome_addrs=(0x16100, 0x16108),
                             max_states=60000):
    """DFS over golden scheduler choices for `active` harts
    (others stepped to halt first), deduplicating machine
    states.  Returns (terminals, n_states) where terminals is
    a set of per-active-hart exact-trace tuples.  A state
    repeated on the current path (MP poll loop) is pruned:
    extra poll iterations cannot change the outcome, so the
    outcome set is complete and traces are exact modulo poll
    repetitions (documented in docs/MULTIHART-DIFF.md)."""
    base = ExactGolden(harts=harts)
    base.load_program(words)
    for hart in range(harts):
        if hart not in active:
            while not base.halted[hart]:
                base.step_exact(hart)
    lo, hi = window

    def state_key(m):
        # Everything that can influence future commits for the
        # litmus class: pc/regs/halted/reservation, shared RAM
        # window, and CSRs except the timing counters
        # (cycle/time/instret/mtime are unread by these
        # programs and differ per path by construction).
        return (
            tuple((m.cpus[h].pc, tuple(m.cpus[h].regs),
                   m.halted[h], m.cpus[h].reservation,
                   m.cpus[h].mode,
                   tuple(sorted(
                       (k, v) for k, v in m.cpus[h].csrs.items()
                       if k not in ("cycle", "time", "instret"))))
                  for h in active),
            bytes(m.mem[lo:hi]),
        )

    memo = {}
    outcomes = set()
    base_trace_len = {h: len(base.exact_trace[h]) for h in active}
    pages = range(lo // 4096, (hi - 1) // 4096 + 1)

    def snapshot(m):
        """Cheap state snapshot/restore instead of deepcopy
        (a full machine deepcopy is ~10 ms; the DFS visits
        ~1000 states).  Restriction: exhaustive programs must
        not write MMIO/devices or RAM outside `window` --
        asserted on every step below."""
        return (
            [(c.pc, list(c.regs), list(c.vregs), list(c.kregs),
              c.mode, dict(c.csrs), c.reservation, c.instret,
              len(c.trace), list(c.pending_interrupts),
              c.trap_count, list(c.itlb), list(c.dtlb),
              c._itlb_rr, c._dtlb_rr) for c in m.cpus],
            list(m.halted), dict(m.faults), m.steps,
            len(m.global_trace), list(m._trace_seen),
            [len(t) for t in m.exact_trace],
            [len(t) for t in m.write_trace],
            {pg: (bytearray(m.mem.pages[pg])
                  if pg in m.mem.pages else None) for pg in pages},
            [getattr(m.cpus[0], name)
             for name in m._shared_scalars],
            list(m.cpus[0].msip), list(m.cpus[0].soc_mtimecmp),
        )

    def restore(m, snap):
        (cpus, m.halted, m.faults, m.steps, glen, m._trace_seen,
         exact_lens, write_lens, page_data, scalars,
         msip, mtimecmp) = snap
        m.halted = list(m.halted)
        m.faults = dict(m.faults)
        del m.global_trace[glen:]
        for cpu, saved in zip(m.cpus, cpus):
            (cpu.pc, regs, vregs, kregs, cpu.mode, csrs,
             cpu.reservation, cpu.instret, trace_len,
             cpu.pending_interrupts, cpu.trap_count,
             cpu.itlb, cpu.dtlb, cpu._itlb_rr,
             cpu._dtlb_rr) = saved
            cpu.regs = list(regs)
            cpu.vregs = list(vregs)
            cpu.kregs = list(kregs)
            cpu.csrs = dict(csrs)
            del cpu.trace[trace_len:]
        for i, n in enumerate(exact_lens):
            del m.exact_trace[i][n:]
        for i, n in enumerate(write_lens):
            del m.write_trace[i][n:]
        for pg, data in page_data.items():
            if data is None:
                m.mem.pages.pop(pg, None)
            else:
                m.mem.pages[pg] = bytearray(data)
        for name, value in zip(m._shared_scalars, scalars):
            setattr(m.cpus[0], name, value)
        m.sync_all()
        m.cpus[0].msip[:] = msip
        m.cpus[0].soc_mtimecmp[:] = mtimecmp
        m.mem.drain_writes()

    def dfs(machine, path_keys):
        """Set of suffix exact-trace tuples (per active hart)
        reachable from this state."""
        key = state_key(machine)
        if key in path_keys:
            return frozenset()  # poll-loop repetition: prune
        if all(machine.halted[h] for h in active):
            outcomes.add(tuple(machine.peek64(a)
                               for a in outcome_addrs))
            return frozenset({tuple(() for _ in active)})
        if key in memo:
            return memo[key]
        if len(memo) > max_states:
            raise RuntimeError(
                f"exhaustive interleavings exceeded "
                f"{max_states} states")
        suffixes = set()
        snap = snapshot(machine)
        for i, hart in enumerate(active):
            if machine.halted[hart]:
                continue
            restore(machine, snap)
            writes_before = len(machine.write_trace[hart])
            entry = machine.step_exact(hart)
            for addr, _, _ in \
                    machine.write_trace[hart][writes_before:]:
                if not lo <= addr < hi:
                    raise RuntimeError(
                        f"exhaustive program wrote {addr:#x} "
                        f"outside window {lo:#x}..{hi:#x}")
            for suffix in dfs(machine, path_keys | {key}):
                if entry is None:
                    suffixes.add(suffix)
                else:
                    lst = list(suffix)
                    lst[i] = (entry,) + lst[i]
                    suffixes.add(tuple(lst))
        restore(machine, snap)
        result = frozenset(suffixes)
        memo[key] = result
        return result

    suffixes = dfs(base, frozenset())
    terminals = set()
    for suffix in suffixes:
        terminals.add(tuple(
            tuple(base.exact_trace[h][base_trace_len[h]:])
            + suffix[i] for i, h in enumerate(active)))
    return terminals, len(memo), outcomes


def collapse_poll_repeats(trace):
    """Collapse consecutive repetitions of a 2-instruction poll
    cycle (pc A, pc B, A, B, ...) to a single A,B pair, for
    MP trace-set membership.  Only exact pc-pair repeats with
    identical rd/value are collapsed."""
    out = []
    i = 0
    while i < len(trace):
        if i + 3 < len(trace) \
                and trace[i] == trace[i + 2] \
                and trace[i + 1] == trace[i + 3] \
                and trace[i][0] != trace[i + 1][0]:
            out.append(trace[i])
            out.append(trace[i + 1])
            i += 2
            while i + 1 < len(trace) \
                    and trace[i] == out[-2] \
                    and trace[i + 1] == out[-1]:
                i += 2
        else:
            out.append(trace[i])
            i += 1
    return tuple(out)


def gen_random_program(seed):
    """Seeded synchronised multi-hart program (same image all
    harts).  Private compute/store/load, AMO counter, LR/SC
    retry increment, spinlock section, publish+barrier+peer
    read.  All synchronisation through RAM; epilogue cleans
    the data window.  Returns assembly source."""
    rng = random.Random(seed)
    iters = rng.randint(6, 14)
    const_a = rng.randint(3, 97)
    const_b = rng.randint(5, 61)
    lock_rounds = rng.randint(2, 5)
    skew = rng.randint(0, 40)
    return f"""
start:
    csrr s0, hartid
    li   s1, 0x10000
    slli t0, s0, 11
    add  s1, s1, t0          # private base 0x10000+hart*0x800
    li   s2, 0x14000         # shared base
    addi s3, s0, {const_a}   # private accumulator seed
    li   s4, 0
    li   s5, {iters}
priv_loop:
    mul  s3, s3, s0
    addi s3, s3, {const_b}
    slli t0, s4, 3
    add  t1, s1, t0
    sd   s3, 0(t1)
    ld   t2, 0(t1)
    add  s3, s3, t2
    xori s3, s3, {rng.randint(1, 255)}
    addi s4, s4, 1
    bne  s4, s5, priv_loop
    li   s4, 0
    li   s5, {skew}
skew_loop:
    addi s3, s3, 1
    addi s4, s4, 1
    blt  s4, s5, skew_loop
    # AMO counter: old value is schedule-dependent, replay-exact
    addi t2, s0, 1
    amoadd.d s6, t2, (s2)
    sd   s6, 0x400(s1)
    # LR/SC increment of shared accum (0x14008) by hart+1
    li   s7, 0               # retry count
lrsc_loop:
    li   t1, 0x14008
    lr.d t3, (t1)
    addi t2, s0, 1
    add  t3, t3, t2
    sc.d t4, t3, (t1)
    beqz t4, lrsc_done
    addi s7, s7, 1
    jal  zero, lrsc_loop
lrsc_done:
    sd   s7, 0x408(s1)
    # Spinlock (0x14080) protecting locked counter (0x14088)
    li   s4, 0
    li   s5, {lock_rounds}
lock_loop:
    li   t1, 0x14080
    li   t2, 1
lock_acquire:
    amoswap.d t3, t2, (t1)
    bnez t3, lock_acquire
    li   t1, 0x14088
    ld   t3, 0(t1)
    addi t3, t3, 1
    sd   t3, 0(t1)
    li   t1, 0x14080
    sd   zero, 0(t1)
    addi s4, s4, 1
    bne  s4, s5, lock_loop
    # Publish private result, barrier, read all peer slots
    li   t1, 0x14100
    slli t0, s0, 6
    add  t1, t1, t0
    sd   s3, 0(t1)
    fence
    li   t1, 0x14010
    li   t2, 1
    amoadd.d t3, t2, (t1)
barrier_poll:
    li   t1, 0x14010
    ld   t3, 0(t1)
    li   t2, 4
    bne  t3, t2, barrier_poll
    li   s8, 0
    li   t1, 0x14100
    ld   t3, 0(t1)
    add  s8, s8, t3
    ld   t3, 0x40(t1)
    add  s8, s8, t3
    ld   t3, 0x80(t1)
    add  s8, s8, t3
    ld   t3, 0xC0(t1)
    add  s8, s8, t3
    sd   s8, 0x410(s1)
    sd   s3, 0x418(s1)
    cache clean, 0(s1)
    li   t1, 0x20
    add  t1, s1, t1
    cache clean, 0(t1)
    li   t1, 0x40
    add  t1, s1, t1
    cache clean, 0(t1)
    li   t1, 0x60
    add  t1, s1, t1
    cache clean, 0(t1)
    li   t1, 0x400
    add  t1, s1, t1
    cache clean, 0(t1)
""" + clean_ranges_epilogue(
        [(0x14000, 0x14020), (0x14080, 0x140A0),
         (0x14100, 0x14200)], suffix="_rnd")


def dispatch_words():
    """LenaOS dispatch program (multihart_golden.DISPATCH_SRC)
    with a cache-clean epilogue so final RAM is exact."""
    src = DISPATCH_SRC.replace(
        "halt:\n    ebreak\n",
        "halt:\n" + clean_ranges_epilogue(
            [(0x10000, 0x10100), (0x11000, 0x11100),
             (0x11800, 0x11880), (0x12000, 0x12020),
             (0x13000, 0x13100)], suffix="_disp"))
    if src == DISPATCH_SRC:
        raise RuntimeError("dispatch epilogue splice failed")
    words, _ = assemble(src)
    return words


def seeded_delays(seed, max_delay=90):
    rng = random.Random(seed)
    return tuple(rng.randint(0, max_delay) for _ in range(4))


LITMUS_DELAYS = [(0, 0, 0, 0), (0, 5, 0, 0), (5, 0, 0, 0),
                 (0, 25, 0, 0), (25, 0, 0, 0), (0, 70, 0, 0),
                 (70, 0, 0, 0), (3, 40, 0, 0)]


def run_suite(quick=False, log=print):
    """Full exact-diff suite.  Returns (passed, total, lines)."""
    ghdl = GhdlQuadTrace()
    lines = []
    passed = total = 0

    def record(name, ok, detail):
        nonlocal passed, total
        total += 1
        passed += bool(ok)
        lines.append(f"{'PASS' if ok else 'FAIL'} {name}: {detail}")
        log(lines[-1])

    # Litmus: exhaustive golden interleavings + RTL replay.
    delays = LITMUS_DELAYS[:4] if quick else LITMUS_DELAYS
    for name, src in LITMUS_SRC.items():
        words, _ = assemble(src)
        terminals, n_states, outcomes = \
            exhaustive_interleavings(words)
        allowed = tso_litmus.allowed_outcomes(tso_litmus.LITMUS[name])
        log(f"{name}: exhaustive SC interleavings: "
            f"{len(terminals)} distinct per-hart trace pairs, "
            f"{n_states} states, outcomes {sorted(outcomes)}; "
            f"TSO allowed {sorted(allowed)}")
        jobs = [dict(words=words, delays=d,
                     dump_lo=0x16000, dump_hi=0x17200)
                for d in delays]
        for d, rtl in zip(delays, ghdl.run_many(jobs)):
            ok, detail = diff_run(words, rtl, 0x16000, 0x17200)
            # Trace-set membership (MP modulo poll repeats).
            rtl_pair = (rtl.per_hart_trace(0),
                        rtl.per_hart_trace(1))
            member = (tuple(rtl_pair[0]), tuple(rtl_pair[1])) \
                in terminals
            if not member and name == "MP":
                collapsed = (collapse_poll_repeats(rtl_pair[0]),
                             collapse_poll_repeats(rtl_pair[1]))
                member = collapsed in {
                    (collapse_poll_repeats(a),
                     collapse_poll_repeats(b))
                    for a, b in terminals}
            outcome = (1, rtl.ram.get(0x16108, 0)) if name == "MP" \
                else (rtl.ram.get(0x16100, 0),
                      rtl.ram.get(0x16108, 0))
            tso_ok = tso_litmus.check_observed(name, outcome)
            if ok:
                record(f"litmus {name} delays={d}", member and tso_ok,
                       f"{detail}; outcome={outcome} "
                       f"trace-in-exhaustive-set={member}")
            else:
                # Non-replayable is only acceptable as a
                # TSO-allowed, SC-unreachable outcome (SB 0,0).
                record(f"litmus {name} delays={d}",
                       tso_ok and not member,
                       f"{detail}; outcome={outcome} "
                       f"(TSO-only, not SC-replayable)")

    # Seeded random synchronised programs x seeded delays.
    seeds = range(1, 5) if quick else range(1, 13)
    jobs = []
    meta = []
    for seed in seeds:
        words, _ = assemble(gen_random_program(seed))
        for dseed in (seed, 1000 + seed):
            d = seeded_delays(dseed)
            jobs.append(dict(words=words, delays=d,
                             dump_lo=0x10000, dump_hi=0x14200))
            meta.append((seed, d, words))
    for (seed, d, words), rtl in zip(meta, ghdl.run_many(jobs)):
        ok, detail = diff_run(words, rtl, 0x10000, 0x14200)
        record(f"random seed={seed} delays={d}", ok, detail)

    # LenaOS dispatch program.
    words = dispatch_words()
    dlist = [(0, 0, 0, 0), seeded_delays(77)]
    jobs = [dict(words=words, delays=d, dump_lo=0x10000,
                 dump_hi=0x14000) for d in dlist]
    for d, rtl in zip(dlist, ghdl.run_many(jobs)):
        ok, detail = diff_run(words, rtl, 0x10000, 0x14000)
        record(f"dispatch delays={d}", ok, detail)

    log(f"MULTIHART DIFF {passed}/{total} exact")
    return passed, total, lines


def main():
    quick = "--quick" in sys.argv
    passed, total, _ = run_suite(quick=quick)
    return 0 if passed == total else 1


if __name__ == "__main__":
    raise SystemExit(main())
