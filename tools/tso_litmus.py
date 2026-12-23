#!/usr/bin/env python3
"""TSO litmus checker for the F64 multicore (C2) contract.

Why this exists: the golden model (`golden/f64_model.py`) is a
single core — `F64(hart_id=...)` sets the hartid CSR, but each
instance owns its memory, msip/mtimecmp slots and PLIC, so four
instances do not make a quad. Until a multi-hart golden model
exists (proposal in docs/SMP-BSP.md, "Golden multicore"), the
architectural memory-model spec the RTL must meet is pinned
here as an executable checker: an operational TSO machine
(per-hart FIFO store buffers over one coherent memory) explored
exhaustively over all interleavings, giving the exact allowed
outcome set for each litmus. An RTL testbench (or a future
multi-hart golden model) runs a litmus, records the register
outcome, and asks this checker whether TSO allows it:

    python3 tools/tso_litmus.py                 # print all tables
    python3 tools/tso_litmus.py --check SB 0,0  # exit 0: allowed
    python3 tools/tso_litmus.py --check MP 1,0  # exit 1: forbidden

Model rules (x86-TSO shape, DECISIONS/COHERENCE-SLICE basis):
- Each hart executes its ops in program order. A store enters
  the hart's FIFO store buffer; it becomes visible to peers
  only when it drains (oldest first) into shared memory.
  Drain timing is nondeterministic — every interleaving of
  hart steps and drains is explored.
- A load reads the newest matching entry in its own store
  buffer (store forwarding), else shared memory. Loads are
  never reordered with earlier loads or stores (no load
  speculation is visible architecturally; the OOO core must
  replay/squash to preserve this — LB forbids (1,1)).
- FENCE executes only with an empty store buffer (it drains
  first), so it orders stores before later loads/stores.
- One coherent memory: once a store drains, every later load
  of that address on any hart sees it or a newer store
  (SWMR/coherence is assumed, this checker tests ordering).
- No atomics/RMW, MMIO, DMA or TLB effects here; those have
  their own contracts (AMO serialised at L2, DMA coherent,
  MMIO stalls — docs/SMP-BSP.md). Initial memory is all-zero;
  addresses are symbolic names, values small ints.

Litmus outcomes are the tuple of load results in program order
across harts (hart 0's loads first). Bounds: at most 4 harts,
8 ops per hart, 200k explored states — exceeding a bound raises
rather than silently truncating the outcome set.
"""

from __future__ import annotations

import argparse
import sys
from collections import deque
from dataclasses import dataclass

MAX_HARTS = 4
MAX_OPS_PER_HART = 8
MAX_STATES = 200_000


@dataclass(frozen=True)
class Op:
    """One litmus operation: W addr=value | R addr | FENCE."""

    kind: str  # "W", "R" or "FENCE"
    addr: str = ""
    value: int = 0

    def __post_init__(self):
        if self.kind not in ("W", "R", "FENCE"):
            raise ValueError(f"bad op kind {self.kind!r}")
        if self.kind in ("W", "R") and not self.addr:
            raise ValueError(f"{self.kind} needs an address")


def W(addr: str, value: int) -> Op:
    return Op("W", addr, value)


def R(addr: str) -> Op:
    return Op("R", addr)


def FENCE() -> Op:
    return Op("FENCE")


@dataclass(frozen=True)
class Litmus:
    name: str
    harts: tuple  # tuple[tuple[Op, ...], ...]
    note: str = ""

    def __post_init__(self):
        if not 1 <= len(self.harts) <= MAX_HARTS:
            raise ValueError(f"{self.name}: {len(self.harts)} harts")
        for prog in self.harts:
            if len(prog) > MAX_OPS_PER_HART:
                raise ValueError(f"{self.name}: program too long")

    @property
    def load_count(self) -> int:
        return sum(op.kind == "R" for prog in self.harts for op in prog)


# The classic trio, plus fenced SB (the fence must kill the
# both-read-old outcome — that is the BSP lock/barrier shape:
# publish, fence, then observe).
LITMUS = {
    "MP": Litmus(
        "MP",
        (
            (W("data", 1), W("flag", 1)),
            (R("flag"), R("data")),
        ),
        "message passing: flag=1 must imply data=1; "
        "(flag,data)=(1,0) forbidden, (0,1) allowed",
    ),
    "SB": Litmus(
        "SB",
        (
            (W("x", 1), R("y")),
            (W("y", 1), R("x")),
        ),
        "store buffering: both-read-old (0,0) allowed under TSO",
    ),
    "SB+FENCE": Litmus(
        "SB+FENCE",
        (
            (W("x", 1), FENCE(), R("y")),
            (W("y", 1), FENCE(), R("x")),
        ),
        "fenced SB: (0,0) forbidden",
    ),
    "LB": Litmus(
        "LB",
        (
            (R("x"), W("y", 1)),
            (R("y"), W("x", 1)),
        ),
        "load buffering: (1,1) forbidden (loads not reordered)",
    ),
}


def allowed_outcomes(litmus: Litmus) -> frozenset:
    """Exhaustively explore all TSO executions of `litmus`.

    State: (pc per hart, store buffer per hart, memory,
    load results so far). Buffers/memory/results are frozen
    into hashable tuples; identical states are merged, which
    is sound because the future depends only on the state.
    Returns the frozenset of complete load-result tuples.
    """
    n = len(litmus.harts)
    # Memory as a sorted tuple of (addr, value); absent = 0.
    # Load results are kept per hart and flattened hart-major
    # at the end: execution order must not change which load a
    # result belongs to.
    init = ((0,) * n, ((),) * n, (), ((),) * n)
    seen = {init}
    queue = deque([init])
    outcomes = set()
    while queue:
        pcs, buffers, memory, results = queue.popleft()
        if len(seen) > MAX_STATES:
            raise RuntimeError(
                f"{litmus.name}: state bound {MAX_STATES} exceeded")
        mem = dict(memory)
        if all(pcs[h] == len(litmus.harts[h]) and not buffers[h]
               for h in range(n)):
            outcomes.add(tuple(v for per_hart in results for v in per_hart))
            continue
        successors = []
        for h in range(n):
            # Drain oldest buffered store into memory.
            if buffers[h]:
                (addr, value), rest = buffers[h][0], buffers[h][1:]
                new_mem = dict(mem)
                new_mem[addr] = value
                successors.append((
                    pcs,
                    buffers[:h] + (rest,) + buffers[h + 1:],
                    tuple(sorted(new_mem.items())),
                    results,
                ))
            # Execute this hart's next op.
            if pcs[h] >= len(litmus.harts[h]):
                continue
            op = litmus.harts[h][pcs[h]]
            new_pcs = pcs[:h] + (pcs[h] + 1,) + pcs[h + 1:]
            if op.kind == "W":
                successors.append((
                    new_pcs,
                    buffers[:h] + (buffers[h] + ((op.addr, op.value),),)
                    + buffers[h + 1:],
                    memory,
                    results,
                ))
            elif op.kind == "R":
                value = mem.get(op.addr, 0)
                for addr, buffered in reversed(buffers[h]):
                    if addr == op.addr:
                        value = buffered
                        break
                successors.append((
                    new_pcs, buffers, memory,
                    results[:h] + (results[h] + (value,),)
                    + results[h + 1:],
                ))
            else:  # FENCE: only with an empty store buffer
                if not buffers[h]:
                    successors.append((new_pcs, buffers, memory, results))
        for state in successors:
            if state not in seen:
                seen.add(state)
                queue.append(state)
    return frozenset(outcomes)


def check_observed(name: str, outcome) -> bool:
    """True iff `outcome` (load results, hart-major order) is a
    TSO-allowed result of litmus `name`. Raises KeyError for an
    unknown litmus and ValueError for a wrong-length outcome —
    a harness bug must not read as "forbidden outcome"."""
    litmus = LITMUS[name]
    outcome = tuple(outcome)
    if len(outcome) != litmus.load_count:
        raise ValueError(
            f"{name}: outcome {outcome} has {len(outcome)} loads, "
            f"expected {litmus.load_count}")
    return outcome in allowed_outcomes(litmus)


def format_table() -> str:
    lines = []
    for name, litmus in LITMUS.items():
        allowed = sorted(allowed_outcomes(litmus))
        lines.append(f"{name}: {litmus.note}")
        lines.append(
            "  allowed: "
            + " ".join(str(o) for o in allowed))
    return "\n".join(lines)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument(
        "--check", nargs=2, metavar=("LITMUS", "OUTCOME"),
        help="check one observed outcome, e.g. --check SB 0,0; "
             "exit 0 allowed, 1 forbidden, 2 usage error")
    args = parser.parse_args(argv)
    if args.check:
        name, raw = args.check
        try:
            outcome = tuple(int(v) for v in raw.split(",") if v != "")
            allowed = check_observed(name, outcome)
        except (KeyError, ValueError) as exc:
            print(f"error: {exc}", file=sys.stderr)
            return 2
        print(f"{name} {outcome}: {'allowed' if allowed else 'FORBIDDEN'}")
        return 0 if allowed else 1
    print(format_table())
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
