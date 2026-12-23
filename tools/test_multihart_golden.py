#!/usr/bin/env python3
"""Tests for tools/multihart_golden.py.  Run:
python3 tools/test_multihart_golden.py (from repo root)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "golden"))
from f64_asm import assemble            # noqa: E402
from f64_model import F64, IRQ          # noqa: E402
import run_quad_litmus                  # noqa: E402
import run_quad_tb                      # noqa: E402
import tso_litmus                       # noqa: E402
from multihart_golden import (          # noqa: E402
    DISPATCH_COUNTS_ADDR, DISPATCH_DONE_ADDR, DISPATCH_JOBS,
    DISPATCH_MAILBOX_ADDR, DISPATCH_RESULTS_ADDR, MultiHartGolden,
    SmpDispatchSim, diff_traces, format_trace, parse_trace,
    run_dispatch,
)


def run_src(src, schedule="round-robin", max_steps=200_000,
            dispatch_traps=False, harts=4):
    words, _ = assemble(src)
    machine = MultiHartGolden(harts=harts,
                              dispatch_traps=dispatch_traps)
    machine.load_program(words)
    result = machine.run(max_steps=max_steps, schedule=schedule)
    return machine, result


class TestHarnessBasics(unittest.TestCase):
    def test_bounds(self):
        for bad in (0, 5, -1):
            with self.assertRaises(ValueError):
                MultiHartGolden(harts=bad)
        machine = MultiHartGolden(harts=2)
        with self.assertRaises(ValueError):
            machine.run(schedule=[0, 2])
        with self.assertRaises(ValueError):
            machine.run(schedule=[])

    def test_hartid_csr_and_shared_uart(self):
        machine, result = run_src("""
start:
    csrr s0, hartid
    li   t1, 0x10000
    slli t0, s0, 3
    add  t1, t1, t0
    sd   s0, 0(t1)
    addi t0, s0, 48
    li   t1, uart_data
    sd   t0, 0(t1)
    ebreak
""")
        self.assertTrue(result["complete"], result)
        self.assertEqual([machine.peek64(0x10000 + 8 * h)
                          for h in range(4)], [0, 1, 2, 3])
        # One shared UART: all four digits, order is schedule's.
        self.assertEqual(sorted(machine.cpus[0].uart_out),
                         list(b"0123"))

    def test_single_hart_matches_plain_golden(self):
        # The wrapper must not perturb single-hart semantics:
        # identical commit trace and registers vs plain F64.
        src = """
start:
    li   t0, 0
    li   t1, 100
    li   t2, 0
loop:
    add  t2, t2, t0
    addi t0, t0, 1
    bne  t0, t1, loop
    li   t3, 0x10000
    sd   t2, 0(t3)
    ebreak
"""
        words, _ = assemble(src)
        plain = F64(mem_size=256 * 1024)
        plain.load_program(words)
        self.assertEqual(plain.run(10_000), "ebreak")
        machine, result = run_src(src, harts=1)
        self.assertTrue(result["complete"], result)
        self.assertEqual(
            [(pc, rd, v) for _, _, pc, rd, v
             in machine.global_trace], plain.trace)
        self.assertEqual(machine.cpus[0].regs, plain.regs)
        self.assertEqual(machine.peek64(0x10000), 4950)

    def test_fault_reported_not_swallowed(self):
        machine = MultiHartGolden(harts=2)
        machine.load_program([0])  # illegal instruction
        result = machine.run(100)
        self.assertFalse(result["complete"])
        self.assertEqual(sorted(result["faults"]), [0, 1])


class TestPerHartInterrupts(unittest.TestCase):
    def test_pending_bits_are_per_hart(self):
        # Regression pin for the golden model's hart-0 hardcoding:
        # msip[2], mtimecmp[1] and PLIC context 2 must pend only
        # on their own hart.
        machine = MultiHartGolden(harts=4)
        machine.cpus[0].msip[2] = 1
        machine.cpus[0].soc_mtimecmp[1] = 0  # mtime >= 0: expired
        machine.cpus[0].plic_priority[1] = 3
        machine.cpus[0].plic_enable[2] = 1 << 1  # UART source
        machine.cpus[0].uart_in += b"x"
        pending = [c._hw_pending_bits() for c in machine.cpus]
        self.assertEqual(pending[0], 0)
        self.assertEqual(pending[1], 1 << IRQ["ST"])
        self.assertEqual(pending[2],
                         (1 << IRQ["SS"]) | (1 << IRQ["SE"]))
        self.assertEqual(pending[3], 0)

    def test_ipi_and_timer_handlers_on_own_harts(self):
        # Hart 0 rings msip[2]; mtimecmp[3] preset to expire.
        # Only hart 2 may take SS, only hart 3 ST.  Handler
        # records cause code per hart, disarms both sources.
        src = """
start:
    csrr s0, hartid
    la   t0, handler
    csrw stvec, t0
    li   t0, 34
    csrw sie, t0
    li   t0, 1
    csrw sstatus, t0
    bnez s0, wait_done
    li   t1, msip2
    li   t0, 1
    sd   t0, 0(t1)
wait_ack:
    li   t1, 0x10010
    ld   t0, 0(t1)
    beqz t0, wait_ack
    li   t1, 0x10018
    ld   t0, 0(t1)
    beqz t0, wait_ack
    li   t1, 0x10100
    li   t0, 1
    sd   t0, 0(t1)
    jal  zero, halt
wait_done:
    li   t1, 0x10100
    ld   t0, 0(t1)
    beqz t0, wait_done
halt:
    csrw stvec, zero
    ebreak
handler:
    csrr t0, scause
    li   t1, 0x10000
    csrr t2, hartid
    slli t3, t2, 3
    add  t1, t1, t3
    andi t0, t0, 15
    sd   t0, 0(t1)
    li   t1, msip0
    slli t3, t2, 3
    add  t1, t1, t3
    sd   zero, 0(t1)
    li   t1, mtimecmp0
    slli t3, t2, 3
    add  t1, t1, t3
    li   t0, -1
    sd   t0, 0(t1)
    eret
"""
        words, _ = assemble(src)
        machine = MultiHartGolden(harts=4, dispatch_traps=True)
        machine.load_program(words)
        machine.cpus[0].soc_mtimecmp[3] = 60
        result = machine.run(50_000)
        self.assertTrue(result["complete"], result)
        causes = [machine.peek64(0x10000 + 8 * h) for h in range(4)]
        self.assertEqual(causes, [0, 0, IRQ["SS"], IRQ["ST"]])
        self.assertEqual(machine.cpus[0].msip, [0, 0, 0, 0])


class TestAtomicsAndLocks(unittest.TestCase):
    LRSC_SRC = """
start:
    csrr s0, hartid
    li   t0, 1
    beq  s0, t0, peer
    bnez s0, halt
    li   t1, 0x10000
    lr.d s1, (t1)
    li   t1, 0x10100
    li   t0, 1
    sd   t0, 0(t1)
wait_peer:
    li   t1, 0x10108
    ld   t0, 0(t1)
    beqz t0, wait_peer
    li   t1, 0x10000
    li   t0, 7
    sc.d s2, t0, (t1)
    li   t1, 0x10110
    sd   s2, 0(t1)
halt:
    ebreak
peer:
    li   t1, 0x10100
wait_flag:
    ld   t0, 0(t1)
    beqz t0, wait_flag
    li   t1, PEER_ADDR
    sd   zero, 0(t1)
    li   t1, 0x10108
    li   t0, 1
    sd   t0, 0(t1)
    ebreak
"""

    def test_peer_same_value_store_drops_reservation(self):
        # Peer stores the *same* value (0) into the reserved
        # 32-byte line: snoop invalidate must still fail the SC.
        machine, result = run_src(
            self.LRSC_SRC.replace("PEER_ADDR", "0x10008"))
        self.assertTrue(result["complete"], result)
        self.assertEqual(machine.peek64(0x10110), 1)  # SC failed
        self.assertEqual(machine.peek64(0x10000), 0)

    def test_peer_other_line_store_keeps_reservation(self):
        machine, result = run_src(
            self.LRSC_SRC.replace("PEER_ADDR", "0x10020"))
        self.assertTrue(result["complete"], result)
        self.assertEqual(machine.peek64(0x10110), 0)  # SC succeeded
        self.assertEqual(machine.peek64(0x10000), 7)

    def test_amoswap_spinlock_counter_exact(self):
        # BSP SpinLockRaw shape: amoswap acquire, plain store
        # release, holder-count check inside the critical section.
        machine, result = run_src("""
start:
    csrr s0, hartid
    li   s1, 0
    li   s2, 50
loop:
    li   t1, 0x10000
    li   t0, 1
acquire:
    amoswap.d t2, t0, (t1)
    bnez t2, acquire
    li   t1, 0x10008
    li   t0, 1
    amoadd.d t2, t0, (t1)
    bnez t2, overlap
    li   t1, 0x10010
    ld   t0, 0(t1)
    addi t0, t0, 1
    sd   t0, 0(t1)
    li   t1, 0x10008
    li   t0, -1
    amoadd.d t2, t0, (t1)
    li   t1, 0x10000
    sd   zero, 0(t1)
    addi s1, s1, 1
    bne  s1, s2, loop
    ebreak
overlap:
    li   t1, 0x10018
    li   t0, 1
    sd   t0, 0(t1)
    ebreak
""", schedule=11)
        self.assertTrue(result["complete"], result)
        self.assertEqual(machine.peek64(0x10010), 200)
        self.assertEqual(machine.peek64(0x10018), 0)
        self.assertEqual(machine.peek64(0x10000), 0)


class TestQuadProgramAndLitmus(unittest.TestCase):
    def test_quad_tb_program_same_ram_checks(self):
        # The exact image tools/run_quad_tb.py runs on quad RTL:
        # mailbox+IPI release, turn-sequenced AMO, shared
        # inference/blitter.  Same RAM checks as tb_quad_top.
        words, _ = assemble(run_quad_tb.SRC)
        for schedule in ("round-robin", 7):
            machine = MultiHartGolden(harts=4)
            machine.load_program(words)
            result = machine.run(300_000, schedule=schedule)
            self.assertTrue(result["complete"], result)
            for h in range(4):
                self.assertEqual(
                    machine.peek64(0x11000 + 0x40 * h), 0xA000 + h)
                self.assertEqual(
                    machine.peek64(0x15000 + 0x40 * h), 1)
            self.assertEqual(machine.peek64(0x16100), 4)
            self.assertEqual(machine.peek64(0x16108), 4)
            self.assertEqual(machine.peek64(0x16000), 29)
            self.assertEqual(machine.peek64(0x16008), 0x4D00000000)
            self.assertEqual(machine.peek64(0x16010), 1)
            self.assertEqual(machine.peek64(0x16018),
                             0xFFFFFFFFFF112233)

    def test_litmus_outcomes_within_tso_allowed(self):
        # SC-interleaved golden outcomes must be a subset of the
        # TSO allowed set.  SB (0,0) is TSO-allowed but
        # unreachable here (no store buffers) -- asserted as a
        # documented semantics difference, not a failure.
        schedules = ["round-robin", [0, 1], [1, 0],
                     [1, 1, 1, 1, 1, 1, 0], 1, 2, 3, 4, 5]
        for name, src in run_quad_litmus.PROGRAMS.items():
            words, _ = assemble(src)
            outcomes = set()
            for schedule in schedules:
                machine = MultiHartGolden(harts=4)
                machine.load_program(words)
                result = machine.run(50_000, schedule=schedule)
                self.assertTrue(result["complete"], (name, result))
                r0 = machine.peek64(0x16100)
                r1 = machine.peek64(0x16108)
                outcomes.add((1, r1) if name == "MP" else (r0, r1))
            allowed = tso_litmus.allowed_outcomes(
                tso_litmus.LITMUS[name])
            self.assertTrue(outcomes <= allowed,
                            (name, outcomes, allowed))
            if name == "MP":
                self.assertEqual(outcomes, {(1, 1)})
            if name == "SB":
                self.assertNotIn((0, 0), outcomes)
                self.assertIn((0, 0), allowed)


class TestDispatchProgram(unittest.TestCase):
    def test_dispatch_exactly_once_all_schedules(self):
        for schedule in ("round-robin", 1, 2, 3,
                         [0, 0, 0, 1, 2, 3], [3, 2, 1, 0]):
            machine, result = run_dispatch(schedule=schedule)
            self.assertTrue(result["complete"], (schedule, result))
            for i in range(DISPATCH_JOBS):
                arg = i + 3
                self.assertEqual(
                    machine.peek64(DISPATCH_RESULTS_ADDR + 16 * i),
                    arg * arg + arg)
                self.assertIn(
                    machine.peek64(DISPATCH_RESULTS_ADDR + 16 * i + 8),
                    (1, 2, 3, 4))
                self.assertEqual(
                    machine.peek64(DISPATCH_COUNTS_ADDR + 8 * i), 1)
            self.assertEqual(machine.peek64(DISPATCH_DONE_ADDR),
                             DISPATCH_JOBS)
            self.assertEqual(machine.cpus[0].msip, [0, 0, 0, 0])
            for h in range(1, 4):
                base = DISPATCH_MAILBOX_ADDR + 64 * h
                self.assertEqual(machine.peek64(base), 3)  # RUNNING
                self.assertEqual(machine.peek64(base + 40),
                                 machine.peek64(base + 32))  # ack=gen


class TestTraceDiff(unittest.TestCase):
    def test_format_parse_roundtrip_and_determinism(self):
        m1, _ = run_dispatch(schedule=42)
        m2, _ = run_dispatch(schedule=42)
        self.assertIsNone(diff_traces(m1.global_trace,
                                      m2.global_trace))
        lines = format_trace(m1.global_trace)
        self.assertEqual(parse_trace(lines), m1.global_trace)
        self.assertIsNone(diff_traces(
            m1.global_trace, parse_trace(lines), mode="per-hart"))

    def test_diff_detects_schedule_divergence(self):
        m1, _ = run_dispatch(schedule="round-robin")
        m2, _ = run_dispatch(schedule=[0, 0, 0, 1, 2, 3])
        self.assertIsNotNone(diff_traces(m1.global_trace,
                                         m2.global_trace))
        # Per-hart projection still differs: claim indices (hence
        # committed values) are schedule-dependent.  This is why
        # per-hart exact diff is not an RTL comparison either.
        self.assertIsNotNone(diff_traces(
            m1.global_trace, m2.global_trace, mode="per-hart"))
        with self.assertRaises(ValueError):
            diff_traces([], [], mode="bogus")


class TestDispatchSim(unittest.TestCase):
    def test_bounds_and_release(self):
        with self.assertRaises(ValueError):
            SmpDispatchSim(harts=5)
        sim = SmpDispatchSim()
        with self.assertRaises(RuntimeError):
            sim.release_secondary(0)  # boot hart already running
        with self.assertRaises(ValueError):
            sim.release_secondary(4)
        self.assertEqual(sim.release_secondary(1), 1)
        with self.assertRaises(RuntimeError):
            sim.release_secondary(1)
        with self.assertRaises(ValueError):
            sim.submit(1, affinity_mask=0)
        with self.assertRaises(ValueError):
            sim.submit(0)

    def test_parked_hart_runs_nothing_until_released(self):
        sim = SmpDispatchSim()
        task = sim.submit(3, affinity_mask=0b0100)  # hart 2 only
        for _ in range(5):
            sim.tick()
        self.assertEqual(sim.completed, [])
        sim.release_secondary(2)
        sim.run_until_idle()
        self.assertEqual([(t, h) for t, h, _ in sim.completed],
                         [(task, 2)])

    def test_affinity_never_violated_by_stealing(self):
        sim = SmpDispatchSim()
        for h in range(1, 4):
            sim.release_secondary(h)
        pinned = [sim.submit(2, affinity_mask=0b1000)
                  for _ in range(3)]
        free = [sim.submit(1) for _ in range(4)]
        sim.run_until_idle()
        done = {t: h for t, h, _ in sim.completed}
        self.assertEqual(len(done), 7)  # exactly once
        for task in pinned:
            self.assertEqual(done[task], 3)
        for task in free:
            self.assertIn(done[task], range(4))

    def test_steal_on_idle_after_release(self):
        sim = SmpDispatchSim()
        tasks = [sim.submit(4) for _ in range(4)]  # all queue hart 0
        for h in range(1, 4):
            sim.release_secondary(h)
        sim.run_until_idle()
        done = {t: h for t, h, _ in sim.completed}
        self.assertEqual(sorted(done), tasks)
        # Work spread by stealing, not all left on hart 0.
        self.assertGreater(len(set(done.values())), 1)

    def test_shootdown_generation_ack(self):
        sim = SmpDispatchSim()
        for h in range(1, 4):
            sim.release_secondary(h)
        gen = sim.shootdown(0b1110)
        self.assertEqual(gen, 1)
        self.assertFalse(sim.shootdown_complete())
        self.assertEqual(sim.shootdown_missing(), [1, 2, 3])
        sim.tick()
        self.assertTrue(sim.shootdown_complete())
        # Parked hart excluded; release acks current generation.
        sim2 = SmpDispatchSim()
        sim2.shootdown(0b1111)
        self.assertEqual(sim2.shootdown_missing(), [0])
        sim2.tick()
        self.assertTrue(sim2.shootdown_complete())
        sim2.release_secondary(1)
        self.assertTrue(sim2.shootdown_complete())


if __name__ == "__main__":
    unittest.main()
