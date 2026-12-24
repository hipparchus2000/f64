#!/usr/bin/env python3
"""Tests for tools/multihart_diff.py.  Run:
python3 tools/test_multihart_diff.py (from repo root).

Pure tests pin the trace parser, exact-step convention,
exhaustive interleaving outcome sets, poll collapse and the
seeded generator/scheduler.  GHDL tests exact-replay litmus,
one seeded random program (regression: orphaned coh token
deadlock + SC-fail reservation timing, both found by this
harness) and the LenaOS dispatch program against RTL.
Full suite: python3 tools/multihart_diff.py (50 runs)."""
import os
import sys
import unittest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(
    os.path.dirname(os.path.dirname(os.path.abspath(__file__))),
    "golden"))
from f64_asm import assemble  # noqa: E402
import multihart_diff as md  # noqa: E402
import tso_litmus  # noqa: E402


class TestParserAndExactStep(unittest.TestCase):
    def test_parse_trace_and_state(self):
        rtl = md.RtlRun(
            "C 10 0 0 0000000000000000 8 "
            "00000000000000000000000000000000\n"
            "C 10 1 0 0000000000000000 8 "
            "00000000000000000000000000000001\n"
            "S 11 0 0000000000010000\n"
            "W 12 0 0000000000010000 8 000000000000000A\n"
            "F 13 1 0000000000010000 "
            + "00" * 31 + "0A\n"
            "D 14 0000000000010000 0000000A\n",
            "HALTED 1111\nCYCLES 20\n"
            "COH_STATE 00 REQ 0000 GRANT 0000 SNOOP 0000 "
            "ACK 0000 INSTALL_ACK 1111 REQ_ID 0000 "
            "MMIO_REQ 0000 MMIO_GRANT 0000\n"
            "MMIO_CONFLICTS 00000000\n"
            "PC 0 000000000000001C\nCAUSE 0 0000000000000003\n"
            "REG 0 8 0000000000000000\n"
            "M 0000000000010000 000000000000000A\n")
        self.assertEqual(rtl.instret(0), 1)
        self.assertEqual(rtl.per_hart_trace(1), [(0, 8, 1)])
        self.assertEqual(rtl.store_commits, [(11, 0, 0x10000)])
        self.assertEqual(rtl.ram[0x10000], 10)
        with self.assertRaises(ValueError):
            md.RtlRun("X 1 2 3\n", "")
        with self.assertRaises(ValueError):
            md.RtlRun("", "BOGUS 1\n")

    def test_exact_step_pads_no_write_instructions(self):
        words, _ = assemble("""
start:
    li   t0, 5
    beqz t0, start
    fence
    ebreak
""")
        machine = md.ExactGolden(harts=1)
        machine.load_program(words)
        entries = []
        while True:
            entry = machine.step_exact(0)
            if entry is None:
                break
            entries.append(entry)
        self.assertTrue(machine.halted[0])
        self.assertEqual([rd for _, rd, _ in entries],
                         [5, -1, -1])  # li, branch, fence
        self.assertEqual(machine.cpus[0].instret, 3)

    def test_collapse_poll_repeats(self):
        poll = [(0x10, 28, 0), (0x14, -1, 0)]
        trace = [(0, 8, 1)] + poll * 5 + [(0x18, 9, 1)]
        self.assertEqual(
            md.collapse_poll_repeats(trace),
            ((0, 8, 1), (0x10, 28, 0), (0x14, -1, 0),
             (0x18, 9, 1)))
        # Non-repeating traces are unchanged.
        self.assertEqual(md.collapse_poll_repeats(trace[:1]),
                         ((0, 8, 1),))


class TestExhaustiveLitmus(unittest.TestCase):
    def test_outcome_sets_are_sc_subsets_of_tso(self):
        expected = {
            "MP": {(1, 1)},
            "SB": {(0, 1), (1, 0), (1, 1)},  # (0,0) TSO-only
            "LB": {(0, 0), (0, 1), (1, 0)},  # (1,1) forbidden
        }
        for name, src in md.LITMUS_SRC.items():
            words, _ = assemble(src)
            terminals, n_states, outcomes = \
                md.exhaustive_interleavings(words)
            self.assertEqual(outcomes, expected[name], name)
            allowed = tso_litmus.allowed_outcomes(
                tso_litmus.LITMUS[name])
            self.assertTrue(outcomes <= allowed, name)
            self.assertGreater(len(terminals), 1, name)
            self.assertGreater(n_states, 100, name)


class TestGeneratorAndScheduler(unittest.TestCase):
    def test_random_program_deterministic_and_golden_exact(self):
        self.assertEqual(md.gen_random_program(7),
                         md.gen_random_program(7))
        self.assertNotEqual(md.gen_random_program(7),
                            md.gen_random_program(8))
        words, _ = assemble(md.gen_random_program(7))
        for schedule in ("round-robin", 3, [0, 0, 1, 2, 3]):
            machine = md.ExactGolden(harts=4)
            machine.load_program(words)
            result = machine.run(500_000, schedule=schedule)
            self.assertTrue(result["complete"], result)
            # Schedule-independent final shared state.
            self.assertEqual(machine.peek64(0x14000), 10)
            self.assertEqual(machine.peek64(0x14008), 10)
            self.assertEqual(machine.peek64(0x14010), 4)
            self.assertEqual(machine.peek64(0x14080), 0)

    def test_seeded_delays_deterministic_bounds(self):
        self.assertEqual(md.seeded_delays(42),
                         md.seeded_delays(42))
        for seed in range(20):
            delays = md.seeded_delays(seed)
            self.assertEqual(len(delays), 4)
            self.assertTrue(all(0 <= d <= 90 for d in delays))


class TestRtlExactReplay(unittest.TestCase):
    """GHDL integration: exact replay vs quad RTL."""

    @classmethod
    def setUpClass(cls):
        cls.ghdl = md.GhdlQuadTrace()

    def test_litmus_replay_and_trace_membership(self):
        jobs, meta = [], []
        for name, src in md.LITMUS_SRC.items():
            words, _ = assemble(src)
            jobs.append(dict(words=words, delays=(0, 70, 0, 0),
                             dump_lo=0x16000, dump_hi=0x17200))
            meta.append((name, words))
        for (name, words), rtl in zip(
                meta, self.ghdl.run_many(jobs)):
            ok, detail = md.diff_run(words, rtl, 0x16000, 0x17200)
            self.assertTrue(ok, f"{name}: {detail}")
            terminals, _, _ = md.exhaustive_interleavings(words)
            pair = (tuple(rtl.per_hart_trace(0)),
                    tuple(rtl.per_hart_trace(1)))
            member = pair in terminals or (
                md.collapse_poll_repeats(pair[0]),
                md.collapse_poll_repeats(pair[1])) in {
                    (md.collapse_poll_repeats(a),
                     md.collapse_poll_repeats(b))
                    for a, b in terminals}
            self.assertTrue(member, f"{name} trace not in "
                                    f"exhaustive SC set")

    def test_random_seed1_deadlock_and_sc_regression(self):
        # Regression: seed 1 deadlocked all four harts at the
        # first AMOADD (orphaned coh grant token, fabric
        # install-ack wait) and then diverged on SC-fail
        # reservation timing.  Both fixed in rtl/f64_core.vhd;
        # this run must exact-replay.
        words, _ = assemble(md.gen_random_program(1))
        rtl = self.ghdl.run(words, delays=(17, 72, 8, 32),
                            dump_lo=0x10000, dump_hi=0x14200)
        ok, detail = md.diff_run(words, rtl, 0x10000, 0x14200)
        self.assertTrue(ok, detail)

    def test_dispatch_replay(self):
        words = md.dispatch_words()
        rtl = self.ghdl.run(words, delays=md.seeded_delays(77),
                            dump_lo=0x10000, dump_hi=0x14000)
        ok, detail = md.diff_run(words, rtl, 0x10000, 0x14000)
        self.assertTrue(ok, detail)

    def test_replay_detects_corrupted_trace(self):
        # Negative control: flip one committed value; replay
        # must diverge, not pass.
        words, _ = assemble(md.LITMUS_SRC["SB"])
        rtl = self.ghdl.run(words, delays=(0, 0, 0, 0),
                            dump_lo=0x16000, dump_hi=0x17200)
        cycle, hart, slot, pc, rd, value = rtl.commits[5]
        rtl.commits[5] = (cycle, hart, slot, pc, rd, value ^ 1)
        ok, detail = md.diff_run(words, rtl, 0x16000, 0x17200)
        self.assertFalse(ok)
        self.assertIn("divergence", detail)


if __name__ == "__main__":
    unittest.main()
