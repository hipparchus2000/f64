#!/usr/bin/env python3
"""Tests for tools/tso_litmus.py. Run: python3 -m unittest
tools.test_tso_litmus (from repo root) or python3
tools/test_tso_litmus.py."""
import subprocess
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from tso_litmus import (FENCE, LITMUS, Litmus, R, W,  # noqa: E402
                        allowed_outcomes, check_observed)


class TestAllowedOutcomes(unittest.TestCase):
    def test_mp(self):
        self.assertEqual(
            allowed_outcomes(LITMUS["MP"]),
            frozenset({(0, 0), (0, 1), (1, 1)}))

    def test_sb_both_read_old_allowed(self):
        self.assertEqual(
            allowed_outcomes(LITMUS["SB"]),
            frozenset({(0, 0), (0, 1), (1, 0), (1, 1)}))

    def test_sb_fence_kills_both_read_old(self):
        self.assertEqual(
            allowed_outcomes(LITMUS["SB+FENCE"]),
            frozenset({(0, 1), (1, 0), (1, 1)}))

    def test_lb(self):
        self.assertEqual(
            allowed_outcomes(LITMUS["LB"]),
            frozenset({(0, 0), (0, 1), (1, 0)}))

    def test_store_forwarding_and_fifo_drain(self):
        # Own buffered store forwards to own load; peer sees
        # stores in FIFO order, never flag before data (MP core
        # property in a 3-hart asymmetric shape, which also
        # pins hart-major outcome ordering).
        litmus = Litmus("custom", (
            (W("a", 1), R("a")),
            (W("b", 1),),
            (R("b"), R("a")),
        ))
        outcomes = allowed_outcomes(litmus)
        # Hart 0 always forwards its own store.
        self.assertTrue(all(o[0] == 1 for o in outcomes))
        # Hart 2 may see b=1 while a is still buffered on hart 0.
        self.assertIn((1, 1, 0), outcomes)
        self.assertIn((1, 0, 0), outcomes)
        self.assertIn((1, 1, 1), outcomes)

    def test_fence_drains_before_later_store_visible(self):
        # W x; FENCE; W y=1 with peer reading y then x: y=1
        # implies x=1 (fence ordered the first store out).
        litmus = Litmus("fenced-mp", (
            (W("x", 1), FENCE(), W("y", 1)),
            (R("y"), R("x")),
        ))
        self.assertNotIn((1, 0), allowed_outcomes(litmus))

    def test_bounds_raise(self):
        with self.assertRaises(ValueError):
            Litmus("wide", tuple((R("x"),) for _ in range(5)))
        with self.assertRaises(ValueError):
            Litmus("long", (tuple(R("x") for _ in range(9)),))
        with self.assertRaises(ValueError):
            Litmus("empty", ())


class TestCheckObserved(unittest.TestCase):
    def test_allowed_and_forbidden(self):
        self.assertTrue(check_observed("SB", (0, 0)))
        self.assertTrue(check_observed("MP", (0, 1)))
        self.assertFalse(check_observed("MP", (1, 0)))
        self.assertFalse(check_observed("SB+FENCE", (0, 0)))
        self.assertFalse(check_observed("LB", (1, 1)))

    def test_harness_errors_raise_not_forbidden(self):
        with self.assertRaises(KeyError):
            check_observed("NOPE", (0, 0))
        with self.assertRaises(ValueError):
            check_observed("MP", (1,))
        with self.assertRaises(ValueError):
            check_observed("MP", (1, 0, 0))

    def test_cli_exit_codes(self):
        tool = str(Path(__file__).resolve().parent / "tso_litmus.py")
        for argv, code in [
                (["--check", "SB", "0,0"], 0),
                (["--check", "MP", "1,0"], 1),
                (["--check", "MP", "1"], 2),
                (["--check", "NOPE", "0,0"], 2),
                ([], 0)]:
            proc = subprocess.run(
                [sys.executable, tool, *argv],
                capture_output=True, text=True)
            self.assertEqual(proc.returncode, code, argv)


if __name__ == "__main__":
    unittest.main()
