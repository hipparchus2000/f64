#!/usr/bin/env python3
"""Compile and run the coherence slice C1 testbench with GHDL.

Simulation only (docs/COHERENCE-SLICE.md): builds
rtl/coherence/f64_coherence_pkg.vhd, f64_l2_directory.vhd and
tb_coherence.vhd in a temporary work directory, elaborates and runs
tb_coherence, and reports PASS/FAIL. Exit code 0 only on a clean PASS
(no assertion errors/failures in the GHDL output).

GHDL lookup: $GHDL, then ~/workspace/tools/ghdl/root/usr/bin/ghdl
(the local extracted copy), then PATH.
"""
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
SOURCES = [
    ROOT / "rtl/coherence/f64_coherence_pkg.vhd",
    ROOT / "rtl/coherence/f64_l2_directory.vhd",
    ROOT / "rtl/coherence/tb_coherence.vhd",
]


def ghdl_path() -> str:
    env = os.environ.get("GHDL")
    if env:
        return env
    local = Path.home() / "workspace/tools/ghdl/root/usr/bin/ghdl"
    if local.exists():
        return str(local)
    return shutil.which("ghdl") or "ghdl"


def run(cmd: list[str]) -> subprocess.CompletedProcess:
    print("+", " ".join(cmd), flush=True)
    return subprocess.run(cmd, capture_output=True, text=True)


def main() -> int:
    ghdl = ghdl_path()
    with tempfile.TemporaryDirectory(prefix="f64-coherence-") as build:
        for src in SOURCES:
            r = run([ghdl, "-a", "--std=08", f"--workdir={build}", str(src)])
            sys.stdout.write(r.stdout)
            sys.stderr.write(r.stderr)
            if r.returncode != 0:
                print("COHERENCE TB: FAIL (analysis)")
                return 1
        r = run([ghdl, "-e", "--std=08", f"--workdir={build}",
                 "tb_coherence"])
        sys.stdout.write(r.stdout)
        sys.stderr.write(r.stderr)
        if r.returncode != 0:
            print("COHERENCE TB: FAIL (elaboration)")
            return 1
        r = run([ghdl, "-r", "--std=08", f"--workdir={build}",
                 "tb_coherence", "--stop-time=10ms"])
        out = r.stdout + r.stderr
        sys.stdout.write(out)
        bad = ("TB_COHERENCE FAIL" in out
               or "assertion error" in out
               or "assertion failure" in out
               or "(report error)" in out
               or "(assertion error)" in out
               or "(assertion failure)" in out)
        if r.returncode == 0 and "TB_COHERENCE PASS" in out and not bad:
            print("COHERENCE TB: PASS")
            return 0
        print(f"COHERENCE TB: FAIL (ghdl exit {r.returncode})")
        return 1


if __name__ == "__main__":
    raise SystemExit(main())
