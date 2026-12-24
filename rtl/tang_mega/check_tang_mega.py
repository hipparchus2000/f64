#!/usr/bin/env python3
"""Checks for the Tang Mega board-top skeleton (rtl/tang_mega).

    python3 rtl/tang_mega/check_tang_mega.py

What this proves, and only this:
  1. f64_core/f64_soc + all tang_mega RTL + tb_tang_mega
     analyse under GHDL --std=08 (direct entity instantiation
     needs the core/SoC units present even when the generate
     blocks exclude them; analysis also checks the core/SoC
     port maps in the full configuration), and the testbench
     passes (reset, heartbeat, UART banner/echo, PS/2 decode
     + bad-parity drop).
  2. tang_mega_bringup_top (no core, no SoC) passes GHDL
     --synth --out=verilog: the bring-up configuration contains
     no simulation constructs and is small enough to be a first
     Gowin bitstream candidate.
  3. The INCLUDE_CORE / INCLUDE_SOC configuration is
     deliberately not synthesised here: GHDL --synth on f64_core alone produced
     a 346 MB flattened netlist and timed out at 900 s on the
     build box (rtl/SYNTHESIS.md), and fit/timing on the Tang
     Mega 138K is a Gowin PnR question for Jeff, not a GHDL one.
     No LUT/FF/BRAM/Fmax figure is claimed by this script.

Tool lookup mirrors the existing tools: simulation uses the
mcode GHDL ($GHDL, then ~/workspace/tools/ghdl/root/usr/bin,
then PATH) as tools/ghdl_harness.py does; --synth uses the
LLVM GHDL ($GHDL_SYNTH, then ghdl-llvm on PATH / under
~/workspace/tools/synth/root/usr/bin) as tools/synth_check.py
does.  The mcode build has no --synth.
"""

import argparse
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
HERE = Path(__file__).resolve().parent
LOCAL_BIN = Path.home() / "workspace/tools/synth/root/usr/bin"
SIM_BIN = Path.home() / "workspace/tools/ghdl/root/usr/bin"
LOCAL_LIB = Path.home() / "workspace/tools/synth/root/usr/lib/x86_64-linux-gnu"

TANG_FILES = [
    ROOT / "rtl/memory/f64_mem_arbiter.vhd",
    ROOT / "rtl/memory/f64_bram_backend.vhd",
    HERE / "tang_uart.vhd",
    HERE / "tang_ps2_rx.vhd",
    HERE / "tang_mega_top.vhd",
    HERE / "tang_mega_bringup_top.vhd",
    HERE / "tang_mega_single_top.vhd",
    HERE / "tang_mega_multi_top.vhd",
    HERE / "tang_bringup_standalone.vhd",
]
FULL_FILES = [
    ROOT / "rtl/f64_bootrom_pkg.vhd",
    ROOT / "rtl/inference/f64_inference.vhd",
    ROOT / "rtl/blitter/f64_blitter.vhd",
    ROOT / "rtl/f64_soc.vhd",
    ROOT / "rtl/f64_core.vhd",
    ROOT / "rtl/quad/f64_quad_arbiter.vhd",
    ROOT / "rtl/quad/f64_quad_top.vhd",
]


def find_tool(env, names, local_bin):
    if os.environ.get(env):
        return os.environ[env]
    for name in names:
        local = local_bin / name
        if local.exists():
            return str(local)
        hit = shutil.which(name)
        if hit:
            return hit
    return None


def run(cmd, env, expect=None):
    print("+", " ".join(str(c) for c in cmd), flush=True)
    r = subprocess.run([str(c) for c in cmd], capture_output=True,
                       text=True, env=env, timeout=600)
    out = r.stdout + r.stderr
    for line in out.strip().splitlines()[-8:]:
        print("   ", line)
    ok = r.returncode == 0 and (expect is None or expect in out)
    return ok, out


def main():
    argparse.ArgumentParser().parse_args()

    ghdl_sim = find_tool("GHDL", ["ghdl"], SIM_BIN)
    ghdl_synth = find_tool("GHDL_SYNTH", ["ghdl-llvm", "ghdl"],
                           LOCAL_BIN)
    if not ghdl_sim or not ghdl_synth:
        print(f"FAIL: ghdl sim={ghdl_sim} synth={ghdl_synth} "
              "(set $GHDL / $GHDL_SYNTH)")
        return 1
    env = dict(os.environ)
    if LOCAL_LIB.exists():
        env["LD_LIBRARY_PATH"] = (
            str(LOCAL_LIB) + ":" + env.get("LD_LIBRARY_PATH", ""))

    ok = True
    with tempfile.TemporaryDirectory(prefix="tang-mega-check-") as td:
        work = Path(td)
        # 1. Analyse bring-up RTL + TB, run TB.
        good, _ = run([ghdl_sim, "-a", "--std=08", f"--workdir={work}",
                       *FULL_FILES, *TANG_FILES,
                       HERE / "tb_tang_mega.vhd",
                       HERE / "tb_tang_single.vhd",
                       HERE / "tb_tang_multi.vhd",
                       HERE / "tb_bringup_standalone.vhd"], env)
        ok &= good
        if good:
            good, _ = run([ghdl_sim, "-r", "--std=08",
                           f"--workdir={work}", "tb_tang_mega",
                           "--stop-time=5ms"],
                          env, expect="TB_TANG_MEGA PASS")
            print("TB", "PASS" if good else "FAIL")
            ok &= good
            good, _ = run([ghdl_sim, "-r", "--std=08",
                           f"--workdir={work}", "tb_tang_single",
                           "--stop-time=50ms"],
                          env, expect="TB_TANG_SINGLE PASS")
            print("SINGLE TB", "PASS" if good else "FAIL")
            ok &= good
            good, _ = run([ghdl_sim, "-r", "--std=08",
                           f"--workdir={work}", "tb_tang_multi",
                           "--stop-time=50ms"],
                          env, expect="TB_TANG_MULTI PASS")
            print("MULTI TB", "PASS" if good else "FAIL")
            ok &= good
            good, _ = run([ghdl_sim, "-r", "--std=08",
                           f"--workdir={work}",
                           "tb_bringup_standalone",
                           "--stop-time=5ms"],
                          env, expect="TB_BRINGUP_STANDALONE PASS")
            print("BRINGUP STANDALONE TB",
                  "PASS" if good else "FAIL")
            ok &= good
            # 2. GHDL --synth on the bring-up top only.  Source
            # files include core/SoC because direct entity
            # instantiation needs those units analysed; the
            # generate blocks exclude them from this top.
            synth_work = work / "synth"
            synth_work.mkdir()
            good, out = run(
                [ghdl_synth, "--synth", "--std=08",
                 f"--workdir={synth_work}",
                 "--out=verilog", *FULL_FILES, *TANG_FILES,
                 "-e", "tang_mega_bringup_top"], env)
            netlist = ""
            if "module" in out and "endmodule" in out:
                netlist = out[out.index("module"):
                              out.rindex("endmodule") + len("endmodule")]
            good = good and bool(netlist)
            print(f"GHDL --synth tang_mega_bringup_top "
                  f"{'PASS' if good else 'FAIL'} "
                  f"(netlist {len(netlist)} bytes; not a LUT count)")
            ok &= good
            # 3. GHDL --synth memory channel (arbiter+BRAM) and
            # analyse-only single-OOO top (core synth is the
            # known 346 MB / timeout case; Gowin decides fit).
            for top in ("f64_mem_arbiter", "f64_bram_backend"):
                good, out = run(
                    [ghdl_synth, "--synth", "--std=08",
                     f"--workdir={synth_work}",
                     "--out=verilog", *FULL_FILES, *TANG_FILES,
                     "-e", top], env)
                good = good and "module" in out
                print(f"GHDL --synth {top} "
                      f"{'PASS' if good else 'FAIL'} "
                      f"(generic netlist; not a LUT count)")
                ok &= good
            # 4. Standalone bring-up pack self-containment:
            # GHDL --synth with ONLY tang_uart + the standalone
            # top (the exact Gowin build_bringup.tcl file list).
            good, out = run(
                [ghdl_synth, "--synth", "--std=08",
                 f"--workdir={synth_work}",
                 "--out=verilog",
                 HERE / "tang_uart.vhd",
                 HERE / "tang_bringup_standalone.vhd",
                 "-e", "tang_bringup_standalone"], env)
            good = good and "module" in out
            print(f"GHDL --synth tang_bringup_standalone (2 files) "
                  f"{'PASS' if good else 'FAIL'}")
            ok &= good
    print("TANG MEGA CHECK", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
