#!/usr/bin/env python3
"""Synthesis check for the f64 core + SoC (DECISIONS #33).

    python3 tools/synth_check.py [--out DIR] [--skip-yosys]

Stage 1: GHDL (LLVM backend, --synth --out=verilog) on f64_core and
f64_soc separately.  This is the synthesisability gate: any
simulation construct (textio, wait, file, ...) or unbounded loop
fails here.  The mcode GHDL used for simulation has no --synth;
install ghdl-llvm (Debian/Ubuntu) or point GHDL_SYNTH at a
synthesis-capable GHDL.

Stage 2 (if yosys is available): Yosys synth_ecp5 on the GHDL
netlist, reporting LUT/FF/BRAM counts against the ECP5-85 class
(ULX3S: ~84k LUT4) purely as a measuring stick -- no board is
chosen (see rtl/SYNTHESIS.md).  No place-and-route / Fmax is
claimed from this; nextpnr timing is a later slice once the
netlist fits a named part.

Tool lookup: $GHDL_SYNTH / $YOSYS, then PATH, then the local
extracted toolchain under ~/workspace/tools/synth/root/usr/bin
(with its LD_LIBRARY_PATH) used on the build box.
"""

import argparse
import os
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
LOCAL_BIN = Path.home() / "workspace/tools/synth/root/usr/bin"
LOCAL_LIB = Path.home() / "workspace/tools/synth/root/usr/lib/x86_64-linux-gnu"


def find_tool(env, names):
    if os.environ.get(env):
        return os.environ[env]
    for name in names:
        hit = shutil.which(name)
        if hit:
            return hit
        local = LOCAL_BIN / name
        if local.exists():
            return str(local)
    return None


def run(cmd, env, log):
    print("+", " ".join(cmd), flush=True)
    r = subprocess.run(cmd, capture_output=True, text=True, env=env)
    log.write_text(r.stderr)
    tail = (r.stdout + r.stderr).strip().splitlines()[-5:]
    for line in tail:
        print("   ", line)
    return r


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "rtl" / "synth-out"))
    ap.add_argument("--skip-yosys", action="store_true")
    args = ap.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)

    env = dict(os.environ)
    if LOCAL_LIB.exists():
        env["LD_LIBRARY_PATH"] = (
            str(LOCAL_LIB) + ":" + env.get("LD_LIBRARY_PATH", ""))

    ghdl = find_tool("GHDL_SYNTH", ["ghdl-llvm", "ghdl"])
    if not ghdl:
        print("FAIL: no ghdl-llvm found (mcode GHDL cannot --synth)")
        return 1
    yosys = None if args.skip_yosys else find_tool("YOSYS", ["yosys"])

    ok = True
    for top, files in (
        ("f64_core", ["rtl/f64_bootrom_pkg.vhd", "rtl/f64_core.vhd"]),
        ("f64_soc", ["rtl/f64_bootrom_pkg.vhd",
                     "rtl/inference/f64_inference.vhd",
                     "rtl/blitter/f64_blitter.vhd", "rtl/f64_soc.vhd"]),
    ):
        netlist = out / f"{top}.v"
        r = run([ghdl, "--synth", "--std=08",
                 f"--workdir={out}", "--out=verilog",
                 *[str(ROOT / f) for f in files], "-e", top],
                env, out / f"{top}.ghdl-synth.log")
        # GHDL writes the netlist to stdout, notes/errors to stderr.
        if r.returncode != 0 or "module" not in r.stdout:
            print(f"FAIL ghdl --synth {top} (rc={r.returncode})")
            ok = False
            continue
        netlist.write_text(r.stdout[r.stdout.index("module"):])
        print(f"PASS ghdl --synth {top}: {netlist} "
              f"({netlist.stat().st_size} bytes)")

        if yosys:
            script = (f"read_verilog {netlist}; "
                      f"synth_ecp5 -top {top}; stat")
            r = run([yosys, "-q", "-p", script], env,
                    out / f"{top}.yosys-ecp5.log")
            log = r.stdout + r.stderr
            (out / f"{top}.yosys-ecp5.log").write_text(log)
            if r.returncode != 0:
                print(f"FAIL yosys synth_ecp5 {top} (rc={r.returncode})")
                ok = False
            else:
                for line in log.splitlines():
                    if any(k in line for k in
                           ("LUT4", "TRELLIS_FF", "DP16KD", "MULT18X18D",
                            "Number of cells")):
                        print(f"    {top}: {line.strip()}")
                print(f"PASS yosys synth_ecp5 {top} "
                      f"(full stat in {top}.yosys-ecp5.log)")

    print("SYNTH CHECK", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
