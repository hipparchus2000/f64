#!/usr/bin/env python3
"""Run rtl/memory/tb_mem_arbiter.vhd under GHDL."""
import os, shutil, subprocess, sys, tempfile
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]
SIM_BIN = Path.home() / "workspace/tools/ghdl/root/usr/bin"
def main():
    ghdl = os.environ.get("GHDL") or (
        str(SIM_BIN / "ghdl") if (SIM_BIN / "ghdl").exists()
        else shutil.which("ghdl"))
    if not ghdl:
        print("FAIL: ghdl not found"); return 1
    files = [ROOT / "rtl/memory/f64_mem_arbiter.vhd",
             ROOT / "rtl/memory/f64_bram_backend.vhd",
             ROOT / "rtl/memory/tb_mem_arbiter.vhd"]
    with tempfile.TemporaryDirectory(prefix="mem-arb-") as td:
        for cmd in ([ghdl, "-a", "--std=08", f"--workdir={td}", *files],
                    [ghdl, "-r", "--std=08", f"--workdir={td}",
                     "tb_mem_arbiter", "--stop-time=5ms"]):
            r = subprocess.run([str(c) for c in cmd],
                               capture_output=True, text=True,
                               timeout=300)
            print(r.stdout + r.stderr)
            if r.returncode != 0:
                return 1
            if "tb_mem_arbiter" in str(cmd[-2]) and \
               "TB_MEM_ARBITER PASS" not in r.stdout + r.stderr:
                print("FAIL: no PASS marker"); return 1
    return 0
if __name__ == "__main__":
    sys.exit(main())
