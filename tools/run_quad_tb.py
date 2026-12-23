#!/usr/bin/env python3
"""Quad-core simulation test: 4x f64_core + shared f64_soc.

Assembles one image run by all four harts (hartid CSR splits
them), writes quad_prog.hex, analyses/elaborates/runs
rtl/quad/tb_quad_top.vhd under GHDL, requires TB_QUAD_TOP PASS.

Program: private stack/result slot per hart; hart 0 releases
secondaries via RAM mailboxes + msip IPI (sip SS bit polled,
cleared inside the turn section so MMIO stays serialised);
turn-sequenced AMO counter (one amoadd per hart, MESI
ownership must make each see the previous value); done slots;
NO cache clean/invalidate/fence anywhere: C2 coherence must
make mailbox/turn/done/AMO/DMA handover work unaided;
hart 0 then runs one shared inference job and one blitter fill
through the SoC MMIO and records results.  MMIO conflicts (dropped accesses) must stay zero; MMIO
requesters stall on the grant lock instead.
"""
import os
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "golden"))
from f64_asm import assemble  # noqa: E402

SRC = """
start:
    csrr s0, hartid
    li   sp, 0x1F000
    slli t0, s0, 12
    sub  sp, sp, t0
    li   t1, 0x11000
    slli t0, s0, 6
    add  t1, t1, t0
    li   t2, 0xA000
    add  t2, t2, s0
    sd   t2, 0(t1)
    bnez s0, secondary
    # hart 0: mailbox + IPI release for harts 1..3
    li   t1, 0x10040
    li   t2, 0x600D
    sd   t2, 0(t1)
    sd   t2, 0x40(t1)
    sd   t2, 0x80(t1)
    li   t3, 0x10080
    li   t3, 0x100C0
    li   t1, msip1
    li   t2, 1
    sd   t2, 0(t1)
    sd   t2, 8(t1)
    sd   t2, 16(t1)
    j    turn_wait
secondary:
    li   t1, 0x10000
    slli t0, s0, 6
    add  t1, t1, t0
    li   t2, 0x600D
mbox_poll:
    ld   t3, 0(t1)
    bne  t3, t2, mbox_poll
ipi_poll:
    csrr t3, sip
    andi t3, t3, 2
    beqz t3, ipi_poll
turn_wait:
    li   t1, 0x13000
turn_poll:
    ld   t3, 0(t1)
    bne  t3, s0, turn_poll
    # clear own msip (MMIO serialised by the turn)
    li   t1, msip0
    slli t0, s0, 3
    add  t1, t1, t0
    sd   zero, 0(t1)
    li   t1, 0x14000
    li   t2, 1
    amoadd.d t3, t2, (t1)
    li   t1, 0x13000
    addi t2, s0, 1
    sd   t2, 0(t1)
    li   t1, 0x15000
    slli t0, s0, 6
    add  t1, t1, t0
    li   t2, 1
    sd   t2, 0(t1)
    bnez s0, halt
    # hart 0: wait done 1..3
    li   t1, 0x15040
    li   t2, 1
done_poll:
    ld   t3, 0(t1)
    bne  t3, t2, done_poll
    ld   t3, 0x40(t1)
    bne  t3, t2, done_poll
    ld   t3, 0x80(t1)
    bne  t3, t2, done_poll
    # inference A/B/C
    li   t1, 0x8000
    li   t2, 0xFA050403FE01
    sd   t2, 0(t1)
    li   t1, 0x8010
    li   t2, 0xF40B0AF70807
    sd   t2, 0(t1)
    li   t1, 0x8000
    li   t1, 0x8020
    li   s1, 0x1000C000
    li   t2, 0x8000
    sd   t2, 0x10(s1)
    li   t2, 0x8010
    sd   t2, 0x18(s1)
    li   t2, 0x8040
    sd   t2, 0x20(s1)
    li   t2, 2
    sd   t2, 0x28(s1)
    li   t2, 3
    sd   t2, 0x30(s1)
    li   t2, 2
    sd   t2, 0x38(s1)
    li   t2, 0x101
    sd   t2, 0x40(s1)
    li   t2, 2
    sd   t2, 0(s1)
inf_poll:
    ld   t3, 8(s1)
    andi t3, t3, 1
    beqz t3, inf_poll
    li   t1, 0x8040
    ld   t3, 0(t1)
    li   t1, 0x16000
    sd   t3, 0(t1)
    li   t1, 0x8048
    ld   t3, 0(t1)
    li   t1, 0x16008
    sd   t3, 0(t1)
    ld   t3, 0xA8(s1)
    li   t1, 0x16010
    sd   t3, 0(t1)
    # blitter fill 2x2 at 0x8180
    li   s1, 0x1000D000
    li   t2, 0x8100
    sd   t2, 0x10(s1)
    li   t2, 1
    sd   t2, 0x20(s1)
    li   t2, 0x8180
    sd   t2, 0x18(s1)
    li   t2, 4
    sd   t2, 0x28(s1)
    li   t2, 2
    sd   t2, 0x30(s1)
    sd   t2, 0x38(s1)
    sd   zero, 0x40(s1)
    li   t2, 0xFF112233
    sd   t2, 0x48(s1)
    li   t2, 2
    sd   t2, 0(s1)
blit_poll:
    ld   t3, 8(s1)
    andi t3, t3, 1
    beqz t3, blit_poll
    li   t1, 0x8180
    lw   t3, 0(t1)
    li   t1, 0x16018
    sd   t3, 0(t1)
    # coherent readback copies for TB RAM inspection (no clean)
    li   t1, 0x14000
    ld   t3, 0(t1)
    li   t1, 0x16100
    sd   t3, 0(t1)
    li   t1, 0x13000
    ld   t3, 0(t1)
    li   t1, 0x16108
    sd   t3, 0(t1)
    # inspection only: land hart0 copy line in TB RAM; all
    # handover above is coherence-only, no clean/fence
    li   t1, 0x16000
    cache clean, 0(t1)
    li   t1, 0x16100
    cache clean, 0(t1)
halt:
    ebreak
"""


def ghdl_path():
    for cand in (os.path.expanduser(
            "~/workspace/tools/ghdl/root/usr/bin/ghdl"), "ghdl"):
        try:
            subprocess.run([cand, "--version"], capture_output=True,
                           check=True)
            return cand
        except Exception:
            pass
    raise SystemExit("ghdl not found")


def main():
    words, _ = assemble(SRC)
    ghdl = ghdl_path()
    files = ["rtl/f64_bootrom_pkg.vhd", "rtl/f64_core.vhd",
             "rtl/inference/f64_inference.vhd",
             "rtl/blitter/f64_blitter.vhd", "rtl/f64_soc.vhd",
             "rtl/quad/f64_quad_arbiter.vhd",
             "rtl/little/f64_little_core.vhd",
             "rtl/quad/f64_quad_top.vhd", "rtl/quad/tb_quad_top.vhd"]
    with tempfile.TemporaryDirectory() as td:
        with open(os.path.join(td, "quad_prog.hex"), "w") as f:
            for w in words:
                f.write(f"{w:08x}\n")
        for rel in files:
            r = subprocess.run([ghdl, "-a", "--std=08",
                                f"--workdir={td}",
                                os.path.join(ROOT, rel)],
                               capture_output=True, text=True)
            if r.returncode:
                print(r.stdout, r.stderr)
                return r.returncode
        r = subprocess.run([ghdl, "-e", "--std=08", f"--workdir={td}",
                            "tb_quad_top"], cwd=td,
                           capture_output=True, text=True)
        if r.returncode:
            print(r.stdout, r.stderr)
            return r.returncode
        max_cycles = os.environ.get("QUAD_MAX_CYCLES", "300000")
        r = subprocess.run([ghdl, "-r", "--std=08",
                            f"--workdir={td}", "tb_quad_top",
                            f"-gMAX_CYCLES={max_cycles}",
                            "-gCOH_TRACE=" + os.environ.get("QUAD_COH_TRACE","false"),
                            "-gMEM_WAIT_CYCLES=" + os.environ.get("QUAD_MEM_WAIT","0"),
                            "--stop-time=5ms", "--ieee-asserts=disable"],
                           capture_output=True, text=True, cwd=td,
                           timeout=600)
        out = r.stdout + r.stderr
        print(out.strip())
        if "TB_QUAD_TOP PASS" not in out or r.returncode != 0:
            print(f"FAIL quad tb rc={r.returncode} "
                  f"words={len(words)}")
            return 1
        print(f"PASS quad tb ({len(words)} words, 4 harts)")
        return 0


if __name__ == "__main__":
    raise SystemExit(main())
