#!/usr/bin/env python3
"""GHDL harness for the f64 RTL (OOO core + caches + FP + SIMD).

Run one program:
    python3 tools/ghdl_harness.py --hex prog.hex [--input-hex 5a]
        [--expected expected.json] [--max-cycles 100000]

    prog.hex: one 8-hex-digit word per line, loaded at address 0.
    expected JSON (all fields optional):
        {"regs": {"1": 110, "7": "0xffffffffffffff44"},
         "uart": "Hi\\nZ", "uart_hex": "48690a5a",
         "halted": 1, "cause": 3, "pc": 123}
    Prints PASS/FAIL, exit status 0 only on PASS.

Self-test (directed programs + randomised golden-model comparison):
    python3 tools/ghdl_harness.py --self-test [--random 24]

Directed .hex/.input.hex/.expected.json files are (re)generated under
rtl/tests/ by the self-test, using the golden model's encoders.
Randomised paging programs (Stage 5) likewise, with trap dispatch.
Randomised SoC programs (Stage 6a/6b) likewise: GPIO/PLIC/timer/
boot-ROM/SD MMIO, deterministic subset only (no mtime reads; SD
commands are followed by a timer/WFI settle so BUSY duration, which
is timing-dependent, is never observed).
Randomised programs are generated on the fly from fixed seeds and diffed
against golden/f64_model.py: all 32 registers plus the full per-commit
trace (PC, rd, value; rd = 32+vd for v writes with the 128-bit
value, 64+kd for mask writes) the core writes to
f64_commit_trace.txt in its working directory, compared against the
golden model stepping one instruction at a time.  Randomised
programs mix integer and scalar FP work (FS enabled, interesting FP
constants seeded, fcsr read back at the end); they avoid traps/MMIO.
"""

import argparse
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "golden"))

from f64_model import (  # noqa: E402
    BOOTROM_BASE, BOOTROM_MAGIC, CSR, F64, FUNCT_ALU, GPIO_BASE,
    GPIO_IN, GPIO_IRQ_MASK, GPIO_IRQ_STATUS, GPIO_OE, GPIO_OUT,
    GPIO_OUT_CLEAR, GPIO_OUT_SET, MASK64, MSIP, MTIME, MTIME_FREQ,
    MTIME_FREQ_HZ, MTIMECMP, NOP, PLIC_BASE, PLIC_CLAIM, PLIC_ENABLE,
    PLIC_PENDING, PLIC_PRIORITY, PLIC_THRESHOLD, PS2_BASE, PS2_PORTS,
    DDR_BASE, DDR_RAM_BASE, DDR_SIZE, DDR_STATUS, RAM_SIZE_DEFAULT,
    DISP_BASE, DISP_CAPS, DISP_CAPS_VALUE, DISP_CTRL, DISP_FB_BASE,
    DISP_FORMAT, DISP_FRAME_COUNT, DISP_FRAME_HASH, DISP_HEIGHT,
    DISP_PERIOD, DISP_STATUS, DISP_STRIDE, DISP_WIDTH, fnv1a32,
    ETH_BASE, ETH_CAPS, ETH_CAPS_VALUE, ETH_CTRL, ETH_DEFAULT_MAC,
    ETH_IRQ_ENABLE, ETH_LINK, ETH_LINK_VALUE, ETH_MAC_HI, ETH_MAC_LO,
    ETH_RX_ACK, ETH_RX_BUF, ETH_RX_ERRORS, ETH_RX_FILTERED,
    ETH_RX_FRAMES, ETH_RX_LEN, ETH_RX_OVERFLOW, ETH_STATUS,
    ETH_TX_BUF, ETH_TX_ERRORS, ETH_TX_FRAMES, ETH_TX_GO, ETH_TX_LEN,
    eth_wire,
    AUDIO_BASE, AUDIO_BUF, AUDIO_CAPS, AUDIO_CAPS_VALUE, AUDIO_COMMIT,
    AUDIO_CTRL, AUDIO_ERRORS, AUDIO_FORMAT, AUDIO_HEAD, AUDIO_IRQ_ENABLE,
    AUDIO_LEVEL, AUDIO_PLAYED, AUDIO_RATE, AUDIO_STATUS, AUDIO_TAIL,
    AUDIO_TOTAL, AUDIO_UNDERRUNS, AUDIO_WATERMARK,
    SD_BASE, SD_BUFFER,
    SD_CAPACITY, SD_CLK_DIV, SD_CONTROL, SD_IRQ_ENABLE, SD_LBA,
    BOOTROM_VERSION, BOOT_IMAGE_LBA, make_sd_image,
    UART_DATA,
    SD_STATUS, SYS_FUNCT, TIMER_BASE, UNARY_ALU, Trap,
    INF_BASE, BLIT_BASE, ACCEL_CAPS, ACCEL_CAPS_VALUE, ACCEL_COMPLETED,
    ACCEL_CTRL, ACCEL_ERRORS, ACCEL_RING_BASE, ACCEL_RING_HEAD,
    ACCEL_RING_SIZE, ACCEL_RING_TAIL, ACCEL_STATUS,
    INF_A, INF_B, INF_C, INF_CFG, INF_K, INF_M, INF_N,
    BLIT_CFG, BLIT_COLOUR, BLIT_DST, BLIT_DSTRIDE, BLIT_HEIGHT,
    BLIT_SRC, BLIT_SSTRIDE, BLIT_WIDTH,
    sd_pattern_byte,
    enc_alu_r, enc_b, enc_fp_mv, enc_fp_r, enc_fp_r3, enc_i, enc_j,
    enc_r, enc_s, enc_u, enc_v, enc_vbcast, enc_vi, enc_vld,
    enc_atomic, enc_amo, FUNCT_AMO,
    enc_vst, enc_k,
)

EBREAK = enc_i("SYSTEM", 0, 0, SYS_FUNCT["EBREAK"])
ECALL = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ECALL"])
ERET = enc_i("SYSTEM", 0, 0, SYS_FUNCT["ERET"])


def ghdl_path():
    env = os.environ.get("GHDL")
    if env:
        return env
    local = Path.home() / "workspace/tools/ghdl/root/usr/bin/ghdl"
    if local.exists():
        return str(local)
    return shutil.which("ghdl") or "ghdl"


MEM_WAIT_CYCLES = 0  # --mem-wait: held beats per external access


class Ghdl:
    """Compile core+TB once, run many programs against the elaboration."""

    def __init__(self):
        self.build = Path(tempfile.mkdtemp(prefix="f64-ghdl-"))
        ghdl = ghdl_path()
        for cmd in (
            [ghdl, "-a", "--std=08", f"--workdir={self.build}",
             str(ROOT / "rtl/f64_bootrom_pkg.vhd"),
             str(ROOT / "rtl/f64_core.vhd"),
             str(ROOT / "rtl/inference/f64_inference.vhd"),
             str(ROOT / "rtl/blitter/f64_blitter.vhd"),
             str(ROOT / "rtl/f64_soc.vhd"),
             str(ROOT / "rtl/tb_f64.vhd")],
            [ghdl, "-e", "--std=08", f"--workdir={self.build}", "tb_f64"],
        ):
            r = subprocess.run(cmd, capture_output=True, text=True,
                               cwd=self.build)
            if r.returncode != 0:
                raise RuntimeError(f"GHDL compile failed: {' '.join(cmd)}\n"
                                   f"{r.stdout}{r.stderr}")

    def run(self, words, input_bytes=b"", max_cycles=100000,
            generics=None, ps2_kbd=b"", ps2_mouse=b"", timeout=300,
            sd_card=b"", eth_rx_frames=()):
        prog = self.build / "prog.hex"
        inp = self.build / "input.hex"
        out = self.build / "output.txt"
        prog.write_text("".join(f"{w & 0xFFFFFFFF:08x}\n" for w in words))
        inp.write_text("".join(f"{b:02x}\n" for b in input_bytes))
        kbd = self.build / "ps2_kbd.hex"
        mouse = self.build / "ps2_mouse.hex"
        kbd.write_text("".join(f"{b:02x}\n" for b in ps2_kbd))
        mouse.write_text("".join(f"{b:02x}\n" for b in ps2_mouse))
        sd = self.build / "sd.hex"
        sd.write_text("".join(f"{b:02x}\n" for b in sd_card))
        eth = self.build / "eth_rx.hex"
        eth.write_text("".join(
            f"{1 if i == len(frame) - 1 else 0}{b:02x}\n"
            for frame in eth_rx_frames for i, b in enumerate(frame)))
        cmd = [ghdl_path(), "-r", "--std=08", f"--workdir={self.build}",
               "tb_f64", f"-gPROG_FILE={prog}", f"-gINPUT_FILE={inp}",
               f"-gOUTPUT_FILE={out}", f"-gMAX_CYCLES={max_cycles * (1 + MEM_WAIT_CYCLES)}",
               f"-gPS2_KBD_FILE={kbd}", f"-gPS2_MOUSE_FILE={mouse}",
               f"-gSD_FILE={sd}", f"-gETH_RX_FILE={eth}"]
        generics = dict(generics or {})
        if MEM_WAIT_CYCLES:
            generics.setdefault("MEM_WAIT_CYCLES", MEM_WAIT_CYCLES)
        for key, value in generics.items():
            cmd.append(f"-g{key}={value}")
        cmd.append("--ieee-asserts=disable")
        trace = self.build / "f64_commit_trace.txt"
        if trace.exists():
            trace.unlink()
        r = subprocess.run(cmd, capture_output=True, text=True,
                           timeout=timeout,
                           cwd=self.build)
        if r.returncode != 0 or not out.exists():
            raise RuntimeError(f"GHDL run failed: {' '.join(cmd)}\n"
                               f"{r.stdout}{r.stderr}")
        result = parse_output(out.read_text())
        result["trace"] = []
        result["rob_full_stalls"] = 0
        result["mispredicts"] = 0
        if trace.exists():
            for line in trace.read_text().splitlines():
                parts = line.split()
                if not parts:
                    continue
                if parts[0] == "C" and len(parts) == 4:
                    result["trace"].append(
                        (int(parts[1], 16), int(parts[2]),
                         int(parts[3], 16)))
                elif parts[0] == "#" and len(parts) > 1:
                    if parts[1] == "rob_full":
                        result["rob_full_stalls"] += 1
                    elif parts[1] == "mispredict":
                        result["mispredicts"] += 1
        return result


def parse_output(text):
    result = {"regs": [0] * 32, "uart": b"", "pc": 0, "cause": 0,
              "halted": 0, "cycles": 0, "icache_hits": 0,
              "icache_misses": 0, "dcache_hits": 0, "dcache_misses": 0,
              "gpio_out": 0, "gpio_oe": 0, "sd_reads": 0,
              "sd_writes": 0, "ps2_kbd_tx": b"", "ps2_mouse_tx": b"",
              "eth_tx": b"", "eth_tx_frames": 0,
              "audio_tx": b"", "audio_tx_frames": 0}
    for line in text.splitlines():
        parts = line.split()
        if not parts:
            continue
        if parts[0] == "UART":
            result["uart"] = bytes.fromhex(parts[1]) if len(parts) > 1 else b""
        elif parts[0] == "PC":
            result["pc"] = int(parts[1], 16)
        elif parts[0] == "CAUSE":
            result["cause"] = int(parts[1], 16)
        elif parts[0] == "HALTED":
            result["halted"] = int(parts[1])
        elif parts[0] == "CYCLES":
            result["cycles"] = int(parts[1])
        elif parts[0] in ("GPIO_OUT", "GPIO_OE"):
            result[parts[0].lower()] = int(parts[1], 16)
        elif parts[0] in ("PS2_KBD_TX", "PS2_MOUSE_TX"):
            result[parts[0].lower()] = (bytes.fromhex(parts[1])
                                        if len(parts) > 1 else b"")
        elif parts[0] == "ETH_TX":
            result["eth_tx"] = (bytes.fromhex(parts[1])
                                if len(parts) > 1 else b"")
        elif parts[0] == "ETH_TX_FRAMES":
            result["eth_tx_frames"] = int(parts[1])
        elif parts[0] == "AUDIO_TX":
            result["audio_tx"] = (bytes.fromhex(parts[1])
                                  if len(parts) > 1 else b"")
        elif parts[0] == "AUDIO_TX_FRAMES":
            result["audio_tx_frames"] = int(parts[1])
        elif parts[0] in ("SD_READS", "SD_WRITES"):
            result[parts[0].lower()] = int(parts[1])
        elif parts[0] in ("IC_HIT", "IC_MISS", "DC_HIT", "DC_MISS"):
            key = {"IC_HIT": "icache_hits", "IC_MISS": "icache_misses",
                   "DC_HIT": "dcache_hits",
                   "DC_MISS": "dcache_misses"}[parts[0]]
            result[key] = int(parts[1], 16)
        elif parts[0].startswith("R"):
            result["regs"][int(parts[0][1:])] = int(parts[1], 16)
    return result


def check_expected(result, expected):
    """Return list of mismatch strings (empty = pass)."""
    errors = []
    for reg, want in (expected.get("regs") or {}).items():
        want_v = int(want, 0) & MASK64 if isinstance(want, str) else want & MASK64
        got = result["regs"][int(reg)]
        if got != want_v:
            errors.append(f"r{reg}: got {got:#018x}, want {want_v:#018x}")
    if "uart" in expected:
        want_b = expected["uart"].encode("latin-1")
        if result["uart"] != want_b:
            errors.append(f"uart: got {result['uart']!r}, want {want_b!r}")
    for key in ("ps2_kbd_tx_hex", "ps2_mouse_tx_hex", "eth_tx_hex",
                "audio_tx_hex"):
        if key in expected:
            got = result[key[:-4]].hex()
            if got != expected[key]:
                errors.append(f"{key}: got {got}, want {expected[key]}")
    if "uart_hex" in expected:
        want_b = bytes.fromhex(expected["uart_hex"])
        if result["uart"] != want_b:
            errors.append(f"uart: got {result['uart'].hex()}, "
                          f"want {expected['uart_hex']}")
    if "cycles_max" in expected and result["cycles"] > expected["cycles_max"]:
        errors.append(f"cycles: got {result['cycles']}, "
                      f"want <= {expected['cycles_max']}")
    if ("rob_full_min" in expected
            and result.get("rob_full_stalls", 0) < expected["rob_full_min"]):
        errors.append(f"rob_full_stalls: got "
                      f"{result.get('rob_full_stalls', 0)}, "
                      f"want >= {expected['rob_full_min']}")
    if ("mispredicts_max" in expected
            and result.get("mispredicts", 0) > expected["mispredicts_max"]):
        errors.append(f"mispredicts: got {result.get('mispredicts', 0)}, "
                      f"want <= {expected['mispredicts_max']}")
    for key in ("halted", "cause", "pc", "cycles", "icache_hits",
                "icache_misses", "dcache_hits", "dcache_misses",
                "gpio_out", "gpio_oe", "sd_reads", "sd_writes",
                "eth_tx_frames", "audio_tx_frames"):
        if key in expected:
            want_v = expected[key]
            want_v = int(want_v, 0) if isinstance(want_v, str) else want_v
            if result[key] != want_v:
                errors.append(f"{key}: got {result[key]:#x}, want {want_v:#x}")
    return errors


# --------------------------------------------------------------------------
# Tiny program builder with labels (directed tests only)
# --------------------------------------------------------------------------

class Prog:
    def __init__(self):
        self.words = []
        self.labels = {}
        self.fixups = []          # (index, kind, label, extra)

    def label(self, name):
        self.labels[name] = len(self.words) * 4
        return self

    def emit(self, word):
        self.words.append(word & 0xFFFFFFFF)
        return self

    def li20(self, rd, value):
        return self.emit(enc_u("LI20", rd, value & 0xFFFFF))

    def li20_label(self, rd, name):
        self.fixups.append((len(self.words), "li20", name, rd))
        return self.emit(0)

    def branch(self, op, rs1, rs2, name):
        self.fixups.append((len(self.words), "branch", name, (op, rs1, rs2)))
        return self.emit(0)

    def jal(self, rd, name):
        self.fixups.append((len(self.words), "jal", name, rd))
        return self.emit(0)

    def build(self):
        words = list(self.words)
        for idx, kind, name, extra in self.fixups:
            target = self.labels[name]
            if kind == "li20":
                words[idx] = enc_u("LI20", extra, target & 0xFFFFF)
            elif kind == "branch":
                op, rs1, rs2 = extra
                words[idx] = enc_b(op, rs1, rs2, target - idx * 4)
            elif kind == "jal":
                words[idx] = enc_j(extra, target - idx * 4)
        return words


def csrrw(rd, csr, rs1):
    return enc_i("CSRRW", rd, rs1, CSR[csr] if isinstance(csr, str) else csr)


def csrrs(rd, csr, rs1=0):
    return enc_i("CSRRS", rd, rs1, CSR[csr] if isinstance(csr, str) else csr)


def cache_op(sel, rs1):
    # CACHE imm15: 0 clean / 1 invalidate / 2 clean+invalidate, by rs1
    return enc_i("CACHE", 0, rs1, sel)


FENCE_I = enc_i("SYSTEM", 0, 0, SYS_FUNCT["FENCE_I"])


# --------------------------------------------------------------------------
# Directed programs (hand-computed expected state)
# --------------------------------------------------------------------------


# Stage 5 paging helpers (DECISIONS #16).  Layout used by the paging
# directed/random programs: root table PA 0x20000, L1 0x21000,
# L0 0x22000; root[0] is a 1 GiB identity superpage (code, handler,
# page tables, scratch all reachable at their physical addresses),
# VA 0x40000000 walks root[1] -> L1[0] -> L0.
SFENCE_VMA = enc_i("SYSTEM", 0, 0, SYS_FUNCT["SFENCE_VMA"])
PTE_V, PTE_R, PTE_W, PTE_X = 1, 2, 4, 8
PTE_U, PTE_G, PTE_A, PTE_D = 16, 32, 64, 128
PT_ROOT, PT_L1, PT_L0 = 0x20000, 0x21000, 0x22000
ALIAS = 0x40000000


def pte_word(pa, flags):
    return ((pa >> 12) << 10) | flags


def emit_li(p, rd, value):
    for w in _li64_words(rd, value):
        p.emit(w)
    return p


def emit_poke64(p, addr, value, rval=28, raddr=29):
    """Store a 64-bit constant at a physical/identity address."""
    emit_li(p, rval, value)
    emit_li(p, raddr, addr)
    p.emit(enc_s("SD", rval, raddr, 0))
    return p


def emit_pt_setup(p, l0_entries, root_extra=None, l1_entries=None):
    """Identity root + alias walk to L0 with the given
    {index: pte} entries; does not enable paging."""
    emit_poke64(p, PT_ROOT, pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X
                                     | PTE_A | PTE_D))
    emit_poke64(p, PT_ROOT + 8, pte_word(PT_L1, PTE_V))
    for idx, val in (root_extra or {}).items():
        emit_poke64(p, PT_ROOT + idx * 8, val)
    emit_poke64(p, PT_L1, pte_word(PT_L0, PTE_V))
    for idx, val in (l1_entries or {}).items():
        emit_poke64(p, PT_L1 + idx * 8, val)
    for idx, val in l0_entries.items():
        emit_poke64(p, PT_L0 + idx * 8, val)
    return p


def emit_enable_paging(p, asid=0, reg=28):
    emit_li(p, reg, (1 << 63) | (asid << 44) | (PT_ROOT >> 12))
    p.emit(csrrw(0, "ptbr", reg)).emit(SFENCE_VMA)
    return p


def emit_sd_settle(p, tbase=30, scratch=16):
    """Wait out an SD transfer deterministically (DECISIONS #19):
    zero mtime, arm mtimecmp[0] 1200 ticks out (12000 cycles at
    the TB 100 MHz clk / 10 MHz mtime prescaler, DECISIONS #43), WFI with sie=ST
    and sstatus.SIE=0 (RTL idles until the timer pends; the golden
    model treats WFI as a NOP and has already completed the command
    functionally), then disarm.  Commit traces stay identical and
    BUSY is never observed.  tbase must hold TIMER_BASE; clobbers
    scratch, sie and mtime/mtimecmp[0].  12000 cycles covers the
    longest modelled transfer (~530 SPI bytes at clk_div=0,
    ~9600 cycles)."""
    p.emit(enc_s("SD", 0, tbase, MTIME - TIMER_BASE))
    p.li20(scratch, 1200)
    p.emit(enc_s("SD", scratch, tbase, MTIMECMP[0] - TIMER_BASE))
    p.li20(scratch, 1 << 5)
    p.emit(csrrw(0, "sie", scratch))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(csrrw(0, "sie", 0))
    p.li20(scratch, -1)
    p.emit(enc_s("SD", scratch, tbase, MTIMECMP[0] - TIMER_BASE))
    return p


def emit_handler(p):
    """Count traps in r20, last cause r21, last stval r24, skip the
    faulting instruction; EBREAK halts.  Clobbers r6."""
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "stval"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    return p



def directed_programs():
    progs = []

    # 1. ALU / branch loop / load-store / call / ALU_R3 / bit tricks.
    p = Prog()
    p.li20(1, 0).li20(2, 1).li20(3, 11)                 # sum, i, limit
    p.label("loop").emit(enc_alu_r("ADD", 1, 1, 2))
    p.emit(enc_i("ADDI", 2, 2, 1)).branch("BLT", 2, 3, "loop")
    p.jal(31, "double")
    p.li20(5, 100).li20(6, -7)
    p.emit(enc_alu_r("MUL", 7, 5, 6))                   # -700
    p.emit(enc_alu_r("DIV", 8, 5, 6))                   # -14
    p.emit(enc_alu_r("REM", 9, 5, 6))                   # 2
    p.li20(10, 0x1000)
    p.emit(enc_s("SD", 7, 10, 16))
    p.emit(enc_i("LD", 11, 10, 16))                     # -700
    p.emit(enc_i("LW", 12, 10, 16))                     # sext32(-700)
    p.emit(enc_i("LBU", 13, 10, 16))                    # low byte of -700
    p.li20(14, 5).li20(15, 7).li20(16, 1)
    p.emit(enc_r("ALU_R3", 17, 14, 15, (16 << 5) | 0))  # ADDC 5+7+1=13
    p.emit(enc_r("ALU_R3", 18, 14, 15, (16 << 5) | 1))  # SUBB 5-7-1=-3
    p.emit(enc_r("ALU_R3", 19, 14, 15, (16 << 5) | 2))  # MADD 5*7+1=36
    p.emit(enc_alu_r("CLZ", 20, 16))                    # 63
    p.emit(enc_alu_r("POPCNT", 21, 7))                  # popcount(-700)
    p.emit(enc_alu_r("MIN", 22, 5, 6))                  # -7
    p.emit(enc_alu_r("MAXU", 23, 5, 6))                 # -7 as unsigned
    p.label("end").emit(EBREAK)
    p.label("double").emit(enc_alu_r("ADD", 1, 1, 1))
    p.emit(enc_i("JALR", 0, 31, 0))
    progs.append(dict(
        name="alu_branch_ls_call", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 110, 2: 11, 7: (-700) & MASK64,
                           8: (-14) & MASK64, 9: 2, 11: (-700) & MASK64,
                           12: (-700) & MASK64, 13: (-700) & 0xFF,
                           17: 13, 18: (-3) & MASK64, 19: 36, 20: 63,
                           21: bin((-700) & MASK64).count("1"),
                           22: (-7) & MASK64, 23: (-7) & MASK64}}))

    # 2. Trap dispatch + ERET: ECALL, illegal, misaligned load, EBREAK.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(enc_i("ADDI", 22, 0, 1))
    p.emit(ECALL)
    p.emit(enc_i("ADDI", 22, 22, 10))
    p.emit(0x7F << 25)                                  # reserved opcode
    p.emit(enc_i("ADDI", 22, 22, 100))
    p.li20(2, 0x1002).emit(enc_i("LD", 3, 2, 0))        # misaligned
    p.emit(enc_i("ADDI", 22, 22, 1000))
    p.emit(EBREAK)                                      # trap (stvec != 0)
    p.label("handler")
    p.emit(csrrs(21, "scause"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 5, 0, 3)).branch("BEQ", 21, 5, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="trap_eret", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {3: 0, 20: 4, 21: 3, 22: 1111}}))

    # 3. PMP: U-mode confined to low 64 KiB NAPOT RWX region.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(1, 8191).emit(csrrw(0, 0x3B0, 1))            # pmpaddr0: 64K@0
    p.li20(1, 0x1F).emit(csrrw(0, 0x3A0, 1))            # pmpcfg0 RWX NAPOT
    p.li20_label(1, "user").emit(csrrw(0, "sepc", 1))
    p.emit(csrrs(2, "sstatus")).emit(enc_i("ORI", 2, 2, 4))  # SPP=1: return to U (ISA polarity)
    p.emit(csrrw(0, "sstatus", 2)).emit(ERET)
    p.label("user")
    p.emit(enc_i("ADDI", 22, 0, 7))
    p.li20(3, 0x20000).emit(enc_i("LD", 4, 3, 0))       # PMP load fault
    p.emit(enc_i("ADDI", 22, 22, 10))
    p.li20(3, 0x1000).emit(enc_s("SD", 22, 3, 0))
    p.emit(enc_i("LD", 5, 3, 0))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)              # back to U
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="pmp_user", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {4: 0, 5: 17, 20: 2, 21: 3, 22: 17}}))

    # 4. UART hello + RX echo (poll status, read byte, write it back).
    p = Prog()
    p.emit(enc_u("LUI", 10, 0x10000))                   # 0x10000000
    for ch in b"Hi\n":
        p.li20(1, ch).emit(enc_s("SB", 1, 10, 0))
    p.label("poll").emit(enc_i("LB", 2, 10, 8))
    p.emit(enc_i("ANDI", 2, 2, 1)).branch("BEQ", 2, 0, "poll")
    p.emit(enc_i("LB", 3, 10, 0)).emit(enc_s("SB", 3, 10, 0))
    p.emit(enc_i("ADDI", 22, 3, 0)).emit(EBREAK)
    progs.append(dict(
        name="uart_hello_echo", words=p.build(), input=b"Z",
        expected={"halted": 1, "cause": 3, "uart": "Hi\nZ",
                  "regs": {22: ord("Z")}}))

    # 5. Timer interrupt (stimecmp) interrupting a spin loop.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(csrrs(2, "time")).emit(enc_i("ADDI", 2, 2, 80))
    p.emit(csrrw(0, 0x14D, 2))                          # stimecmp
    p.li20(2, 32).emit(csrrw(0, "sie", 2))              # ST enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.label("loop").emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "loop")
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("SRLI", 6, 21, 63))
    p.branch("BNE", 6, 0, "irq")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)           # EBREAK trap: halt
    p.label("irq")
    p.li20(6, -1).emit(csrrw(0, 0x14D, 6))              # disarm timer
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(enc_i("ADDI", 23, 23, 1))
    p.emit(ERET)
    progs.append(dict(
        name="timer_interrupt", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3, "regs": {20: 1, 23: 1}}))

    # 6. Vectored traps + software interrupt via sip.
    p = Prog()
    p.li20_label(1, "vectors").emit(enc_i("ADDI", 1, 1, 1))  # vectored
    p.emit(csrrw(0, "stvec", 1))
    p.li20(2, 2).emit(csrrw(0, "sip", 2))               # SS pending
    p.emit(csrrw(0, "sie", 2))                          # SS enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.label("loop").emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "loop")
    p.emit(EBREAK)                                      # cause 3 -> slot 3
    p.label("vectors")
    p.emit(NOP)                                         # slot 0
    p.jal(0, "irq_body")                                # slot 1 (SS)
    p.emit(NOP)                                         # slot 2
    p.jal(0, "halt_body")                               # slot 3 (EBREAK)
    p.label("irq_body")
    p.emit(csrrw(0, "sip", 0)).emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    p.label("halt_body")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="vectored_software_irq", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3, "regs": {20: 1}}))


    # 7. External interrupt pin (TB asserts it from cycle 60).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 512).emit(csrrw(0, "sie", 2))             # SE enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.label("loop").emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "loop")
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("SRLI", 6, 21, 63))
    p.branch("BNE", 6, 0, "irq")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    p.label("irq")
    p.emit(csrrw(0, "sie", 0))                          # pin stays high
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    progs.append(dict(
        name="external_interrupt", words=p.build(), input=b"",
        generics={"EXT_IRQ_CYCLE": 60},
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 1, 21: 3}}))

    # 8. WFI wakes on enabled-but-globally-masked timer, then retires.
    p = Prog()
    p.emit(csrrs(2, "time")).emit(enc_i("ADDI", 2, 2, 60))
    p.emit(csrrw(0, 0x14D, 2))                          # stimecmp
    p.li20(2, 32).emit(csrrw(0, "sie", 2))              # ST enable, SIE=0
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("ADDI", 22, 0, 42)).emit(EBREAK)       # stvec=0: halt
    progs.append(dict(
        name="wfi_wake", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3, "regs": {22: 42}}))

    # 9. Locked PMP region faults S-mode stores; locked cfg write ignored.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(1, 8191).emit(csrrw(0, 0x3B0, 1))            # 64K NAPOT @0
    p.li20(1, 0x9D).emit(csrrw(0, 0x3A0, 1))            # lock|NAPOT|R|X
    p.li20(3, 0x1000).emit(enc_s("SD", 22, 3, 0))       # S store: fault 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.li20(1, 0).emit(csrrw(0, 0x3A0, 1))               # unlock: ignored
    p.emit(enc_s("SD", 22, 3, 0))                       # faults again
    p.emit(enc_i("ADDI", 22, 22, 10))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="pmp_locked", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 3, 21: 3, 22: 11}}))

    # 10. CSR rules: unknown/RO-write illegal, sarch reports FP+SIMD+atomics+paging,
    #     hartid zero, fcsr traps while FS = 0 then stores once FS
    #     is enabled, CFREEZE freezes cycle counter.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(enc_i("CSRRW", 5, 5, 0x777))                 # unknown: illegal
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(csrrw(5, "cycle", 5))                        # RO write: illegal
    p.emit(enc_i("ADDI", 22, 22, 10))
    p.emit(csrrs(7, 0xF15)).emit(csrrs(8, "hartid"))    # sarch, hartid=0
    p.emit(csrrs(10, "fcsr"))                           # FS=0: illegal
    p.emit(enc_i("ADDI", 22, 22, 100))
    p.li20(2, 32).emit(csrrw(0, "sstatus", 2))          # FS = Initial
    p.li20(9, 0x155).emit(csrrw(0, "fcsr", 9))
    p.emit(csrrs(10, "fcsr"))                           # 0x155 & 0x1FF
    p.emit(csrrs(11, "cycle"))
    p.li20(2, 512).emit(csrrw(0, "sstatus", 2))         # CFREEZE
    p.emit(csrrs(12, "cycle")).emit(csrrs(13, "cycle"))
    p.emit(enc_alu_r("SUB", 14, 13, 12))                # frozen: 0
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="csr_rules", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {7: 0x1017, 8: 0, 10: 0x155, 14: 0,
                           20: 4, 21: 3, 22: 111}}))

    # 11. Misaligned fetch via JALR (cause 0, sepc = target), handler
    #     redirects sepc to a resume label; divide corners.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 1).emit(enc_i("SLLI", 2, 2, 63))          # INT64_MIN
    p.li20(3, -1)
    p.emit(enc_alu_r("DIV", 4, 2, 3))                   # INT_MIN / -1
    p.emit(enc_alu_r("REM", 5, 2, 3))                   # 0
    p.emit(enc_alu_r("DIV", 16, 2, 0))                   # div0: all ones
    p.emit(enc_alu_r("REMU", 7, 2, 0))                  # div0: dividend
    p.emit(enc_alu_r("MULHU", 8, 3, 3))                 # (2^64-1)^2 >> 64
    p.emit(enc_alu_r("MULHSU", 9, 3, 3))                 # -1 * (2^64-1) >> 64
    p.emit(enc_alu_r("DIVW", 10, 3, 0))                 # -1
    p.li20(1, 6).emit(enc_i("JALR", 31, 1, 0))          # fetch @6: fault
    p.label("resume").emit(enc_i("ADDI", 22, 0, 99)).emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(23, "sepc"))                           # faulting pc = 6
    p.li20_label(6, "resume").emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="misalign_fetch_div", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {4: 1 << 63, 5: 0, 16: MASK64, 7: 1 << 63,
                           8: MASK64 - 1, 9: MASK64, 10: MASK64,
                           20: 2, 21: 3, 22: 99, 23: 6}}))

    # 12. D-cache write-back + CACHE clean/invalidate/flush semantics.
    #     Invalidate dropping a dirty line proves stores did not write
    #     through; clean/flush then invalidate proves they wrote back.
    p = Prog()
    p.li20(10, 0x10000)
    p.li20(1, 111).emit(enc_s("SD", 1, 10, 0))          # miss, dirty
    p.emit(enc_i("LD", 2, 10, 0))                       # hit: 111
    p.emit(cache_op(1, 10))                             # invalidate (drop)
    p.emit(enc_i("LD", 3, 10, 0))                       # miss: RAM = 0
    p.li20(1, 222).emit(enc_s("SD", 1, 10, 0))          # hit, dirty
    p.emit(cache_op(0, 10))                             # clean: write back
    p.emit(cache_op(1, 10))                             # invalidate (clean)
    p.emit(enc_i("LD", 4, 10, 0))                       # miss: RAM = 222
    p.li20(1, 33).emit(enc_s("SB", 1, 10, 8))           # hit, byte merge
    p.emit(enc_i("LD", 5, 10, 8))                       # hit: 33
    p.emit(cache_op(2, 10))                             # flush
    p.emit(enc_i("LD", 6, 10, 8))                       # miss: RAM = 33
    p.emit(EBREAK)
    progs.append(dict(
        name="cache_writeback_clean_invalidate", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 111, 3: 0, 4: 222, 5: 33, 6: 33},
                  # misses: SD, LD-after-invalidate, LD-after-clean+inv,
                  # LD-after-flush; hits: LD, SD, SB, LD
                  "dcache_misses": 4, "dcache_hits": 4}))

    # 13. D-cache 2-way LRU eviction with dirty writeback.  A/B/C share
    #     one set (index bits [11:5] = 0, tags differ).  Stage 3 counts
    #     differ from Stage 2 (1h/6m) by design: the LD B / LD A after
    #     SD C execute out of order, bypassing the uncommitted store
    #     (different addresses, forwarding check passes), and hit the
    #     lines that in-order execution would already have evicted.
    #     Values are identical; only the access order changed.
    #     DECISIONS #36 pipelined D-cache read adds a cycle to the
    #     LD A hit, shifting one later access from miss to hit
    #     (4h/3m); values and trace are unchanged.
    p = Prog()
    p.li20(10, 0x10000).li20(11, 0x11000).li20(12, 0x12000)
    p.li20(1, 10).emit(enc_s("SD", 1, 10, 0))           # A miss, dirty
    p.li20(1, 20).emit(enc_s("SD", 1, 11, 0))           # B miss, dirty
    p.emit(enc_i("LD", 2, 10, 0))                       # A hit -> B is LRU
    p.li20(1, 30).emit(enc_s("SD", 1, 12, 0))           # C miss, evicts B
    p.emit(enc_i("LD", 3, 11, 0))                       # B miss: RAM = 20
    p.emit(enc_i("LD", 4, 10, 0))                       # A miss: RAM = 10
    p.emit(enc_i("LD", 5, 12, 0))                       # C miss: RAM = 30
    p.emit(EBREAK)
    progs.append(dict(
        name="cache_eviction_lru", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 10, 3: 20, 4: 10, 5: 30},
                  "dcache_misses": 3, "dcache_hits": 4}))

    # 14. UART MMIO is never cached: consecutive RX loads consume
    #     distinct bytes, status reflects the queue, no D-cache access
    #     is counted at all.
    p = Prog()
    p.emit(enc_u("LUI", 10, 0x10000))                   # 0x10000000
    p.emit(enc_i("LB", 1, 10, 0))                       # 'A', consumed
    p.emit(enc_i("LB", 2, 10, 0))                       # 'B', consumed
    p.emit(enc_i("LB", 3, 10, 8))                       # status: TX only = 2
    p.li20(4, ord("X")).emit(enc_s("SB", 4, 10, 0))     # TX 'X'
    p.emit(enc_i("LB", 5, 10, 8))                       # status still 2
    p.emit(EBREAK)
    progs.append(dict(
        name="cache_mmio_bypass", words=p.build(), input=b"AB",
        expected={"halted": 1, "cause": 3, "uart": "X",
                  "regs": {1: 65, 2: 66, 3: 2, 5: 2},
                  "dcache_hits": 0, "dcache_misses": 0}))

    # 15. Self-modifying code done properly: store new instruction,
    #     CACHE clean, FENCE.I, execute it (F64-ISA.md section 10).
    p = Prog()
    p.jal(0, "start")
    p.label("target").emit(enc_i("ADDI", 22, 0, 1))     # patched to 77
    p.emit(EBREAK)
    p.label("patch").emit(enc_i("ADDI", 22, 0, 77))     # data, not executed
    p.label("start")
    p.li20_label(10, "target").li20_label(11, "patch")
    p.emit(enc_i("LW", 1, 11, 0)).emit(enc_s("SW", 1, 10, 0))
    p.emit(cache_op(0, 10))                             # clean D line
    p.emit(FENCE_I)                                     # drop I lines
    p.jal(0, "target")
    progs.append(dict(
        name="cache_selfmod_fencei", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3, "regs": {22: 77}}))

    # 16. I/D coherence is NOT automatic (architectural, ISA section
    #     10): the same patch without CACHE clean + FENCE.I executes
    #     the stale cached instruction.  Software must not rely on
    #     coherence it did not ask for.
    p = Prog()
    p.jal(0, "start")
    p.label("target").emit(enc_i("ADDI", 22, 0, 1))
    p.emit(EBREAK)
    p.label("patch").emit(enc_i("ADDI", 22, 0, 77))
    p.label("start")
    p.li20_label(10, "target").li20_label(11, "patch")
    p.emit(enc_i("LW", 1, 11, 0)).emit(enc_s("SW", 1, 10, 0))
    p.jal(0, "target")                                  # no clean/fence
    progs.append(dict(
        name="cache_selfmod_stale_without_fence", words=p.build(),
        input=b"",
        expected={"halted": 1, "cause": 3, "regs": {22: 1}}))

    # 17. A cached line does not bypass PMP: load caches the line in
    #     S mode, then a locked PMP region denies reads and the next
    #     load faults (cause 5) despite the D-cache hit.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(10, 0x10000).li20(1, 55)
    p.emit(enc_s("SD", 1, 10, 0)).emit(enc_i("LD", 2, 10, 0))   # 55, cached
    p.li20(1, 0x5FFF).emit(csrrw(0, 0x3B0, 1))  # 64 KiB NAPOT @ 0x10000
    p.li20(1, 0x9E).emit(csrrw(0, 0x3A0, 1))    # lock|NAPOT|W|X, no R
    p.emit(enc_i("LD", 3, 10, 0))                       # PMP fault, cached
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="cache_pmp_no_bypass", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 55, 3: 0, 20: 2, 21: 3}}))

    # 18. Timer interrupt lands while the core is thrashing one D-cache
    #     set (a fill/eviction nearly every load): it is taken
    #     precisely, the handler runs once, execution resumes and the
    #     interrupted loads still complete with correct data.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(10, 0x10000).li20(11, 0x11000).li20(12, 0x12000)
    p.li20(1, 1).emit(enc_s("SD", 1, 10, 0))
    p.li20(1, 2).emit(enc_s("SD", 1, 11, 0))
    p.li20(1, 3).emit(enc_s("SD", 1, 12, 0))
    p.emit(csrrs(2, "time")).emit(enc_i("ADDI", 2, 2, 40))
    p.emit(csrrw(0, 0x14D, 2))                          # stimecmp
    p.li20(2, 32).emit(csrrw(0, "sie", 2))              # ST enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.label("loop")
    p.emit(enc_i("LD", 5, 10, 0)).emit(enc_i("LD", 6, 11, 0))
    p.emit(enc_i("LD", 7, 12, 0))
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BNE", 20, 0, "done")
    p.li20(8, 500).branch("BLT", 22, 8, "loop")
    p.label("done")
    p.emit(enc_i("LD", 5, 10, 0)).emit(enc_i("LD", 6, 11, 0))
    p.emit(enc_i("LD", 7, 12, 0)).emit(EBREAK)
    p.label("handler")                                  # scratch: r9 only
    p.emit(csrrs(21, "scause")).emit(enc_i("SRLI", 9, 21, 63))
    p.branch("BNE", 9, 0, "irq")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)           # EBREAK trap: halt
    p.label("irq")
    p.li20(9, -1).emit(csrrw(0, 0x14D, 9))              # disarm timer
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    progs.append(dict(
        name="cache_interrupt_during_miss", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {5: 1, 6: 2, 7: 3, 20: 1}}))

    # 19. CACHE is PMP-checked like a store (DECISIONS #12): U mode
    #     maintains lines inside its 64 KiB RWX region, then CACHE
    #     invalidate of the UART address (no matching region) traps
    #     precisely, cause 7, stval = address; the denied op and the
    #     following instruction do not retire.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(1, 8191).emit(csrrw(0, 0x3B0, 1))            # pmpaddr0: 64K@0
    p.li20(1, 0x1F).emit(csrrw(0, 0x3A0, 1))            # pmpcfg0 RWX NAPOT
    p.li20_label(1, "user").emit(csrrw(0, "sepc", 1))
    p.emit(csrrs(2, "sstatus")).emit(enc_i("ORI", 2, 2, 4))  # SPP=1: return to U (ISA polarity)
    p.emit(csrrw(0, "sstatus", 2)).emit(ERET)
    p.label("user")
    p.li20(3, 0x4000)
    p.emit(cache_op(0, 3)).emit(cache_op(1, 3)).emit(cache_op(2, 3))
    p.emit(enc_i("ADDI", 22, 0, 7))
    p.emit(enc_u("LUI", 3, 0x10000))                    # UART 0x10000000
    p.emit(cache_op(1, 3))                              # PMP trap cause 7
    p.emit(enc_i("ADDI", 22, 0, 99))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(23, "stval"))
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="cache_pmp_user", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {21: 7, 22: 7, 23: 0x10000000}}))


    # 20. Stage 2 dual issue: independent pairs retire together,
    #     RAW/WAW pairs serialise correctly, load/store in slot 0
    #     pair with an independent ALU op in slot 1, taken branch
    #     issues alone (fall-through not executed).
    p = Prog()
    p.li20(1, 10).li20(2, 20).li20(3, 30).li20(4, 40)
    p.emit(enc_alu_r("ADD", 5, 1, 2))                  # 30
    p.emit(enc_alu_r("ADD", 6, 3, 4))                  # 70, pairs w/ prev
    p.emit(enc_i("ADDI", 7, 5, 1))                     # RAW on r5: 31
    p.emit(enc_i("ADDI", 8, 6, 2))                     # 72
    p.emit(enc_i("ADDI", 9, 0, 1)).emit(enc_i("ADDI", 9, 0, 2))  # WAW: 2
    p.li20(10, 0x2000)
    p.emit(enc_s("SD", 5, 10, 0))                      # store slot 0
    p.emit(enc_i("ADDI", 11, 0, 77))                   # ALU slot 1
    p.emit(enc_i("LD", 12, 10, 0))                     # load slot 0: 30
    p.emit(enc_i("ADDI", 13, 0, 88))                   # ALU slot 1
    p.emit(enc_i("ADDI", 14, 12, 1))                   # load-use: 31
    p.branch("BEQ", 0, 0, "skip")
    p.emit(enc_i("ADDI", 15, 0, 99))                   # not executed
    p.label("skip").emit(enc_i("ADDI", 15, 0, 55))
    for r in range(16, 24):                             # 8 independent
        p.li20(r, r)
    p.emit(EBREAK)
    progs.append(dict(
        name="dual_issue_pairs", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {5: 30, 6: 70, 7: 31, 8: 72, 9: 2, 11: 77,
                           12: 30, 13: 88, 14: 31, 15: 55,
                           16: 16, 17: 17, 18: 18, 19: 19, 20: 20,
                           21: 21, 22: 22, 23: 23}}))

    # 21. Precise trap with a paired partner: a faulting load in
    #     slot 0 pairs with an independent ADDI in slot 1; the trap
    #     flushes both, so r22 keeps its old value and sepc is the
    #     load's PC.  Same for an illegal slot 0.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(enc_i("ADDI", 22, 0, 7))
    p.li20(10, 0x40000)                                 # outside RAM
    p.label("fault").emit(enc_i("LD", 5, 10, 0))        # load fault
    p.emit(enc_i("ADDI", 22, 0, 99))                   # paired: flushed
    p.emit(enc_i("ADDI", 23, 0, 1))                     # handler skips to
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "sepc"))
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="dual_issue_trap_flush", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {21: 5, 22: 7, 23: 0}}))


    # 22. Stage 3 rename: WAW and WAR false dependences eliminated.
    #     r2 must read the OLD r1, r3 the NEW r1, with no serialising
    #     stall between the two writes to r1; same pattern on r6.
    p = Prog()
    p.li20(1, 10)
    p.emit(enc_i("ADDI", 2, 1, 1))                      # r2 = 11 (old r1)
    p.li20(1, 99)                                       # WAW on r1
    p.emit(enc_i("ADDI", 3, 1, 1))                      # r3 = 100 (new r1)
    p.li20(6, 20)
    p.emit(enc_i("ADDI", 7, 6, 1))                      # r7 = 21 (WAR)
    p.li20(6, 30)
    p.emit(enc_i("ADDI", 8, 6, 1))                      # r8 = 31
    p.li20(4, 5).emit(enc_i("ADDI", 4, 4, 1))           # r4 = 6 (RAW)
    p.li20(4, 7).emit(enc_i("ADDI", 5, 4, 1))           # r5 = 8
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_waw_war_rename", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 99, 2: 11, 3: 100, 4: 7, 5: 8,
                           6: 30, 7: 21, 8: 31}}))

    # 23. Store-to-load forwarding and ordering: partial overlaps
    #     merge forwarded bytes over cache data; a load whose older
    #     store's address depends on a chain waits for the address,
    #     then forwards; a load to a different address bypasses.
    p = Prog()
    p.li20(10, 0x2000).li20(1, 1000)                    # 0x3e8
    p.emit(enc_s("SD", 1, 10, 0))
    p.emit(enc_i("LD", 2, 10, 0))                       # forward: 1000
    p.li20(3, 7).emit(enc_s("SB", 3, 10, 1))            # byte1 = 7
    p.emit(enc_i("LD", 4, 10, 0))                       # 0x7e8 = 2024
    p.li20(3, 0x1234).emit(enc_s("SH", 3, 10, 2))       # bytes2-3
    p.emit(enc_i("LD", 5, 10, 0))                       # 0x123407e8
    p.emit(enc_i("LWU", 6, 10, 0))                      # low word
    p.li20(11, 0x2000)
    p.emit(enc_i("ADDI", 11, 11, 64))                   # addr chain
    p.emit(enc_i("ADDI", 11, 11, 64))                   # 0x2080
    p.li20(1, 555).emit(enc_s("SD", 1, 11, 0))
    p.emit(enc_i("LD", 7, 11, 0))                       # waits, forwards
    p.emit(enc_i("LD", 8, 10, 0))                       # bypass: 0x123407e8
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_store_load_forward", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 1000, 4: 2024, 5: 0x123407E8,
                           6: 0x123407E8, 7: 555, 8: 0x123407E8}}))

    # 24. Load bypassing / independent ALU around a load miss: the
    #     load misses, independent ALU work issued after it executes
    #     during the fill, the dependent use waits for wakeup.
    p = Prog()
    p.li20(10, 0x8000).li20(1, 41)
    p.emit(enc_s("SD", 1, 10, 0))
    p.emit(cache_op(2, 10))                             # flush: force miss
    p.emit(enc_i("LD", 2, 10, 0))                       # miss, then 41
    p.li20(3, 11).li20(4, 22)
    p.emit(enc_alu_r("ADD", 5, 3, 4))                   # 33, independent
    p.emit(enc_alu_r("MUL", 6, 3, 4))                   # 242
    p.emit(enc_i("ADDI", 7, 2, 1))                      # dependent: 42
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_load_bypass_alu", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 41, 5: 33, 6: 242, 7: 42}}))

    # 25. Mispredict recovery with renamed state: wrong-path writes
    #     to r1/r2 (renamed, possibly executed) must vanish; the
    #     correct path reads the pre-branch values.  Second branch
    #     depends on a load, so younger work is in flight at resolve.
    p = Prog()
    p.li20(1, 1).li20(2, 2)
    p.branch("BEQ", 0, 0, "skip1")
    p.li20(1, 99).li20(2, 99)
    p.emit(enc_i("ADDI", 3, 1, 1))                      # wrong path
    p.label("skip1").emit(enc_i("ADDI", 3, 1, 1))       # r3 = 2
    p.li20(10, 0x2000).li20(4, 1)
    p.emit(enc_s("SD", 4, 10, 0)).emit(enc_i("LD", 5, 10, 0))
    p.branch("BEQ", 5, 4, "skip2")                      # taken
    p.li20(1, 77).li20(3, 77)
    p.label("skip2").emit(enc_i("ADDI", 6, 3, 1))       # r6 = 3
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_mispredict_rename", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 1, 2: 2, 3: 2, 6: 3}}))

    # 26. Trap precision with younger OOO work: a faulting load with
    #     independent younger ALU writes and a younger store already
    #     dispatched/executed speculatively.  None may commit: r22/r23
    #     keep old values and the store never reaches memory.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(enc_i("ADDI", 22, 0, 7)).emit(enc_i("ADDI", 23, 0, 8))
    p.li20(10, 0x2000).li20(25, 1234)
    p.li20(11, 0x40000)                                 # outside RAM
    p.label("fault").emit(enc_i("LD", 5, 11, 0))        # load fault
    p.emit(enc_i("ADDI", 22, 0, 99))                    # younger: flushed
    p.emit(enc_i("ADDI", 23, 0, 99))
    p.emit(enc_s("SD", 25, 10, 0))                      # younger store
    p.emit(enc_i("ADDI", 24, 0, 1))                     # resume point
    p.emit(enc_i("LD", 26, 10, 0))                      # store absent: 0
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(27, "sepc"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.emit(enc_i("ADDI", 6, 0, 3)).branch("BEQ", 21, 6, "halt")
    p.li20_label(6, "fault").emit(enc_i("ADDI", 6, 6, 16))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="ooo_trap_precision", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 2, 21: 3, 22: 7, 23: 8, 24: 1, 26: 0}}))

    # 27. Interrupt precision: software interrupt enabled with a
    #     burst of independent increments and stores in flight.  The
    #     interrupt is taken at a commit boundary, the handler runs
    #     once, and every instruction executes exactly once after
    #     ERET (final count and stored value exact).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 2).emit(csrrw(0, "sip", 2))               # SS pending
    p.emit(csrrw(0, "sie", 2))                          # SS enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.li20(10, 0x2000)
    for _ in range(20):
        p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_s("SD", 22, 10, 0)).emit(enc_i("LD", 23, 10, 0))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("SRLI", 6, 21, 63))
    p.branch("BNE", 6, 0, "irq")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)           # EBREAK: halt
    p.label("irq")
    p.emit(csrrw(0, "sip", 0))
    p.emit(enc_i("ADDI", 20, 20, 1)).emit(ERET)
    progs.append(dict(
        name="ooo_interrupt_precision", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 1, 22: 20, 23: 20}}))

    # 28. ROB-full backpressure: loads cycling through three lines
    #     of one D-cache set miss almost every time, so commit crawls
    #     at fill speed while fetch/dispatch run 2-wide and independent
    #     ALU work executes behind the blocked head.  The 96-entry ROB
    #     fills and dispatch stalls (marker in the trace) without
    #     losing or reordering anything.  (A pure dependent chain
    #     fills the 32-entry IQ first, which is also backpressure but
    #     does not reach the ROB limit.)
    p = Prog()
    p.li20(10, 0x10000).li20(11, 0x11000).li20(12, 0x12000)
    p.li20(1, 1).emit(enc_s("SD", 1, 10, 0))
    p.li20(1, 2).emit(enc_s("SD", 1, 11, 0))
    p.li20(1, 3).emit(enc_s("SD", 1, 12, 0))
    for i in range(120):
        p.emit(enc_i("LD", 5, 10 + (i % 3), 0))   # WAW-renamed, no consumer
        p.emit(enc_i("ADDI", 2, 0, 3))            # independent ALU work:
        p.emit(enc_i("ADDI", 16 + (i % 8), 0, 1))  # rotating destinations,
        p.emit(enc_i("ADDI", 24 + (i % 8), 0, 2))  # no chains, leaves IQ
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_rob_full", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {2: 3, 5: 3, 16: 1, 23: 1, 24: 2, 31: 2},
                  "rob_full_min": 1}))

    # 29. Branch predictor learning: a 200-iteration loop branch is
    #     mispredicted at most twice (first taken, final exit) once
    #     the BTB/gshare train, and the loop runs near 2-wide.
    p = Prog()
    p.li20(1, 0).li20(2, 0).li20(3, 200)
    p.label("loop").emit(enc_alu_r("ADD", 2, 2, 1))
    p.emit(enc_i("ADDI", 1, 1, 1)).branch("BLT", 1, 3, "loop")
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_branch_predictor_loop", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 200, 2: 19900},
                  "mispredicts_max": 4, "cycles_max": 700}))

    # 30. MMIO serialised at commit: a UART store on the wrong path
    #     of a taken branch must never emit its byte; only the
    #     correct-path store does.
    p = Prog()
    p.emit(enc_u("LUI", 10, 0x10000))                   # UART
    p.branch("BEQ", 0, 0, "skip")
    p.li20(1, ord("X")).emit(enc_s("SB", 1, 10, 0))     # wrong path
    p.label("skip")
    p.li20(1, ord("Y")).emit(enc_s("SB", 1, 10, 0))
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_mmio_serialised", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3, "uart": "Y",
                  "dcache_hits": 0, "dcache_misses": 0}))

    # 31. Scalar FP basic (Stage 4a): FS enable, FLD/FADD/FSUB/FMUL/
    #     FDIV/FSQRT/FMA/FMIN/FMAX/compare/sign/conversions/moves/
    #     class, results dumped to GPRs, fcsr read back.  Commit
    #     trace diffed against the golden model (FP writes trace as
    #     rd = 32+vd).
    import struct as _st
    d2b = lambda x: _st.unpack("<Q", _st.pack("<d", x))[0]
    s2b = lambda x: _st.unpack("<I", _st.pack("<f", x))[0]
    box = lambda b: 0xFFFFFFFF00000000 | b

    def data64(p, value):
        p.emit(value & 0xFFFFFFFF).emit((value >> 32) & 0xFFFFFFFF)
        return p

    def enable_fs(p, reg=28):
        return p.li20(reg, 32).emit(csrrw(0, "sstatus", reg))

    def align8(p):
        if len(p.words) % 2:
            p.emit(NOP)
        return p

    p = Prog()
    enable_fs(p)
    p.li20_label(10, "vals")
    p.emit(enc_i("FLD", 1, 10, 0))                      # 1.5
    p.emit(enc_i("FLD", 2, 10, 8))                      # -2.25
    p.emit(enc_i("FLD", 9, 10, 16))                     # 6.25
    p.emit(enc_fp_r("FADD", 3, 1, 2))
    p.emit(enc_fp_r("FSUB", 4, 1, 2))
    p.emit(enc_fp_r("FMUL", 5, 1, 2))
    p.emit(enc_fp_r("FDIV", 6, 2, 1))
    p.emit(enc_fp_r("FSQRT", 7, 9, 0))
    p.emit(enc_fp_r3("FMADD", 8, 1, 1, 2))
    p.emit(enc_fp_r("FMIN", 11, 1, 2))
    p.emit(enc_fp_r("FMAX", 12, 1, 2))
    p.emit(enc_fp_r("FEQ", 20, 1, 1))
    p.emit(enc_fp_r("FLT", 21, 2, 1))
    p.emit(enc_fp_r("FLE", 22, 1, 2))
    p.emit(enc_fp_r("FSGNJN", 13, 1, 2))
    p.emit(enc_fp_mv("FCVT.L.D", 23, 3))
    p.emit(enc_fp_mv("FCVT.S.D", 14, 1))
    p.emit(enc_fp_mv("FCLASS.D", 24, 2))
    for vd, rd in ((3, 3), (4, 4), (5, 5), (6, 6), (7, 7), (8, 8),
                   (11, 11), (12, 12), (13, 13), (14, 14)):
        p.emit(enc_fp_mv("FMV.X.D", rd, vd))
    p.emit(csrrs(15, "fcsr"))
    p.emit(EBREAK)
    align8(p)
    p.label("vals")
    data64(p, d2b(1.5)); data64(p, d2b(-2.25)); data64(p, d2b(6.25))
    progs.append(dict(
        name="fp_basic", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {3: d2b(-0.75), 4: d2b(3.75), 5: d2b(-3.375),
                           6: d2b(-1.5), 7: d2b(2.5), 8: d2b(0.0),
                           11: d2b(-2.25), 12: d2b(1.5), 13: d2b(1.5),
                           14: box(s2b(1.5)), 15: 0x01,
                           20: 1, 21: 1, 22: 0, 23: (-1) & MASK64,
                           24: 1 << 1}}))

    # 32. FP edge cases: rounding modes on a tie, inf/NaN/subnormal,
    #     overflow, FTZ, saturating conversions, dynamic rounding.
    p = Prog()
    enable_fs(p)
    p.li20_label(10, "vals")
    p.emit(enc_i("FLD", 1, 10, 0))                      # 1.0
    p.emit(enc_i("FLD", 2, 10, 8))                      # 2^-53
    p.emit(enc_fp_r("FADD", 3, 1, 2, rm="RNE"))         # tie -> 1.0
    p.emit(enc_fp_r("FADD", 4, 1, 2, rm="RMM"))         # tie -> 1+ulp
    p.emit(enc_fp_r("FADD", 5, 1, 2, rm="RDN"))         # -> 1.0
    p.li20(28, 3 << 5).emit(csrrw(0, "fcsr", 28))       # dyn RUP
    p.emit(enc_fp_r("FADD", 6, 1, 2))                   # -> 1+ulp
    p.li20(28, 0).emit(csrrw(0, "fcsr", 28))            # clear flags/rm
    p.emit(enc_i("FLD", 7, 10, 16))                     # +inf
    p.emit(enc_i("FLD", 8, 10, 24))                     # 0
    p.emit(enc_fp_r("FDIV", 9, 1, 8))                   # +inf DZ
    p.emit(enc_fp_r("FDIV", 11, 8, 8))                  # qNaN NV
    p.emit(enc_fp_r("FMUL", 12, 7, 8))                  # qNaN NV
    p.emit(enc_i("FLD", 13, 10, 32))                    # min subnormal
    p.emit(enc_fp_r("FADD", 14, 13, 13))                # exact 2*minsub
    p.emit(enc_i("FLD", 15, 10, 40))                    # max finite
    p.emit(enc_fp_r("FADD", 16, 15, 15))                # inf OF|NX
    p.emit(enc_fp_r("FADD", 17, 15, 15, rm="RTZ"))      # max finite
    p.li20(28, 1 << 8).emit(csrrw(0, "fcsr", 28))       # FTZ on
    p.emit(enc_fp_r("FADD", 18, 13, 13))                # flushed to 0
    p.li20(28, 0).emit(csrrw(0, "fcsr", 28))            # FTZ off, clear
    p.emit(enc_fp_mv("FCVT.L.D", 20, 7))                # inf -> max, NV
    p.emit(enc_fp_mv("FCVT.LU.D", 21, 11))              # NaN -> max, NV
    p.emit(enc_fp_mv("FCVT.W.D", 22, 2))                # tiny -> 0, NX
    for vd, rd in ((3, 3), (4, 4), (5, 5), (6, 6), (9, 9), (11, 11),
                   (12, 12), (14, 14), (16, 16), (17, 17), (18, 18)):
        p.emit(enc_fp_mv("FMV.X.D", rd, vd))
    p.emit(csrrs(19, "fcsr"))
    p.emit(EBREAK)
    align8(p)
    p.label("vals")
    data64(p, d2b(1.0)); data64(p, 0x3CA0000000000000)
    data64(p, 0x7FF0000000000000); data64(p, 0)
    data64(p, 1); data64(p, 0x7FEFFFFFFFFFFFFF)
    progs.append(dict(
        name="fp_edge", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {3: d2b(1.0), 4: d2b(1.0) + 1, 5: d2b(1.0),
                           6: d2b(1.0) + 1, 9: 0x7FF0000000000000,
                           11: 0x7FF8000000000000,
                           12: 0x7FF8000000000000, 14: 2,
                           16: 0x7FF0000000000000,
                           17: 0x7FEFFFFFFFFFFFFF, 18: 0,
                           19: 0x11, 20: (1 << 63) - 1,
                           21: MASK64, 22: 0}}))

    # 33. FS = 0 trap: FP instruction traps illegal, handler enables
    #     FS and ERETs to the same instruction, which then executes.
    #     Precise: no FP state changed by the trapping attempt.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20_label(10, "vals")
    p.emit(enc_i("FLD", 1, 10, 0))                      # traps: FS = 0
    p.emit(enc_fp_r("FADD", 3, 1, 1))
    p.emit(enc_fp_mv("FMV.X.D", 20, 3))
    p.emit(csrrs(21, "sstatus"))                        # FS Dirty now
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(22, "scause"))
    p.emit(enc_i("ADDI", 23, 23, 1))
    p.emit(enc_i("ADDI", 28, 0, 3)).branch("BEQ", 22, 28, "halt")
    p.li20(28, 32).emit(csrrw(0, "sstatus", 28))        # FS = Initial
    p.emit(ERET)                                        # retry FLD
    p.label("halt")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    align8(p)
    p.label("vals")
    data64(p, d2b(1.5))
    progs.append(dict(
        name="fp_fs_trap", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: d2b(3.0), 21: 0x62, 22: 3, 23: 2}}))

    # 34. f32: FLW/FSW, arithmetic, NaN-boxing, unboxed operand,
    #     conversions both ways, FCLASS.S, FMV.X.W sign extension.
    p = Prog()
    enable_fs(p)
    p.li20_label(10, "vals")
    p.emit(enc_i("FLW", 1, 10, 0))                      # 1.5f
    p.emit(enc_i("FLW", 2, 10, 4))                      # -2.25f
    p.emit(enc_fp_r("FADD", 3, 1, 2, fmt="S"))
    p.emit(enc_fp_r("FMUL", 4, 1, 2, fmt="S"))
    p.emit(enc_fp_r("FSQRT", 5, 6, 0, fmt="S"))         # v6 = 0 -> +0
    p.emit(enc_i("LD", 28, 10, 8))                      # unboxed 1.5f bits
    p.emit(enc_fp_mv("FMV.D.X", 7, 28))                 # raw, not boxed
    p.emit(enc_fp_r("FADD", 8, 7, 1, fmt="S"))          # canonical qNaN
    p.emit(enc_fp_mv("FCVT.D.S", 9, 1))
    p.emit(enc_fp_mv("FCVT.S.D", 11, 9))
    p.emit(enc_fp_mv("FMV.X.W", 20, 2))                 # sign-extended
    p.emit(enc_fp_mv("FCLASS.S", 21, 2))
    p.emit(enc_s("FSW", 3, 10, 16))
    p.emit(enc_i("LWU", 22, 10, 16))
    p.emit(enc_fp_mv("FMV.X.D", 23, 3))
    p.emit(enc_fp_mv("FMV.X.D", 24, 4))
    p.emit(enc_fp_mv("FMV.X.D", 25, 8))
    p.emit(enc_fp_mv("FMV.X.D", 26, 9))
    p.emit(EBREAK)
    align8(p)
    p.label("vals")
    p.emit(s2b(1.5)).emit(s2b(-2.25))
    data64(p, s2b(1.5))                                 # at offset 8
    data64(p, 0)                                        # offset 16 scratch
    progs.append(dict(
        name="fp_f32", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: _st.unpack("<q", _st.pack(
                               "<q", _st.unpack("<i", _st.pack(
                                   "<I", s2b(-2.25)))[0]))[0] & MASK64,
                           21: 1 << 1, 22: s2b(-0.75),
                           23: box(s2b(-0.75)), 24: box(s2b(-3.375)),
                           25: box(0x7FC00000), 26: d2b(1.5)}}))

    # 35. FP in the OOO core: dependence chain + WAW/WAR on v regs
    #     interleaved with integer work, FSD->FLD store forwarding,
    #     a wrong-path FP divide-by-zero whose NV/DZ flags must not
    #     pollute fcsr, and an FP accumulation loop.
    p = Prog()
    enable_fs(p)
    p.li20_label(10, "vals")
    p.emit(enc_i("FLD", 1, 10, 0))                      # 1.5
    p.emit(enc_i("FLD", 2, 10, 8))                      # 2.25
    p.emit(enc_fp_r("FADD", 3, 1, 2))                   # 3.75
    p.emit(enc_fp_r("FMUL", 3, 3, 1))                   # WAW+RAW: 5.625
    p.emit(enc_fp_r("FSUB", 4, 3, 2))                   # 3.375
    p.emit(enc_i("ADDI", 20, 0, 7))                     # integer interleave
    p.emit(enc_fp_r("FADD", 1, 4, 4))                   # WAR v1: 6.75
    p.li20(11, 0x4000)
    p.emit(enc_s("FSD", 1, 11, 0))                      # store 6.75
    p.emit(enc_i("FLD", 5, 11, 0))                      # forward: 6.75
    p.emit(enc_fp_r("FADD", 6, 5, 5))                   # 13.5
    p.branch("BEQ", 0, 0, "skip")
    p.emit(enc_fp_r("FDIV", 7, 8, 8))                   # wrong path 0/0
    p.label("skip")
    p.li20(21, 0).emit(enc_i("ADDI", 22, 0, 10))
    p.emit(enc_fp_r("FSGNJ", 9, 8, 8))                  # v9 = +0 (acc)
    p.label("loop")
    p.emit(enc_fp_r("FADD", 9, 9, 1))                   # acc += 6.75
    p.emit(enc_i("ADDI", 21, 21, 1))
    p.branch("BLT", 21, 22, "loop")
    p.emit(enc_fp_mv("FMV.X.D", 23, 6))
    p.emit(enc_fp_mv("FMV.X.D", 24, 9))
    p.emit(csrrs(25, "fcsr"))                           # must be 0
    p.emit(EBREAK)
    align8(p)
    p.label("vals")
    data64(p, d2b(1.5)); data64(p, d2b(2.25))
    progs.append(dict(
        name="fp_ooo", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 7, 21: 10, 23: d2b(13.5),
                           24: d2b(67.5), 25: 0}}))

    # 36. SIMD basic (Stage 4b): lane arithmetic at all widths,
    #     saturating/widening/narrowing, shuffle, zip/unzip,
    #     splat/shift-immediate/broadcast.  Trace diffed vs model
    #     (v writes rd = 32+vd, 128-bit value).
    def enable_fs_vs(p, reg=28):
        return p.li20(reg, 160).emit(csrrw(0, "sstatus", reg))

    def data128(p, value):
        for i in range(4):
            p.emit((value >> (32 * i)) & 0xFFFFFFFF)
        return p

    def pack(vals, bits):
        out = 0
        for i, v in enumerate(vals):
            out |= (v & ((1 << bits) - 1)) << (i * bits)
        return out

    p = Prog()
    enable_fs_vs(p)
    p.li20_label(10, "vals")
    p.emit(enc_vld(1, 10, 0))
    p.emit(enc_vld(2, 10, 16))
    p.emit(enc_v("V_R", "VADD", 3, 1, 2, width="I8"))
    p.emit(enc_v("V_R", "VSUB", 4, 1, 2, width="I16"))
    p.emit(enc_v("V_R", "VMUL", 5, 1, 2, width="I32"))
    p.emit(enc_v("V_R", "VMIN", 6, 1, 2, width="I64"))
    p.emit(enc_v("V_R", "VMAX", 7, 1, 2, width="I8"))
    p.emit(enc_v("V_R", "VSLL", 8, 1, 2, width="I32"))
    p.emit(enc_v("V_R", "VSRA", 9, 1, 2, width="I16"))
    p.emit(enc_v("V_R2", "VADD_SAT", 11, 1, 2, width="I8"))
    p.emit(enc_v("V_R2", "VMUL_WIDE", 12, 1, 2, width="I8"))
    p.emit(enc_v("V_R2", "VQMOVN", 13, 5, 2, width="I8"))
    p.emit(enc_v("V_R2", "VABS", 14, 2, 0, width="I8"))
    p.emit(enc_v("V_R2", "VNOT", 15, 1, 0, width="I64"))
    p.emit(enc_v("V_R2", "VINTERLEAVE", 16, 1, 2, width="I16"))
    p.emit(enc_v("V_R2", "VDEINTERLEAVE", 17, 1, 0, width="I16"))
    p.emit(enc_v("V_R", "VSHUFFLE", 18, 1, 2, width="I8"))
    p.emit(enc_vi("VSPLAT", 19, 0, -3, width="I8"))
    p.emit(enc_vi("VSLL_I", 20, 1, 2, width="I16"))
    p.li20(11, -12345 & 0xFFFFF)
    p.emit(enc_vbcast(21, 11, kind="GPR", width="I16"))
    p.emit(enc_vbcast(22, 1, kind="ELEM", width="I32", index=1))
    p.li20(12, 0x4000)
    for vd, off in ((3, 0), (11, 16), (18, 32)):
        p.emit(enc_vst(vd, 12, off))
    p.emit(enc_i("LD", 20, 12, 0)).emit(enc_i("LD", 21, 12, 8))
    p.emit(enc_i("LD", 22, 12, 16)).emit(enc_i("LD", 23, 12, 24))
    p.emit(enc_i("LD", 24, 12, 32)).emit(enc_i("LD", 25, 12, 40))
    p.emit(EBREAK)
    while len(p.words) % 4:
        p.emit(NOP)
    p.label("vals")
    a_bytes = [100, -5, 127, -128] * 4
    b_bytes = [50, 5, 1, -1] * 4
    data128(p, pack(a_bytes, 8))
    data128(p, pack(b_bytes, 8))
    progs.append(dict(
        name="vec_basic", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: pack([150, 0, 128, -129] * 2, 8),
                           21: pack([150, 0, 128, -129] * 2, 8),
                           22: pack([127, 0, 127, -128] * 2, 8),
                           24: pack([a_bytes[y & 15]
                                     for y in b_bytes[:8]], 8)}}))

    # 37. VDOT inference kernel: accumulate int8 dot products in a
    #     loop, requantise with VQMOVN, store.  The Stage 4b point.
    p = Prog()
    enable_fs_vs(p)
    p.li20_label(10, "vals")
    p.emit(enc_vld(1, 10, 0))                    # activations
    p.emit(enc_vld(2, 10, 16))                   # weights
    p.emit(enc_vi("VSPLAT", 3, 0, 0, width="I32"))
    p.li20(20, 0).emit(enc_i("ADDI", 21, 0, 8))
    p.label("loop")
    p.emit(enc_v("V_R", "VDOT", 3, 1, 2, width="I32"))
    p.emit(enc_i("ADDI", 20, 20, 1)).branch("BLT", 20, 21, "loop")
    p.emit(enc_v("V_R2", "VDOT_U8S8", 4, 1, 2, width="I32"))
    p.emit(enc_vld(5, 10, 32))                   # shift amounts
    p.emit(enc_v("V_R2", "VQMOVN", 6, 3, 5, width="I8"))
    p.li20(12, 0x4000)
    p.emit(enc_vst(3, 12, 0)).emit(enc_vst(6, 12, 16))
    p.emit(enc_i("LD", 22, 12, 0)).emit(enc_i("LD", 23, 12, 8))
    p.emit(enc_i("LWU", 24, 12, 16))
    p.emit(EBREAK)
    while len(p.words) % 4:
        p.emit(NOP)
    p.label("vals")
    data128(p, pack([1, 2, 3, 4] * 4, 8))
    data128(p, pack([10, -10, 10, -10] * 4, 8))
    data128(p, pack([1, 2, 3, 0], 32))
    progs.append(dict(
        name="vec_vdot", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  # per-lane dot -20, x8 iterations = -160
                  "regs": {20: 8,
                           22: pack([-160, -160], 32),
                           23: pack([-160, -160], 32),
                           # qmovn: (-160+1)>>1=-80 (floor -79.5),
                           # (-160+2)>>2=-40, (-160+4)>>3=-20, -128 sat
                           24: pack([-80, -40, -20, -128], 8)}}))

    # 38. FP SIMD: VFMA f32x4/f64x2 accumulate, VADD/VMIN/VMAX.F32,
    #     compare-to-mask, inexact flag accumulation.
    p = Prog()
    enable_fs_vs(p)
    p.li20_label(10, "vals")
    p.emit(enc_vld(1, 10, 0))
    p.emit(enc_vld(2, 10, 16))
    p.emit(enc_vld(3, 10, 32))
    p.emit(enc_v("V_R", "VFMA", 3, 1, 2, width="F32"))
    p.emit(enc_v("V_R", "VADD", 4, 1, 2, width="F32"))
    p.emit(enc_v("V_R", "VMIN", 5, 1, 2, width="F32"))
    p.emit(enc_v("V_R", "VMAX", 6, 1, 2, width="F32"))
    p.emit(enc_v("V_R", "VCMP_LT", 1, 1, 2, width="F32"))
    p.emit(enc_k("KMOV_X_K", 20, 1))
    p.emit(enc_vld(7, 10, 48))
    p.emit(enc_vld(8, 10, 64))
    p.emit(enc_vld(9, 10, 80))
    p.emit(enc_v("V_R", "VFMA", 9, 7, 8, width="F64"))
    p.li20(12, 0x4000)
    p.emit(enc_vst(3, 12, 0)).emit(enc_vst(9, 12, 16))
    p.emit(enc_i("LD", 21, 12, 0)).emit(enc_i("LD", 22, 12, 8))
    p.emit(enc_i("LD", 23, 12, 16)).emit(enc_i("LD", 24, 12, 24))
    p.emit(csrrs(25, "fcsr"))
    p.emit(EBREAK)
    while len(p.words) % 4:
        p.emit(NOP)
    p.label("vals")
    data128(p, pack([s2b(1.5), s2b(-2.0), s2b(0.5), s2b(4.0)], 32))
    data128(p, pack([s2b(2.0), s2b(2.0), s2b(-0.5), s2b(0.25)], 32))
    data128(p, pack([s2b(1.0)] * 4, 32))
    data128(p, pack([d2b(1.5), d2b(-3.0)], 64))
    data128(p, pack([d2b(2.0), d2b(0.5)], 64))
    data128(p, pack([d2b(0.25), d2b(1.0)], 64))
    progs.append(dict(
        name="vec_fp", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 0b0011,
                           21: pack([s2b(4.0), s2b(-3.0)], 32),
                           22: pack([s2b(0.75), s2b(2.0)], 32),
                           23: d2b(3.25), 24: d2b(-0.5), 25: 0}}))

    # 39. Masked execution + masked VLD/VST + mask logic; a mask=0
    #     VLD at the UART address must not fault.
    p = Prog()
    enable_fs_vs(p)
    p.li20_label(10, "vals")
    p.emit(enc_vld(1, 10, 0))
    p.emit(enc_vld(2, 10, 16))
    p.emit(enc_v("V_R", "VCMP_LT", 1, 1, 2, width="I8"))
    p.emit(enc_vi("VSPLAT", 3, 0, 7, width="I8"))
    p.emit(enc_v("V_R", "VADD", 3, 1, 1, width="I8", mask=1))
    p.emit(enc_k("KNOT", 2, 1))
    p.emit(enc_k("KAND", 3, 1, 2))
    p.emit(enc_k("KMOV_X_K", 20, 3))
    p.li20(11, 0x00FF).emit(enc_k("KMOV_K_X", 4, 11))
    p.emit(enc_vld(4, 10, 16, mask=4))
    p.li20(12, 0x4000)
    p.emit(enc_vst(3, 12, 0, mask=4))
    p.emit(enc_i("LD", 21, 12, 0)).emit(enc_i("LD", 22, 12, 8))
    p.li20(13, 0).emit(enc_k("KMOV_K_X", 5, 13))
    p.emit(enc_u("LUI", 14, 0x10000))
    p.emit(enc_vld(5, 14, 0, mask=5))            # UART, mask=0
    p.emit(enc_vst(5, 14, 0, mask=5))
    p.emit(csrrs(23, "sstatus"))
    p.emit(EBREAK)
    while len(p.words) % 4:
        p.emit(NOP)
    p.label("vals")
    data128(p, pack([1, 5, 3, 9] * 4, 8))
    data128(p, pack([2, 5, 4, 0] * 4, 8))
    progs.append(dict(
        name="vec_mask_ls", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 0,
                           # masked vst low 8 bytes of v3, rest zero
                           21: pack([2, 7, 6, 7, 2, 7, 6, 7], 8),
                           22: 0, 23: 0x1A0}}))   # FS+VS Dirty

    # 40. VS = 0 trap: vector instruction traps illegal, handler
    #     enables FS+VS and ERETs to retry it.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.emit(enc_vi("VSPLAT", 1, 0, 5, width="I8"))   # traps: VS = 0
    p.emit(enc_v("V_R", "VADD", 2, 1, 1, width="I8"))
    p.li20(12, 0x4000).emit(enc_vst(2, 12, 0))
    p.emit(enc_i("LD", 20, 12, 0))
    p.emit(csrrs(21, "sstatus"))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(22, "scause"))
    p.emit(enc_i("ADDI", 23, 23, 1))
    p.emit(enc_i("ADDI", 28, 0, 3)).branch("BEQ", 22, 28, "halt")
    p.li20(28, 160).emit(csrrw(0, "sstatus", 28))
    p.emit(ERET)
    p.label("halt")
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="vec_vs_trap", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: pack([10] * 8, 8), 21: 0x1A2,
                           22: 3, 23: 2}}))

    # 41. Vector in the OOO core: dependence/WAW/WAR chains,
    #     VST->VLD forwarding, scalar store partial overlap into a
    #     VLD, compare->masked-op mask rename chain, wrong-path
    #     VFMA NaN flags and VDOT accumulation must be invisible,
    #     VDOT accumulation loop.
    p = Prog()
    enable_fs_vs(p)
    p.li20_label(10, "vals")
    p.emit(enc_vld(1, 10, 0))
    p.emit(enc_vld(2, 10, 16))
    p.emit(enc_v("V_R", "VADD", 3, 1, 2, width="I8"))
    p.emit(enc_v("V_R", "VMUL", 3, 3, 1, width="I8"))   # WAW+RAW
    p.emit(enc_v("V_R", "VSUB", 4, 3, 2, width="I8"))
    p.emit(enc_v("V_R", "VADD", 1, 4, 4, width="I8"))   # WAR v1
    p.li20(11, 0x4000)
    p.emit(enc_vst(1, 11, 0))
    p.emit(enc_vld(5, 11, 0))                           # forwarding
    p.li20(13, -1 & 0xFFFFF)
    p.emit(enc_s("SD", 13, 11, 8))                      # partial overlap
    p.emit(enc_vld(6, 11, 0))
    p.emit(enc_v("V_R", "VCMP_LT", 1, 5, 2, width="I8"))
    p.emit(enc_vi("VSPLAT", 7, 0, 0, width="I8"))
    p.emit(enc_v("V_R", "VADD", 7, 5, 5, width="I8", mask=1))
    p.branch("BEQ", 0, 0, "skip")
    p.emit(enc_v("V_R", "VFMA", 8, 9, 9, width="F32"))  # wrong path
    p.emit(enc_v("V_R", "VDOT", 7, 5, 5, width="I32"))  # wrong path
    p.label("skip")
    p.emit(enc_vi("VSPLAT", 9, 0, 0, width="I32"))
    p.li20(20, 0).emit(enc_i("ADDI", 21, 0, 4))
    p.label("loop")
    p.emit(enc_v("V_R", "VDOT", 9, 2, 2, width="I32"))
    p.emit(enc_i("ADDI", 20, 20, 1)).branch("BLT", 20, 21, "loop")
    p.emit(enc_vst(6, 11, 16)).emit(enc_vst(9, 11, 32))
    p.emit(enc_i("LD", 22, 11, 16)).emit(enc_i("LD", 23, 11, 24))
    p.emit(enc_i("LD", 24, 11, 32))
    p.emit(csrrs(25, "fcsr"))                           # must be 0
    p.emit(EBREAK)
    while len(p.words) % 4:
        p.emit(NOP)
    p.label("vals")
    data128(p, pack([1, 2, 3, 4] * 4, 8))
    data128(p, pack([10, 20, 30, 40] * 4, 8))
    progs.append(dict(
        name="vec_ooo", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 4, 25: 0}}))

    # 42. Paging basic (Stage 5): 4 KiB alias load/store, UART mapped
    #     through a page, 1 GiB superpage alias, MXR load of an
    #     X-only page, CACHE clean by virtual address.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_poke64(p, 0x10000, 0x1122334455667788)
    emit_poke64(p, 0x13000, 0xA5A5A5A5)
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        1: pte_word(0x11000, PTE_V | PTE_R | PTE_A),
        2: pte_word(0x10000000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        3: pte_word(0x13000, PTE_V | PTE_X | PTE_A),
    }, root_extra={2: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X
                               | PTE_A | PTE_D)})
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 11, 10, 0))                      # alias load
    p.li20(12, 0x77).emit(enc_s("SD", 12, 10, 8))       # alias store
    p.li20(13, 0x10000).emit(enc_i("LD", 14, 13, 8))    # identity check
    emit_li(p, 10, ALIAS + 0x2000)                      # UART page
    p.li20(15, ord("P")).emit(enc_s("SB", 15, 10, 0))   # TX via VA
    p.emit(enc_i("LB", 16, 10, 8))                      # status via VA
    emit_li(p, 10, 0x80000000 + 0x10000)                # 1 GiB alias
    p.emit(enc_i("LD", 17, 10, 0))
    p.li20(18, 16).emit(csrrw(0, "sstatus", 18))        # MXR
    emit_li(p, 10, ALIAS + 0x3000)                      # X-only page
    p.emit(enc_i("LD", 19, 10, 0))                      # MXR load ok
    p.emit(csrrw(0, "sstatus", 0))
    emit_li(p, 10, ALIAS)
    p.emit(cache_op(0, 10))                             # CACHE clean VA
    p.emit(csrrw(0, "ptbr", 0)).emit(SFENCE_VMA)
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_basic", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "uart": "P",
                  "regs": {11: 0x1122334455667788, 14: 0x77, 16: 2,
                           17: 0x1122334455667788, 19: 0xA5A5A5A5,
                           20: 1, 21: 3}}))

    # 43. Paging faults: RO store, invalid PTE, A=0 (handler sets A
    #     and retries with no SFENCE -- no TLB install on fault),
    #     D=0 store, W-without-R, reserved bits, non-canonical load,
    #     fetch page fault redirected by the handler.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_poke64(p, 0x14000, 0xABCD)
    emit_pt_setup(p, {
        1: pte_word(0x11000, PTE_V | PTE_R | PTE_A),
        4: pte_word(0x14000, PTE_V | PTE_R | PTE_W | PTE_D),   # A=0
        5: pte_word(0x15000, PTE_V | PTE_R | PTE_W | PTE_A),   # D=0
        6: pte_word(0x16000, PTE_V | PTE_W | PTE_A | PTE_D),
        7: pte_word(0x17000, PTE_V | PTE_R | PTE_A) | (1 << 8),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS + 0x1000)
    p.li20(11, 1).emit(enc_s("SD", 11, 10, 0))          # RO: fault 15
    p.emit(enc_i("ADDI", 22, 22, 1))
    emit_li(p, 10, ALIAS + 0x9000)
    p.emit(enc_i("LD", 12, 10, 0))                      # invalid: 13
    p.emit(enc_i("ADDI", 22, 22, 10))
    emit_li(p, 10, ALIAS + 0x4000)
    p.emit(enc_i("LD", 13, 10, 0))                      # A=0: fix+retry
    emit_li(p, 10, ALIAS + 0x5000)
    p.emit(enc_s("SD", 11, 10, 0))                     # D=0: fault 15
    p.emit(enc_i("ADDI", 22, 22, 100))
    emit_li(p, 10, ALIAS + 0x6000)
    p.emit(enc_i("LD", 14, 10, 0))                      # W-no-R: 13
    emit_li(p, 10, ALIAS + 0x7000)
    p.emit(enc_i("LD", 15, 10, 0))                      # reserved: 13
    emit_li(p, 10, 0x0000800000000000)
    p.emit(enc_i("LD", 16, 10, 0))                      # non-canonical
    emit_li(p, 10, ALIAS + 0x9000)
    p.emit(enc_i("JALR", 0, 10, 0))                     # fetch fault 12
    p.label("resume").emit(enc_i("ADDI", 22, 22, 1000))
    p.emit(EBREAK)
    # Custom handler: A-bit fix for stval == ALIAS+0x4000, fetch
    # fault redirects to resume, everything else skips.
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "stval"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    emit_li(p, 25, ALIAS + 0x4000)
    p.branch("BNE", 24, 25, "not_a")
    emit_li(p, 25, PT_L0 + 4 * 8)
    p.emit(enc_i("LD", 26, 25, 0)).emit(enc_i("ORI", 26, 26, PTE_A))
    p.emit(enc_s("SD", 26, 25, 0)).emit(ERET)           # retry, no SFENCE
    p.label("not_a")
    p.li20(6, 12).branch("BNE", 21, 6, "skip")
    p.li20_label(6, "resume").emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("skip")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="paging_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {12: 0, 13: 0xABCD, 14: 0, 15: 0, 16: 0,
                           20: 9, 21: 3, 22: 1111}}))

    # 44. Paging U mode + SUM: S load of U page faults without SUM,
    #     works with it; U code runs from a U page, loads/stores U
    #     data, faults on S data, SFENCE.VMA illegal in U, ECALL
    #     returns to S.  PMP allows all physical memory.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_li(p, 28, (1 << 20) - 1)
    p.emit(csrrw(0, 0x3B0, 28))                         # pmpaddr0
    p.li20(28, 0x1F).emit(csrrw(0, 0x3A0, 28))          # NAPOT RWX
    emit_poke64(p, 0x11000, 0x5555)
    emit_pt_setup(p, {
        0: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X | PTE_U
                    | PTE_A | PTE_D),                   # code page as U
        1: pte_word(0x11000, PTE_V | PTE_R | PTE_W | PTE_U
                    | PTE_A | PTE_D),
        2: pte_word(0x12000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS + 0x1000)                      # U data
    p.emit(enc_i("LD", 11, 10, 0))                      # no SUM: fault
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.li20(18, 8).emit(csrrw(0, "sstatus", 18))         # SUM
    p.emit(enc_i("LD", 12, 10, 0))                      # SUM load ok
    p.emit(csrrw(0, "sstatus", 0))
    # Enter U at ALIAS + user_code offset.
    p.li20_label(3, "user_code")
    emit_li(p, 4, ALIAS)
    p.emit(enc_alu_r("ADD", 3, 3, 4)).emit(csrrw(0, "sepc", 3))
    p.emit(csrrs(2, "sstatus")).emit(enc_i("ORI", 2, 2, 4))   # SPP=1
    p.emit(csrrw(0, "sstatus", 2)).emit(ERET)
    p.label("user_code")
    p.emit(enc_i("ADDI", 22, 22, 10))
    emit_li(p, 10, ALIAS + 0x1000)
    p.emit(enc_i("LD", 13, 10, 0))                      # U load U page
    p.li20(14, 0x6666).emit(enc_s("SD", 14, 10, 8))     # U store
    emit_li(p, 10, ALIAS + 0x2000)
    p.emit(enc_i("LD", 15, 10, 0))                      # S page: fault
    p.emit(enc_i("ADDI", 22, 22, 100))
    p.emit(SFENCE_VMA)                                  # illegal in U
    p.emit(enc_i("ADDI", 22, 22, 1000))
    p.emit(ECALL)                                       # back to S
    p.label("finish")
    p.emit(enc_i("ADDI", 22, 22, 10000))
    emit_li(p, 10, 0x11000)
    p.emit(enc_i("LD", 16, 10, 8))                      # U store landed
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "stval"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.li20(6, 8).branch("BNE", 21, 6, "skip")           # ECALL from U
    p.emit(csrrs(6, "sstatus")).emit(enc_i("ANDI", 6, 6, -5))
    p.emit(csrrw(0, "sstatus", 6))                      # SPP=0: return S
    p.li20_label(6, "finish").emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("skip")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="paging_user_sum", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {11: 0, 12: 0x5555, 13: 0x5555, 15: 0,
                           16: 0x6666, 20: 5, 21: 3, 22: 11111}}))

    # 45. TLB staleness / SFENCE / ASID / G: a remapped page keeps
    #     the old translation until SFENCE.VMA; switching ASID
    #     re-walks; a global entry survives ASID switches.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_poke64(p, 0x10000, 0xAAAA)
    emit_poke64(p, 0x11000, 0xBBBB)
    emit_poke64(p, 0x12000, 0xCCCC)
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        1: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_G
                    | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 11, 10, 0))                      # AAAA, install
    emit_li(p, 10, ALIAS + 0x1000)
    p.emit(enc_i("LD", 12, 10, 0))                      # G page: AAAA
    # Remap both L0 entries to 0x11000 (identity store to PT).
    emit_poke64(p, PT_L0, pte_word(0x11000, PTE_V | PTE_R | PTE_W
                                   | PTE_A | PTE_D))
    emit_poke64(p, PT_L0 + 8, pte_word(0x11000, PTE_V | PTE_R | PTE_W
                                       | PTE_G | PTE_A | PTE_D))
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 13, 10, 0))                      # stale: AAAA
    p.emit(SFENCE_VMA)
    p.emit(enc_i("LD", 14, 10, 0))                      # fresh: BBBB
    emit_li(p, 10, ALIAS + 0x1000)
    p.emit(enc_i("LD", 15, 10, 0))                      # G fresh: BBBB
    # Remap to 0x12000, switch ASID without SFENCE: non-G re-walks
    # (CCCC), G entry stays stale (BBBB).
    emit_poke64(p, PT_L0, pte_word(0x12000, PTE_V | PTE_R | PTE_W
                                   | PTE_A | PTE_D))
    emit_poke64(p, PT_L0 + 8, pte_word(0x12000, PTE_V | PTE_R | PTE_W
                                       | PTE_G | PTE_A | PTE_D))
    emit_li(p, 28, (1 << 63) | (1 << 44) | (PT_ROOT >> 12))
    p.emit(csrrw(0, "ptbr", 28))                        # ASID 1, no flush
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 16, 10, 0))                      # re-walk: CCCC
    emit_li(p, 10, ALIAS + 0x1000)
    p.emit(enc_i("LD", 17, 10, 0))                      # G stale: BBBB
    p.emit(SFENCE_VMA)
    p.emit(enc_i("LD", 18, 10, 0))                      # G fresh: CCCC
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_tlb_asid", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {11: 0xAAAA, 12: 0xAAAA, 13: 0xAAAA,
                           14: 0xBBBB, 15: 0xBBBB, 16: 0xCCCC,
                           17: 0xBBBB, 18: 0xCCCC, 20: 1, 21: 3}}))

    # 46. Paging + PMP + CACHE + FP/vector: PMP denies the translated
    #     PA (access fault, not page fault); CACHE of an unmapped VA
    #     page-faults; FLD/FSD and VLD/VST through alias pages.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(28, 160).emit(csrrw(0, "sstatus", 28))       # FS+VS Initial
    emit_poke64(p, 0x12000, 0x3FF8000000000000)         # 1.5
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        2: pte_word(0x12000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    p.li20(28, 160).emit(csrrw(0, "sstatus", 28))       # FS+VS again
    emit_li(p, 10, ALIAS + 0x2000)
    p.emit(enc_i("FLD", 1, 10, 0))
    p.emit(enc_fp_r("FADD", 2, 1, 1, fmt="D"))
    p.emit(enc_s("FSD", 2, 10, 8))
    p.emit(enc_vld(3, 10, 0))
    p.emit(enc_vst(3, 10, 16))
    p.emit(enc_i("LD", 11, 10, 8))                      # 3.0 bits
    p.emit(enc_i("LD", 12, 10, 16))                     # VST copy low
    p.emit(cache_op(2, 10))                             # CACHE flush VA
    emit_li(p, 10, ALIAS + 0x9000)
    p.emit(cache_op(0, 10))                             # unmapped: 15
    p.emit(enc_i("ADDI", 22, 22, 1))
    # Locked PMP: 8 KiB at 0x10000, W|X, no R.
    emit_li(p, 28, (0x10000 >> 2) | 0x1FF)
    p.emit(csrrw(0, 0x3B0, 28))
    p.li20(28, 0x9E).emit(csrrw(0, 0x3A0, 28))
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 13, 10, 0))                      # PMP: cause 5
    p.emit(enc_i("ADDI", 22, 22, 10))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_pmp_cache_vec", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {11: 0x4008000000000000,
                           12: 0x3FF8000000000000, 13: 0,
                           20: 3, 21: 3, 22: 11}}))

    # 47. Fetch through an alias VA (ITLB install), branch in alias
    #     space, return to identity, non-canonical fetch fault.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_pt_setup(p, {
        0: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    p.li20_label(3, "alias_code")
    emit_li(p, 4, ALIAS)
    p.emit(enc_alu_r("ADD", 3, 3, 4))
    p.emit(enc_i("JALR", 0, 3, 0))
    p.label("resume")
    p.emit(enc_i("ADDI", 22, 22, 100))
    emit_li(p, 3, 0x0000800000000000)                   # non-canonical
    p.emit(enc_i("JALR", 0, 3, 0))                      # fetch fault
    p.label("resume2")
    p.emit(enc_i("ADDI", 22, 22, 1000))
    p.emit(EBREAK)
    p.label("alias_code")
    p.emit(enc_i("ADDI", 22, 22, 5))
    p.branch("BEQ", 0, 0, "alias_skip")
    p.emit(enc_i("ADDI", 22, 22, 50))                   # skipped
    p.label("alias_skip")
    p.emit(enc_i("ADDI", 22, 22, 7))
    p.li20_label(3, "resume")
    p.emit(enc_i("JALR", 0, 3, 0))
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "stval"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.li20_label(6, "resume2").emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="paging_fetch_alias", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 2, 21: 3, 22: 1112}}))

    # 48. Timer interrupt while executing alias-VA code: handler is
    #     identity-mapped, ERET returns to the alias sepc.  (No trace
    #     diff: interrupt timing differs model vs RTL by design.)
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_pt_setup(p, {
        0: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    p.emit(csrrs(2, "time")).emit(enc_i("ADDI", 2, 2, 120))
    p.emit(csrrw(0, 0x14D, 2))                         # stimecmp
    p.li20(2, 32).emit(csrrw(0, "sie", 2))              # ST enable
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))           # SIE
    p.li20_label(3, "alias_loop")
    emit_li(p, 4, ALIAS)
    p.emit(enc_alu_r("ADD", 3, 3, 4))
    p.emit(enc_i("JALR", 0, 3, 0))
    p.label("resume")
    p.emit(enc_i("ADDI", 22, 22, 1000))
    p.emit(EBREAK)
    p.label("alias_loop")
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "alias_loop")
    p.li20_label(3, "resume")
    p.emit(enc_i("JALR", 0, 3, 0))
    p.label("handler")
    p.emit(csrrs(21, "scause"))
    p.emit(enc_i("ADDI", 24, 24, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.li20(6, -1).emit(csrrw(0, 0x14D, 6))              # disarm
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="paging_interrupt", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 1, 21: 3, 24: 2}}))

    # 49. 2 MiB superpage + DTLB eviction: 20 alias pages loaded in
    #     turn (16-entry DTLB evicts), first page re-walked.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    for i in range(20):
        emit_poke64(p, 0x8000 + i * 0x1000, 0x1000 + i)
    # Superpage target clear of the alias pages' first words
    # (0x10000 would overwrite alias page 8's value).
    emit_poke64(p, 0x1F800, 0x2B2B)
    emit_pt_setup(p, {
        i: pte_word(0x8000 + i * 0x1000,
                    PTE_V | PTE_R | PTE_W | PTE_A | PTE_D)
        for i in range(20)
    }, l1_entries={1: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X
                               | PTE_A | PTE_D)})
    emit_enable_paging(p)
    for i in range(20):
        emit_li(p, 10, ALIAS + i * 0x1000)
        p.emit(enc_i("LD", 11, 10, 0))
        p.emit(enc_alu_r("ADD", 22, 22, 11))
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 12, 10, 0))                      # evicted: re-walk
    emit_li(p, 10, ALIAS + 0x200000 + 0x1F800)          # 2 MiB superpage
    p.emit(enc_i("LD", 13, 10, 0))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_superpage_evict", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {12: 0x1000, 13: 0x2B2B,
                           22: sum(0x1000 + i for i in range(20)),
                           20: 1, 21: 3}}))

    # 50. Walker PMP: locked PMP denies page-table reads; the alias
    #     load page-faults (cause 13) while identity fetch (ITLB
    #     already installed) and the handler keep working.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    p.emit(NOP).emit(NOP)                               # ITLB identity in
    emit_li(p, 28, (PT_ROOT >> 2) | 0x1FF)              # 8 KiB @ PT_ROOT
    p.emit(csrrw(0, 0x3B0, 28))
    p.li20(28, 0x9E).emit(csrrw(0, 0x3A0, 28))          # locked W|X
    emit_li(p, 10, ALIAS)
    p.emit(enc_i("LD", 11, 10, 0))                      # walk denied: 13
    p.emit(enc_i("ADDI", 22, 22, 7))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_walk_pmp", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {11: 0, 20: 2, 21: 3, 22: 7}}))

    # 51. CACHE invalidate by VA discards a dirty alias line (RTL
    #     only: the flat model cannot predict invalidate-of-dirty).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_poke64(p, 0x10000, 0x1111)
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.li20(11, 0x2222).emit(enc_s("SD", 11, 10, 0))     # dirty in D-cache
    p.emit(cache_op(1, 10))                             # invalidate VA
    p.li20(12, 0x10000).emit(enc_i("LD", 13, 12, 0))    # old RAM value
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="paging_cache_invalidate", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {13: 0x1111, 20: 1, 21: 3}}))

    # ---- Stage 6a SoC (DECISIONS #17): timer/GPIO/PLIC/boot ROM ----
    def lui_base(p, rd, base):
        return p.emit(enc_u("LUI", rd, base >> 12))

    # 52. GPIO out/oe/in loopback, set/clear, IRQ mask/status and the
    #     boot-ROM header; commit-trace-exact vs the golden model.
    p = Prog()
    lui_base(p, 10, BOOTROM_BASE)
    p.emit(enc_i("LD", 1, 10, 8))                       # magic (v2 +8)
    p.emit(enc_i("LD", 2, 10, 0x10))                    # version 2
    p.emit(enc_i("LD", 3, 10, 0x30))                    # soc base
    p.emit(enc_i("LD", 4, 10, 0x38))                    # harts wired 1
    lui_base(p, 10, GPIO_BASE)
    p.li20(5, 0x5A).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.li20(5, 0xFF).emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    p.emit(enc_i("LD", 6, 10, GPIO_IN - GPIO_BASE))     # 0x5A loopback
    p.li20(5, 0xF0).emit(enc_s("SD", 5, 10, GPIO_OUT_SET - GPIO_BASE))
    p.emit(enc_i("LD", 7, 10, GPIO_OUT - GPIO_BASE))    # 0xFA
    p.li20(5, 0x0F).emit(enc_s("SB", 5, 10, GPIO_OUT_CLEAR - GPIO_BASE))
    p.emit(enc_i("LD", 8, 10, GPIO_OUT - GPIO_BASE))    # 0xF0
    p.li20(5, 0x80).emit(enc_s("SD", 5, 10, GPIO_IRQ_MASK - GPIO_BASE))
    p.emit(enc_i("LD", 9, 10, GPIO_IRQ_STATUS - GPIO_BASE))  # 0x80
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_gpio_bootrom", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3, "gpio_out": 0xF0,
                  "gpio_oe": 0xFF, "dcache_hits": 0, "dcache_misses": 0,
                  "regs": {1: BOOTROM_MAGIC, 2: BOOTROM_VERSION,
                           3: 0x10000000, 4: 1,
                           6: 0x5A, 7: 0xFA, 8: 0xF0, 9: 0x80}}))

    # 53. GPIO external inputs (buttons, TB generic): pins read the
    #     external level until OE drives them from OUT.
    p = Prog()
    lui_base(p, 10, GPIO_BASE)
    p.emit(enc_i("LD", 1, 10, GPIO_IN - GPIO_BASE))     # 0xA5 external
    p.li20(5, 0x0F).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.li20(5, 0xF0).emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    p.emit(enc_i("LD", 2, 10, GPIO_IN - GPIO_BASE))     # ext low nibble
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_gpio_inputs", words=p.build(), input=b"",
        generics={"GPIO_IN": 0xA5}, trace_golden=True,
        expected={"halted": 1, "cause": 3, "gpio_out": 0x0F,
                  "gpio_oe": 0xF0, "regs": {1: 0xA5, 2: 0x05}}))

    # 54. Timer registers + msip pending bits + mtime monotonic.
    #     Exact mtime is timing-dependent (cycles vs instructions),
    #     so this one is expected-state only, no trace comparison.
    p = Prog()
    lui_base(p, 10, TIMER_BASE)
    p.emit(enc_i("LD", 1, 10, MTIME_FREQ - TIMER_BASE))
    p.emit(enc_i("LD", 2, 10, MTIMECMP[0] - TIMER_BASE))  # ~0 reset
    p.emit(enc_s("SD", 0, 10, MTIMECMP[0] - TIMER_BASE))  # expired
    p.emit(csrrs(3, "sip"))
    p.li20(5, -1).emit(enc_s("SD", 5, 10, MTIMECMP[0] - TIMER_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 10, MSIP[0] - TIMER_BASE))
    p.emit(csrrs(4, "sip"))
    p.emit(enc_s("SD", 0, 10, MSIP[0] - TIMER_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 10, MSIP[1] - TIMER_BASE))
    p.emit(csrrs(6, "sip"))                               # msip1 unwired
    p.emit(enc_i("LD", 7, 10, MTIME - TIMER_BASE))
    p.li20(8, 60)
    p.label("spin").emit(enc_i("ADDI", 8, 8, -1))
    p.branch("BNE", 8, 0, "spin")
    p.emit(enc_i("LD", 9, 10, MTIME - TIMER_BASE))
    p.emit(enc_alu_r("SUB", 11, 9, 7))
    p.emit(enc_i("SLTIU", 12, 0, 1))                      # placeholder
    p.emit(enc_alu_r("SLTU", 12, 0, 11))                  # advanced?
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_timer_msip", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {1: MTIME_FREQ_HZ, 2: MASK64,
                           3: 1 << 5, 4: 1 << 1, 6: 0, 12: 1}}))

    # 55. MMIO timer interrupt + WFI wake on mtimecmp.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, TIMER_BASE)
    p.emit(enc_i("LD", 1, 10, MTIME - TIMER_BASE))
    p.emit(enc_i("ADDI", 1, 1, 300))
    p.emit(enc_s("SD", 1, 10, MTIMECMP[0] - TIMER_BASE))
    p.li20(2, 32).emit(csrrw(0, "sie", 2))                # ST, SIE=0
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))       # wakes, retires
    p.emit(enc_i("ADDI", 22, 0, 42))
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))             # SIE: take irq
    p.label("loop").emit(enc_i("ADDI", 23, 23, 1))
    p.branch("BEQ", 20, 0, "loop")
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause"))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    lui_base(p, 10, TIMER_BASE)
    p.li20(6, -1).emit(enc_s("SD", 6, 10, MTIMECMP[0] - TIMER_BASE))
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="soc_timer_interrupt_wfi", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 1, 21: 3, 22: 42}}))

    # 56. PLIC claim/complete: UART (src1, input byte) + GPIO (src2),
    #     priorities, threshold, gateway, wrong-context complete.
    #     Deterministic: commit-trace-exact vs the golden model.
    p = Prog()
    lui_base(p, 10, GPIO_BASE)
    p.li20(5, 0xFF).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    p.li20(5, 0x80).emit(enc_s("SD", 5, 10, GPIO_IRQ_MASK - GPIO_BASE))
    lui_base(p, 11, PLIC_BASE)
    p.emit(enc_i("LD", 1, 11, PLIC_PENDING - PLIC_BASE))  # 0b110
    p.li20(5, 3).emit(enc_s("SD", 5, 11, PLIC_PRIORITY[1] - PLIC_BASE))
    p.li20(5, 5).emit(enc_s("SD", 5, 11, PLIC_PRIORITY[2] - PLIC_BASE))
    p.emit(enc_i("LD", 2, 11, PLIC_CLAIM[0] - PLIC_BASE))  # enables off: 0
    p.li20(5, 0b110).emit(enc_s("SD", 5, 11, PLIC_ENABLE[0] - PLIC_BASE))
    p.emit(enc_i("LD", 3, 11, PLIC_CLAIM[0] - PLIC_BASE))  # GPIO first: 2
    p.emit(enc_i("LD", 4, 11, PLIC_PENDING - PLIC_BASE))   # UART only
    p.emit(enc_i("LD", 6, 11, PLIC_CLAIM[0] - PLIC_BASE))  # then UART: 1
    p.emit(enc_i("LD", 7, 11, PLIC_PENDING - PLIC_BASE))   # gateway: 0
    p.li20(5, 2).emit(enc_s("SD", 5, 11, PLIC_CLAIM[1] - PLIC_BASE))
    p.emit(enc_i("LD", 8, 11, PLIC_PENDING - PLIC_BASE))   # wrong ctx: 0
    p.li20(5, 2).emit(enc_s("SD", 5, 11, PLIC_CLAIM[0] - PLIC_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 11, PLIC_CLAIM[0] - PLIC_BASE))
    p.emit(enc_i("LD", 9, 11, PLIC_PENDING - PLIC_BASE))   # re-pend: 0b110
    p.li20(5, 5).emit(enc_s("SD", 5, 11, PLIC_THRESHOLD[0] - PLIC_BASE))
    p.emit(enc_i("LD", 12, 11, PLIC_CLAIM[0] - PLIC_BASE))  # threshold: 0
    p.emit(enc_s("SD", 0, 11, PLIC_THRESHOLD[0] - PLIC_BASE))
    p.emit(enc_i("LD", 13, 11, PLIC_CLAIM[0] - PLIC_BASE))  # 2 again
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_plic_claim", words=p.build(), input=b"Q",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 0b110, 2: 0, 3: 2, 4: 0b010, 6: 1, 7: 0,
                           8: 0, 9: 0b110, 12: 0, 13: 2}}))

    # 57. PLIC external interrupt into a claim/complete handler, then
    #     an msip self-interrupt (software IRQ via the SoC).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, GPIO_BASE)
    p.li20(5, 0xFF).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    p.li20(5, 0x80).emit(enc_s("SD", 5, 10, GPIO_IRQ_MASK - GPIO_BASE))
    lui_base(p, 11, PLIC_BASE)
    p.li20(5, 4).emit(enc_s("SD", 5, 11, PLIC_PRIORITY[2] - PLIC_BASE))
    p.li20(5, 0b100).emit(enc_s("SD", 5, 11, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(2, (1 << 9) | (1 << 1)).emit(csrrw(0, "sie", 2))  # SE+SS
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))                # SIE
    p.label("loop").emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "loop")
    lui_base(p, 10, TIMER_BASE)                              # msip self-irq
    p.li20(5, 1).emit(enc_s("SD", 5, 10, MSIP[0] - TIMER_BASE))
    p.label("loop2").emit(enc_i("ADDI", 23, 23, 1))
    p.li20(6, 2).branch("BNE", 20, 6, "loop2")
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause"))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.emit(enc_i("SRLI", 6, 21, 63)).branch("BEQ", 6, 0, "halt")
    p.emit(enc_i("ANDI", 6, 21, 15))
    p.li20(7, 9).branch("BEQ", 6, 7, "ext")
    lui_base(p, 10, TIMER_BASE)                              # software irq
    p.emit(enc_s("SD", 0, 10, MSIP[0] - TIMER_BASE))
    p.emit(enc_i("ADDI", 20, 0, 2)).emit(ERET)
    p.label("ext")
    lui_base(p, 11, PLIC_BASE)
    p.emit(enc_i("LD", 24, 11, PLIC_CLAIM[0] - PLIC_BASE))   # claim: 2
    lui_base(p, 10, GPIO_BASE)
    p.emit(enc_s("SD", 0, 10, GPIO_IRQ_MASK - GPIO_BASE))    # silence
    p.emit(enc_s("SD", 24, 11, PLIC_CLAIM[0] - PLIC_BASE))   # complete
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="soc_plic_msip_interrupt", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 2, 21: 3, 24: 2}}))

    # 58. MMIO access faults are precise: RO store, WO load, undefined
    #     offsets, UART status store, boot-ROM store, vector MMIO.
    #     Handler counts and skips; trace-exact with dispatch.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 160).emit(csrrw(0, "sstatus", 2))              # FS+VS
    lui_base(p, 10, GPIO_BASE)
    p.emit(enc_s("SD", 5, 10, GPIO_IN - GPIO_BASE))          # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 10, GPIO_OUT_SET - GPIO_BASE))     # WO: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    lui_base(p, 11, PLIC_BASE)
    p.emit(enc_s("SD", 5, 11, PLIC_PENDING - PLIC_BASE))     # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 4))
    lui_base(p, 12, TIMER_BASE)
    p.emit(enc_i("LD", 3, 12, 0x60))                         # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 8))
    lui_base(p, 13, BOOTROM_BASE)
    p.emit(enc_s("SD", 5, 13, 0))                            # ROM: 7
    p.emit(enc_i("ADDI", 22, 22, 16))
    p.emit(enc_u("LUI", 14, 0x10000))
    p.emit(enc_s("SB", 5, 14, 8))                            # UART stat: 7
    p.emit(enc_i("ADDI", 22, 22, 32))
    p.emit(enc_vld(1, 10, 0))                                # vector: 5
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_mmio_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {3: 0, 20: 8, 21: 3, 22: 63}}))

    # 59. Wrong-path / younger-than-trap MMIO is invisible: a trapping
    #     load with a younger GPIO store and PLIC claim behind it in
    #     the ROB; neither side effect happens, the later claim works.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, GPIO_BASE)
    p.li20(5, 0xFF).emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    p.li20(5, 0x80).emit(enc_s("SD", 5, 10, GPIO_IRQ_MASK - GPIO_BASE))
    p.li20(5, 0x80).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    lui_base(p, 11, PLIC_BASE)
    p.li20(5, 4).emit(enc_s("SD", 5, 11, PLIC_PRIORITY[2] - PLIC_BASE))
    p.li20(5, 0b100).emit(enc_s("SD", 5, 11, PLIC_ENABLE[0] - PLIC_BASE))
    lui_base(p, 12, TIMER_BASE)
    p.emit(enc_i("LD", 3, 12, 0x60))                         # traps: 5
    p.li20(5, 0x00).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.emit(enc_i("LD", 23, 11, PLIC_CLAIM[0] - PLIC_BASE))   # younger
    p.emit(enc_i("LD", 24, 10, GPIO_OUT - GPIO_BASE))        # still 0x80
    p.emit(enc_i("LD", 25, 11, PLIC_CLAIM[0] - PLIC_BASE))   # claim: 2
    p.emit(EBREAK)
    # Handler skips the trapping load AND the three younger MMIO
    # instructions behind it, so any side effect they had would be
    # wrong-path only.
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 16))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="soc_wrong_path_mmio", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "gpio_out": 0x80,
                  "regs": {20: 2, 21: 3, 23: 0, 24: 0x80, 25: 2}}))

    # 60. SoC MMIO through paging: GPIO page mapped at the alias VA,
    #     store/load through translation (PMP on the physical addr).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, GPIO_BASE)
    p.li20(5, 0xFF).emit(enc_s("SD", 5, 10, GPIO_OE - GPIO_BASE))
    emit_pt_setup(p, {
        0: pte_word(GPIO_BASE, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.li20(5, 0x3C).emit(enc_s("SD", 5, 10, GPIO_OUT - GPIO_BASE))
    p.emit(enc_i("LD", 12, 10, GPIO_IN - GPIO_BASE))         # 0x3C
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_paging_mmio", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "gpio_out": 0x3C,
                  "regs": {12: 0x3C, 20: 1, 21: 3}}))

    # ---- Stage 6b SD-over-SPI (DECISIONS #19) ----
    def sd_cmd(p, cmd, base=10, scratch=5):
        p.li20(scratch, cmd)
        return p.emit(enc_s("SD", scratch, base, SD_CONTROL - SD_BASE))

    def pattern_word(lba, off):
        return int.from_bytes(
            bytes(sd_pattern_byte(lba, off + i) for i in range(8)),
            "little")

    # 61. INIT + CMD17 read of pattern block 3 into the buffer
    #     window; WFI settle after each command, trace-exact.
    p = Prog()
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    p.emit(enc_i("LD", 1, 10, SD_STATUS - SD_BASE))      # reset
    p.emit(enc_i("LD", 2, 10, SD_CAPACITY - SD_BASE))    # 0 pre-init
    sd_cmd(p, 1)                                         # INIT
    emit_sd_settle(p)
    p.emit(enc_i("LD", 3, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 4, 10, SD_CAPACITY - SD_BASE))    # 1024
    p.li20(5, 3).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)                                         # READ
    emit_sd_settle(p)
    p.emit(enc_i("LD", 6, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 7, 10, SD_BUFFER - SD_BASE))
    p.emit(enc_i("LD", 8, 10, SD_BUFFER - SD_BASE + 8))
    p.emit(enc_i("LBU", 9, 10, SD_BUFFER - SD_BASE + 511))
    lui_base(p, 11, PLIC_BASE)
    p.emit(enc_i("LD", 12, 11, PLIC_PENDING - PLIC_BASE))  # irq off: 0
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_init_read", words=p.build(), input=b"",
        trace_golden=True, max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 1,
                  "sd_writes": 0,
                  "regs": {1: 0x00FF0000, 2: 0, 3: 0x0100001A,
                           4: 1024, 6: 0x0200001A,
                           7: pattern_word(3, 0),
                           8: pattern_word(3, 8),
                           9: sd_pattern_byte(3, 511), 12: 0}}))

    # 62. CMD24 write buffer to block 5, clear, CMD17 read back;
    #     neighbouring block 4 keeps its pattern.
    p = Prog()
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    sd_cmd(p, 1)
    emit_sd_settle(p)
    emit_li(p, 5, 0x1122334455667788)
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE))
    emit_li(p, 5, 0xA5A5A5A5A5A5A5A5)
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE + 504))
    p.li20(5, 5).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 3)                                         # WRITE
    emit_sd_settle(p)
    p.emit(enc_i("LD", 6, 10, SD_STATUS - SD_BASE))
    p.emit(enc_s("SD", 0, 10, SD_BUFFER - SD_BASE))
    p.emit(enc_s("SD", 0, 10, SD_BUFFER - SD_BASE + 504))
    sd_cmd(p, 2)                                         # READ back
    emit_sd_settle(p)
    p.emit(enc_i("LD", 7, 10, SD_BUFFER - SD_BASE))
    p.emit(enc_i("LD", 8, 10, SD_BUFFER - SD_BASE + 504))
    p.li20(5, 4).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)
    emit_sd_settle(p)
    p.emit(enc_i("LBU", 9, 10, SD_BUFFER - SD_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_write_readback", words=p.build(), input=b"",
        trace_golden=True, max_cycles=300000,
        expected={"halted": 1, "cause": 3, "sd_reads": 2,
                  "sd_writes": 1,
                  "regs": {6: 0x0300001A, 7: 0x1122334455667788,
                           8: 0xA5A5A5A5A5A5A5A5,
                           9: sd_pattern_byte(4, 0)}}))

    # 63. Error paths: READ before INIT, bad LBA read/write (R1
    #     address error, buffer untouched), bad command, NOP,
    #     STATUS write-1-to-clear.  Trace-exact.
    p = Prog()
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    emit_li(p, 5, 0xDEADBEEF)
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE))
    sd_cmd(p, 2)                                         # not init
    emit_sd_settle(p)
    p.emit(enc_i("LD", 1, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 2, 10, SD_BUFFER - SD_BASE))
    sd_cmd(p, 1)                                         # INIT
    emit_sd_settle(p)
    p.li20(5, 1024).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)                                         # bad LBA
    emit_sd_settle(p)
    p.emit(enc_i("LD", 3, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 4, 10, SD_BUFFER - SD_BASE))
    p.li20(5, 9999).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 3)                                         # bad write
    emit_sd_settle(p)
    p.emit(enc_i("LD", 6, 10, SD_STATUS - SD_BASE))
    sd_cmd(p, 7)                                         # bad command
    emit_sd_settle(p)
    p.emit(enc_i("LD", 7, 10, SD_STATUS - SD_BASE))
    sd_cmd(p, 0)                                         # NOP
    p.emit(enc_i("LD", 8, 10, SD_STATUS - SD_BASE))
    p.li20(5, 0b110).emit(enc_s("SD", 5, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 9, 10, SD_STATUS - SD_BASE))      # W1C done+err
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_errors", words=p.build(), input=b"",
        trace_golden=True, max_cycles=300000,
        expected={"halted": 1, "cause": 3, "sd_reads": 0,
                  "sd_writes": 0,
                  "regs": {1: 0x02FF0206, 2: 0xDEADBEEF,
                           3: 0x0220031E, 4: 0xDEADBEEF,
                           6: 0x0320031E, 7: 0x07FF041E,
                           8: 0x07FF041E, 9: 0x07FF0018}}))

    # 64. Empty slot (SD_PRESENT=0): INIT times out on CMD0,
    #     READ then reports NOT_INIT.  Trace-exact vs sd_present.
    p = Prog()
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    sd_cmd(p, 1)
    emit_sd_settle(p)
    p.emit(enc_i("LD", 1, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 2, 10, SD_CAPACITY - SD_BASE))
    sd_cmd(p, 2)
    emit_sd_settle(p)
    p.emit(enc_i("LD", 3, 10, SD_STATUS - SD_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_no_card", words=p.build(), input=b"",
        generics={"SD_PRESENT": 0}, trace_golden=True,
        max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 0,
                  "sd_writes": 0,
                  "regs": {1: 0x01FF0106, 2: 0, 3: 0x02FF0206}}))

    # 65. PLIC source 3: SD DONE raises the external interrupt;
    #     handler claims 3, clears DONE (W1C), completes, returns.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, SD_BASE)
    lui_base(p, 11, PLIC_BASE)
    lui_base(p, 30, TIMER_BASE)
    sd_cmd(p, 1)                                         # INIT
    emit_sd_settle(p)
    p.li20(5, 0b010).emit(enc_s("SD", 5, 10, SD_STATUS - SD_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 10, SD_IRQ_ENABLE - SD_BASE))
    p.li20(5, 4).emit(enc_s("SD", 5, 11, PLIC_PRIORITY[3] - PLIC_BASE))
    p.li20(5, 1 << 3).emit(enc_s("SD", 5, 11, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(2, 1 << 9).emit(csrrw(0, "sie", 2))           # SE
    p.li20(2, 1).emit(csrrw(0, "sstatus", 2))            # SIE
    p.li20(5, 1).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)                                         # READ
    p.label("loop").emit(enc_i("ADDI", 22, 22, 1))
    p.branch("BEQ", 20, 0, "loop")
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause"))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.emit(enc_i("LD", 24, 11, PLIC_CLAIM[0] - PLIC_BASE))  # claim 3
    p.emit(enc_i("LD", 25, 10, SD_STATUS - SD_BASE))
    p.li20(5, 0b010).emit(enc_s("SD", 5, 10, SD_STATUS - SD_BASE))
    p.emit(enc_s("SD", 24, 11, PLIC_CLAIM[0] - PLIC_BASE))  # complete
    p.emit(enc_i("ADDI", 20, 0, 1)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="soc_sd_irq_plic", words=p.build(), input=b"",
        max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 1,
                  "sd_writes": 0,
                  "regs": {20: 1, 21: 3, 24: 3, 25: 0x0200001A}}))

    # 66. Polling + BUSY: at clk_div=2 a READ is observably busy;
    #     CONTROL/LBA writes while busy are ignored, the original
    #     transfer completes.  Expected-state only (poll counts
    #     are timing-dependent).
    p = Prog()
    lui_base(p, 10, SD_BASE)
    sd_cmd(p, 1)                                         # INIT
    p.label("poll_init")
    p.emit(enc_i("LD", 1, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("ANDI", 2, 1, 1))
    p.branch("BNE", 2, 0, "poll_init")
    p.li20(5, 2).emit(enc_s("SD", 5, 10, SD_CLK_DIV - SD_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)                                         # READ lba 1
    p.emit(enc_i("LD", 1, 10, SD_STATUS - SD_BASE))      # BUSY
    sd_cmd(p, 3)                                         # ignored
    p.li20(5, 9).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))  # ignored
    p.label("poll_read")
    p.emit(enc_i("LD", 2, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("ANDI", 3, 2, 1))
    p.branch("BNE", 3, 0, "poll_read")
    p.emit(enc_i("LD", 3, 10, SD_LBA - SD_BASE))         # still 1
    p.emit(enc_i("LBU", 4, 10, SD_BUFFER - SD_BASE))
    p.emit(enc_i("LD", 6, 10, SD_CLK_DIV - SD_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_poll_busy", words=p.build(), input=b"",
        max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 1,
                  "sd_writes": 0,
                  "regs": {1: 0x02FF0019, 2: 0x0200001A, 3: 1,
                           4: sd_pattern_byte(1, 0), 6: 2}}))

    # 67. Wrong-path SD MMIO is invisible: trapping load with a
    #     younger INIT command, buffer store and status load
    #     behind it; none act, a later INIT works.  Trace-exact.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    emit_li(p, 5, 0xDEADBEEF)
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE))
    p.li20(5, 1)
    p.emit(enc_i("LD", 3, 30, 0x60))                     # traps: 5
    p.emit(enc_s("SD", 5, 10, SD_CONTROL - SD_BASE))     # younger
    p.emit(enc_s("SD", 0, 10, SD_BUFFER - SD_BASE))      # younger
    p.emit(enc_i("LD", 23, 10, SD_STATUS - SD_BASE))     # younger
    p.emit(enc_i("LD", 24, 10, SD_STATUS - SD_BASE))     # still reset
    p.emit(enc_i("LD", 25, 10, SD_BUFFER - SD_BASE))     # untouched
    sd_cmd(p, 1)                                         # legit INIT
    emit_sd_settle(p)
    p.emit(enc_i("LD", 26, 10, SD_STATUS - SD_BASE))
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 16))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="soc_sd_wrong_path", words=p.build(), input=b"",
        trace_dispatch=True, max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 0,
                  "sd_writes": 0,
                  "regs": {20: 2, 21: 3, 23: 0, 24: 0x00FF0000,
                           25: 0xDEADBEEF, 26: 0x0100001A}}))

    # 68. SD page through paging: INIT identity, then LBA/READ/
    #     buffer through the alias VA (PMP on the physical addr).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, SD_BASE)
    lui_base(p, 30, TIMER_BASE)
    sd_cmd(p, 1)                                         # INIT
    emit_sd_settle(p)
    emit_pt_setup(p, {
        0: pte_word(SD_BASE, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
    })
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.li20(5, 2).emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    sd_cmd(p, 2)                                         # READ lba 2
    emit_sd_settle(p)
    p.emit(enc_i("LD", 12, 10, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 13, 10, SD_BUFFER - SD_BASE))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_sd_paging_mmio", words=p.build(), input=b"",
        trace_dispatch=True, max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 1,
                  "regs": {12: 0x0200001A, 13: pattern_word(2, 0),
                           20: 1, 21: 3}}))

    # 69. SD MMIO faults are precise: CONTROL load (WO), CAPACITY
    #     store (RO), undefined offset, past-buffer store, vector
    #     buffer access, misaligned buffer load.  Trace-exact.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 160).emit(csrrw(0, "sstatus", 2))           # FS+VS
    lui_base(p, 10, SD_BASE)
    p.emit(enc_i("LD", 3, 10, SD_CONTROL - SD_BASE))     # WO: 5
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_s("SD", 5, 10, SD_CAPACITY - SD_BASE))    # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_i("LD", 3, 10, 0x30))                     # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE + 512))  # past: 7
    p.emit(enc_i("ADDI", 22, 22, 8))
    p.emit(enc_vld(1, 10, SD_BUFFER - SD_BASE))          # vector: 5
    p.emit(enc_i("ADDI", 22, 22, 16))
    p.emit(enc_i("LW", 3, 10, SD_BUFFER - SD_BASE + 2))  # misalign: 4
    p.emit(enc_i("ADDI", 22, 22, 32))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_sd_mmio_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "sd_reads": 0,
                  "sd_writes": 0,
                  "regs": {3: 0, 20: 7, 21: 3, 22: 63}}))

    # 70. Buffer window widths/sign extension and register merges,
    #     no command issued.  Trace-exact.
    p = Prog()
    lui_base(p, 10, SD_BASE)
    emit_li(p, 5, 0x1122334455667788)
    p.emit(enc_s("SD", 5, 10, SD_BUFFER - SD_BASE))
    p.li20(5, 0x5A)
    p.emit(enc_s("SB", 5, 10, SD_BUFFER - SD_BASE + 8))
    emit_li(p, 5, 0xBEEF)
    p.emit(enc_s("SH", 5, 10, SD_BUFFER - SD_BASE + 10))
    emit_li(p, 5, 0xDEADBEEF)
    p.emit(enc_s("SW", 5, 10, SD_BUFFER - SD_BASE + 12))
    p.emit(enc_i("LD", 1, 10, SD_BUFFER - SD_BASE))
    p.emit(enc_i("LD", 2, 10, SD_BUFFER - SD_BASE + 8))
    p.li20(5, 0xA5)
    p.emit(enc_s("SB", 5, 10, SD_BUFFER - SD_BASE + 511))
    p.emit(enc_i("LB", 4, 10, SD_BUFFER - SD_BASE + 511))
    p.emit(enc_i("LH", 15, 10, SD_BUFFER - SD_BASE + 10))
    p.emit(enc_i("LHU", 6, 10, SD_BUFFER - SD_BASE + 10))
    emit_li(p, 5, 0x12345678)
    p.emit(enc_s("SD", 5, 10, SD_LBA - SD_BASE))
    p.li20(5, 5)
    p.emit(enc_s("SB", 5, 10, SD_LBA - SD_BASE))
    p.emit(enc_i("LD", 7, 10, SD_LBA - SD_BASE))
    p.li20(5, 3).emit(enc_s("SD", 5, 10, SD_IRQ_ENABLE - SD_BASE))
    p.emit(enc_i("LD", 8, 10, SD_IRQ_ENABLE - SD_BASE))
    p.li20(5, 7).emit(enc_s("SD", 5, 10, SD_CLK_DIV - SD_BASE))
    p.emit(enc_i("LD", 9, 10, SD_CLK_DIV - SD_BASE))
    p.emit(enc_s("SD", 0, 10, SD_CLK_DIV - SD_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_sd_buffer_widths", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3, "sd_reads": 0,
                  "sd_writes": 0,
                  "regs": {1: 0x1122334455667788,
                           2: 0xDEADBEEFBEEF005A,
                           4: 0xFFFFFFFFFFFFFFA5,
                           15: 0xFFFFFFFFFFFFBEEF, 6: 0xBEEF,
                           7: 0x12345605, 8: 1, 9: 7}}))

    # 71. PS/2 keyboard+mouse (6c): scancodes/mouse packet pop in
    #     order, count/status, empty read, TX capture.  Fixed NOP
    #     delay lets TB injection (1 byte/cycle) settle; trace-exact.
    p = Prog()
    lui_base(p, 10, PS2_BASE)
    for _ in range(40):
        p.emit(NOP)
    p.emit(enc_i("LD", 1, 10, 0x10))                     # kbd count 3
    p.emit(enc_i("LD", 2, 10, 0x08))                     # status 3
    p.emit(enc_i("LBU", 3, 10, 0))
    p.emit(enc_i("LBU", 4, 10, 0))
    p.emit(enc_i("LBU", 5, 10, 0))
    p.emit(enc_i("LBU", 6, 10, 0))                       # empty 0
    p.emit(enc_i("LD", 7, 10, 0x110))                    # mouse count
    p.emit(enc_i("LBU", 8, 10, 0x100))
    p.emit(enc_i("LBU", 9, 10, 0x100))
    p.emit(enc_i("LBU", 11, 10, 0x100))
    p.li20(12, 0xED).emit(enc_s("SB", 12, 10, 0))        # kbd LED cmd
    p.li20(12, 0xF4).emit(enc_s("SB", 12, 10, 0x100))    # mouse enable
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_ps2_kbd_mouse", words=p.build(), input=b"",
        ps2_kbd=bytes([0x1C, 0xF0, 0x1C]),
        ps2_mouse=bytes([0x08, 0x05, 0xFB]), trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "ps2_kbd_tx_hex": "ed", "ps2_mouse_tx_hex": "f4",
                  "regs": {1: 3, 2: 3, 3: 0x1C, 4: 0xF0, 5: 0x1C,
                           6: 0, 7: 3, 8: 0x08, 9: 0x05, 11: 0xFB}}))

    # 72. PS/2 overflow + control: 20 bytes into 16 FIFO, sticky
    #     overflow W1C, reset FIFO, disable drops.  Trace-exact
    #     (injection settled during NOP delay; disable/reset after).
    p = Prog()
    lui_base(p, 10, PS2_BASE)
    for _ in range(60):
        p.emit(NOP)
    p.emit(enc_i("LD", 1, 10, 0x10))                     # 16
    p.emit(enc_i("LD", 2, 10, 0x08))                     # 1|2|4=7
    p.emit(enc_i("LBU", 3, 10, 0))                       # head 0
    p.li20(12, 4).emit(enc_s("SD", 12, 10, 0x08))        # W1C ovf
    p.emit(enc_i("LD", 4, 10, 0x08))                     # 3
    p.li20(12, 3).emit(enc_s("SD", 12, 10, 0x20))        # reset fifo
    p.emit(enc_i("LD", 5, 10, 0x10))                     # 0
    p.emit(enc_i("LD", 6, 10, 0x20))                     # enable 1
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_ps2_overflow", words=p.build(), input=b"",
        ps2_kbd=bytes(range(20)), trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 16, 2: 7, 3: 0, 4: 3, 5: 0, 6: 1}}))

    # 73. PLIC sources 4/5: kbd+mouse RX-ready pend, claim highest
    #     priority first, drain + complete silences.  Trace-exact.
    p = Prog()
    lui_base(p, 10, PS2_BASE)
    lui_base(p, 11, PLIC_BASE)
    for _ in range(40):
        p.emit(NOP)
    p.li20(12, 1).emit(enc_s("SD", 12, 10, 0x18))        # kbd irq en
    p.li20(12, 1).emit(enc_s("SD", 12, 10, 0x118))       # mouse irq en
    p.emit(enc_i("LD", 1, 11, PLIC_PENDING - PLIC_BASE))  # bits 4|5
    p.li20(12, 3).emit(enc_s("SD", 12, 11,
                             PLIC_PRIORITY[4] - PLIC_BASE))
    p.li20(12, 5).emit(enc_s("SD", 12, 11,
                             PLIC_PRIORITY[5] - PLIC_BASE))
    p.li20(12, (1 << 4) | (1 << 5)).emit(
        enc_s("SD", 12, 11, PLIC_ENABLE[0] - PLIC_BASE))
    p.emit(enc_i("LD", 2, 11, PLIC_CLAIM[0] - PLIC_BASE))  # 5 first
    p.emit(enc_i("LBU", 3, 10, 0x100))                   # drain mouse
    p.emit(enc_s("SD", 2, 11, PLIC_CLAIM[0] - PLIC_BASE))
    p.emit(enc_i("LD", 4, 11, PLIC_CLAIM[0] - PLIC_BASE))  # then 4
    p.emit(enc_i("LBU", 5, 10, 0))                       # drain kbd
    p.emit(enc_s("SD", 4, 11, PLIC_CLAIM[0] - PLIC_BASE))
    p.emit(enc_i("LD", 6, 11, PLIC_PENDING - PLIC_BASE))  # 0
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_ps2_irq_plic", words=p.build(), input=b"",
        ps2_kbd=bytes([0x1C]), ps2_mouse=bytes([0x08]),
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: (1 << 4) | (1 << 5), 2: 5, 3: 0x08,
                           4: 4, 5: 0x1C, 6: 0}}))

    # 74. PS/2 MMIO faults precise: count store RO, undefined
    #     offset, vector data access.  Trace-exact dispatch.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 160).emit(csrrw(0, "sstatus", 2))
    lui_base(p, 10, PS2_BASE)
    p.emit(enc_s("SD", 5, 10, 0x10))                     # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 10, 0x28))                     # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_vld(1, 10, 0))                            # vector: 5
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_ps2_mmio_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 4, 21: 3, 22: 7}}))

    # 75. Atomics basic: LR/SC .W/.D + aq/rl, AMOADD/AMOSWAP,
    #     trace-exact vs golden (DECISIONS #21).
    p = Prog()
    p.li20(10, 0x8000).li20(11, 41).emit(enc_s("SD", 11, 10, 0))
    p.emit(enc_atomic("LR", 12, 10, aq=True))
    p.emit(enc_i("ADDI", 12, 12, 1))
    p.emit(enc_atomic("SC", 13, 10, 12, rl=True))
    p.emit(enc_i("LD", 14, 10, 0))
    p.li20(15, 100)
    p.emit(enc_amo("ADD", 16, 10, 15))
    p.emit(enc_i("LD", 17, 10, 0))
    p.emit(enc_amo("SWAP", 18, 10, 15, size="W"))
    p.emit(enc_i("LW", 19, 10, 0))
    p.emit(enc_atomic("LR", 20, 10, size="W"))
    p.li20(21, 7)
    p.emit(enc_atomic("SC", 22, 10, 21, size="W"))
    p.emit(enc_i("LD", 23, 10, 0))                       # 7
    # Register aliasing: rd = rs2 (SC), rd = rs1 (LR), rd = rs2
    # (AMO) all read the old operand values.
    p.emit(enc_atomic("LR", 20, 10))
    p.emit(enc_atomic("SC", 21, 10, 21))                 # stores 7, rd 0
    p.li20(24, 0x8000)
    p.emit(enc_atomic("LR", 24, 24))                     # r24 = 7
    p.li20(25, 3)
    p.emit(enc_amo("ADD", 25, 10, 25))                   # old 7, mem 10
    p.emit(enc_i("LD", 26, 10, 0))
    p.emit(EBREAK)
    progs.append(dict(
        name="atomic_lr_sc_amo", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {12: 42, 13: 0, 14: 42, 16: 42, 17: 142,
                           18: 142, 19: 100, 20: 7, 21: 0, 22: 0,
                           23: 7, 24: 7, 25: 7, 26: 10}}))

    # 76. Reservation loss: no reservation, same-line store, AMO
    #     to the line, CACHE invalidate; kept across a different
    #     line store and CACHE clean; SC consumes it.
    p = Prog()
    p.li20(10, 0x8000).li20(11, 5).emit(enc_s("SD", 11, 10, 0))
    p.li20(12, 9)
    p.emit(enc_atomic("SC", 13, 10, 12))                 # none: 1
    p.emit(enc_atomic("LR", 11, 10))
    p.emit(enc_s("SD", 0, 10, 16))                       # same line
    p.emit(enc_atomic("SC", 14, 10, 12))                 # 1
    p.emit(enc_atomic("LR", 11, 10))
    p.emit(enc_s("SD", 0, 10, 64))                       # other line
    p.emit(enc_atomic("SC", 15, 10, 12))                 # 0, mem=9
    p.emit(enc_atomic("LR", 11, 10))
    p.emit(enc_amo("ADD", 16, 10, 12))                   # old 9, mem 18
    p.emit(enc_atomic("SC", 17, 10, 12))                 # 1
    p.emit(enc_atomic("LR", 11, 10))                     # 18
    p.emit(cache_op(0, 10))                              # clean: keep
    p.emit(cache_op(1, 10))                              # inval: lose
    p.emit(enc_atomic("SC", 18, 10, 12))                 # 1
    p.emit(enc_atomic("LR", 11, 10))                     # 18
    p.emit(enc_atomic("SC", 19, 10, 12))                 # 0, mem=9
    p.emit(enc_atomic("SC", 20, 10, 12))                 # consumed: 1
    p.emit(enc_i("LD", 21, 10, 0))
    p.emit(EBREAK)
    progs.append(dict(
        name="atomic_reservation", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {11: 18, 13: 1, 14: 1, 15: 0, 16: 9,
                           17: 1, 18: 1, 19: 0, 20: 1, 21: 9}}))

    # 77. Every AMO operation, .W and .D (old=-16, operand=32),
    #     trace-exact; expected regs are the last (.D MAXU) case.
    p = Prog()
    for i, (name, size) in enumerate(
            [(n, sz) for sz in ("W", "D") for n in FUNCT_AMO]):
        slot = 0x8000 + i * 16
        p.li20(10, slot).li20(11, -16).emit(enc_s("SD", 11, 10, 0))
        p.li20(12, 32)
        p.emit(enc_amo(name, 13, 10, 12, size=size,
                       aq=bool(i & 1), rl=bool(i & 2)))
        p.emit(enc_i("LD", 14, 10, 0))
    p.emit(EBREAK)
    progs.append(dict(
        name="atomic_amo_ops", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {13: MASK64 - 15, 14: MASK64 - 15}}))

    # 78. Atomic traps precise, handler skips: misaligned LR/SC/
    #     AMO, MMIO LR/AMO (no side effect), illegal size/op/rs2,
    #     locked-PMP AMO denied while LR reads.  Trace-exact.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(10, 0x8000).li20(11, 5).emit(enc_s("SD", 11, 10, 0))
    p.li20(12, 9).li20(10, 0x8002)
    p.emit(enc_atomic("LR", 11, 10, size="W"))           # cause 4
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_atomic("SC", 11, 10, 12))                 # cause 6
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_amo("ADD", 11, 10, 12, size="W"))         # cause 6
    p.emit(enc_i("ADDI", 22, 22, 4))
    lui_base(p, 10, UART_DATA)
    p.emit(enc_atomic("LR", 11, 10))                     # cause 5
    p.emit(enc_i("ADDI", 22, 22, 8))
    p.emit(enc_amo("SWAP", 11, 10, 12))                  # cause 7
    p.emit(enc_i("ADDI", 22, 22, 16))
    p.li20(10, 0x8000)
    p.emit(enc_r("LR", 11, 10, 0, 4 << 7))               # illegal size
    p.emit(enc_i("ADDI", 22, 22, 32))
    p.emit(enc_r("AMO", 11, 10, 12, (3 << 7) | 9))       # illegal op
    p.emit(enc_i("ADDI", 22, 22, 64))
    p.emit(enc_r("LR", 11, 10, 12, 3 << 7))              # illegal rs2
    p.emit(enc_i("ADDI", 22, 22, 128))
    p.li20(28, 0x7FFF).emit(csrrw(0, "pmpaddr0", 28))
    p.li20(28, 0x9D).emit(csrrw(0, "pmpcfg0", 28))       # lock R+X
    p.emit(enc_amo("ADD", 11, 10, 12))                   # cause 7
    p.emit(enc_i("ADDI", 22, 22, 256))
    p.emit(enc_atomic("LR", 23, 10))                     # R ok: 5
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="atomic_traps", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "uart": "",
                  "regs": {20: 10, 21: 3, 22: 511, 23: 5}}))

    # 79. Atomics under paging: alias RW page AMO/LR/SC, identity
    #     store to the same physical line loses the reservation,
    #     RO page LR ok but AMO/SC store-page-fault.  Trace-exact.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    emit_poke64(p, 0x10000, 41)
    emit_poke64(p, 0x11000, 7)
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        1: pte_word(0x11000, PTE_V | PTE_R | PTE_A)})
    emit_enable_paging(p)
    emit_li(p, 10, ALIAS)
    p.li20(18, 1).li20(12, 99)
    p.emit(enc_amo("ADD", 13, 10, 18))                   # old 41
    p.emit(enc_atomic("LR", 14, 10))                     # 42
    p.li20(15, 0x10000).emit(enc_s("SD", 0, 15, 16))     # same PA line
    p.emit(enc_atomic("SC", 16, 10, 12))                 # 1
    p.emit(enc_atomic("LR", 14, 10))                     # 42
    p.emit(enc_atomic("SC", 17, 10, 12))                 # 0, mem 99
    emit_li(p, 11, ALIAS + 0x1000)                       # RO page
    p.emit(enc_atomic("LR", 19, 11))                     # 7
    p.emit(enc_amo("ADD", 22, 11, 18))                   # fault 15
    p.emit(enc_i("ADDI", 23, 23, 1))
    p.emit(enc_atomic("SC", 25, 11, 12))                 # fault 15
    p.emit(enc_i("ADDI", 23, 23, 2))
    p.emit(enc_i("LD", 26, 10, 0))                       # 99
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="atomic_paging", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {13: 41, 14: 42, 16: 1, 17: 0, 19: 7,
                           20: 3, 21: 3, 23: 3, 26: 99}}))

    # 80. Trap and interrupt between LR and SC both lose the
    #     reservation: ECALL handler skips, msip software
    #     interrupt handler clears msip and returns to the SC,
    #     which then fails.  Trace-exact.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 30, TIMER_BASE)
    p.li20(10, 0x8000).li20(11, 5).emit(enc_s("SD", 11, 10, 0))
    p.li20(12, 9)
    p.li20(28, 2).emit(csrrw(0, "sie", 28))              # SS enable
    p.li20(28, 1).emit(csrrw(0, "sstatus", 28))          # SIE
    p.emit(enc_atomic("LR", 11, 10))
    p.emit(ECALL)
    p.emit(enc_atomic("SC", 13, 10, 12))                 # 1
    p.emit(enc_atomic("LR", 11, 10))
    p.li20(28, 1).emit(enc_s("SD", 28, 30, MSIP[0] - TIMER_BASE))
    p.emit(enc_atomic("SC", 14, 10, 12))                 # irq, then 1
    p.emit(enc_i("LD", 15, 10, 0))                       # still 5
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    p.li20(6, 9).branch("BEQ", 21, 6, "skip")
    p.emit(enc_s("SD", 0, 30, MSIP[0] - TIMER_BASE))     # clear msip
    p.emit(ERET)                                         # retry SC
    p.label("skip")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    progs.append(dict(
        name="atomic_interrupt_trap", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {13: 1, 14: 1, 15: 5, 20: 3, 21: 3}}))


    # 81. DDR/RAM sizing (6d, #24): 256 MiB config via generic +
    #     golden mem_size; discovery regs, heap/stack/top access,
    #     unwritten=0, atomic above 256 KiB.  Trace-exact.
    p = Prog()
    lui_base(p, 10, DDR_BASE)
    lui_base(p, 11, BOOTROM_BASE)
    p.emit(enc_i("LD", 1, 10, DDR_STATUS - DDR_BASE))    # 0x103
    p.emit(enc_i("LD", 2, 10, DDR_SIZE - DDR_BASE))      # 256 MiB
    p.emit(enc_i("LD", 3, 10, DDR_RAM_BASE - DDR_BASE))  # 0
    p.emit(enc_i("LD", 4, 11, 0x48))                     # bootrom ram size
    emit_poke64(p, 0x200000, 0x1122334455667788)
    emit_li(p, 12, 0x200000).emit(enc_i("LD", 5, 12, 0))
    emit_poke64(p, 0x3F0000 - 8, 0xDEADBEEFBEEF005A)
    emit_li(p, 12, 0x3F0000 - 8).emit(enc_i("LD", 6, 12, 0))
    emit_poke64(p, RAM_SIZE_DEFAULT - 8, 0xA5A5A5A55A5A5A5A)
    emit_li(p, 12, RAM_SIZE_DEFAULT - 8).emit(enc_i("LD", 7, 12, 0))
    emit_li(p, 12, 0x8000000).emit(enc_i("LD", 8, 12, 0))  # unwritten
    emit_li(p, 12, 0x200000)
    p.emit(enc_atomic("LR", 9, 12))
    p.li20(13, 7).emit(enc_atomic("SC", 14, 12, 13))
    p.emit(enc_i("LD", 15, 12, 0))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_ddr_ram", words=p.build(), input=b"",
        generics={"RAM_SIZE_BYTES": RAM_SIZE_DEFAULT},
        mem_size=RAM_SIZE_DEFAULT, trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 0x103, 2: RAM_SIZE_DEFAULT, 3: 0,
                           4: RAM_SIZE_DEFAULT,
                           5: 0x1122334455667788,
                           6: 0xDEADBEEFBEEF005A,
                           7: 0xA5A5A5A55A5A5A5A, 8: 0,
                           9: 0x1122334455667788, 14: 0, 15: 7}}))

    # 82. DDR faults precise: RO store, undefined offset, load past
    #     RAM+MMIO.  Trace-exact dispatch, 256 MiB config.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 10, DDR_BASE)
    p.emit(enc_s("SD", 5, 10, 0))                        # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 10, 0x18))                     # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    emit_li(p, 12, 0x30000000).emit(enc_i("LD", 4, 12, 0))  # past: 5
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_ddr_faults", words=p.build(), input=b"",
        generics={"RAM_SIZE_BYTES": RAM_SIZE_DEFAULT},
        mem_size=RAM_SIZE_DEFAULT, trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 4, 21: 3, 22: 7}}))

    # 83. Display frame (DECISIONS #25): fill 64x48 XRGB8888 FB
    #     (stride 288, padding hashed-out), cache-clean it (scanout
    #     reads physical RAM, not D-cache coherent), enable with
    #     vsync IRQ, WFI to the frame boundary (model fast-forwards,
    #     RTL idles), then straight-line claim/count/hash/status.
    #     Trace-exact: WFI is one commit in both.
    fb, stride, height = 0x30000, 288, 48
    fb_bytes = stride * height
    pattern = bytearray()
    for i in range(fb_bytes // 8):
        pattern += ((i * 0x0101010101010101) & MASK64).to_bytes(8, "little")
    visible = b"".join(bytes(pattern[r * stride:r * stride + 256])
                       for r in range(height))
    exp_hash = fnv1a32(visible)
    p = Prog()
    emit_li(p, 10, fb)
    p.li20(11, fb_bytes).emit(enc_alu_r("ADD", 11, 10, 11))
    p.li20(12, 0)
    emit_li(p, 14, 0x0101010101010101)
    p.label("fill").emit(enc_alu_r("MUL", 13, 12, 14))
    p.emit(enc_s("SD", 13, 10, 0))
    p.emit(enc_i("ADDI", 10, 10, 8)).emit(enc_i("ADDI", 12, 12, 1))
    p.branch("BNE", 10, 11, "fill")
    emit_li(p, 10, fb)
    p.label("clean").emit(cache_op(0, 10))
    p.emit(enc_i("ADDI", 10, 10, 32))
    p.branch("BNE", 10, 11, "clean")
    lui_base(p, 20, DISP_BASE)
    for reg, val in ((DISP_FB_BASE, fb), (DISP_WIDTH, 64),
                     (DISP_HEIGHT, height), (DISP_STRIDE, stride),
                     (DISP_FORMAT, 0), (DISP_PERIOD, 0)):
        p.li20(5, val).emit(enc_s("SD", 5, 20, reg - DISP_BASE))
    lui_base(p, 21, PLIC_BASE)
    p.li20(5, 5).emit(enc_s("SD", 5, 21, PLIC_PRIORITY[6] - PLIC_BASE))
    p.li20(5, 1 << 6).emit(enc_s("SD", 5, 21, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))          # SE, SIE=0
    p.li20(5, 3).emit(enc_s("SD", 5, 20, DISP_CTRL - DISP_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 1, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 6
    p.emit(enc_i("LD", 2, 20, DISP_FRAME_COUNT - DISP_BASE))  # 1
    p.emit(enc_i("LD", 3, 20, DISP_FRAME_HASH - DISP_BASE))
    p.emit(enc_i("LD", 4, 20, DISP_STATUS - DISP_BASE))     # act|vsy|val
    p.emit(enc_s("SD", 1, 21, PLIC_CLAIM[0] - PLIC_BASE))   # complete
    p.li20(5, 2).emit(enc_s("SD", 5, 20, DISP_STATUS - DISP_BASE))  # W1C
    p.emit(enc_i("LD", 5, 20, DISP_STATUS - DISP_BASE))     # act|val
    p.emit(enc_s("SD", 0, 20, DISP_CTRL - DISP_BASE))
    p.emit(enc_i("LD", 6, 20, DISP_STATUS - DISP_BASE))     # val
    p.emit(enc_i("LD", 7, 21, PLIC_PENDING - PLIC_BASE))    # 0
    p.emit(enc_i("LD", 8, 20, DISP_CAPS - DISP_BASE))
    p.emit(enc_i("LD", 9, 20, DISP_WIDTH - DISP_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_disp_frame", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 6, 2: 1, 3: exp_hash, 4: 0b111, 5: 0b101,
                           6: 0b100, 7: 0, 8: DISP_CAPS_VALUE, 9: 64}}))

    # 84. Display faults + invalid mode + underrun (DECISIONS #25):
    #     RO store / undefined load fault precisely; enabling the
    #     reset mode in the legacy 256 KiB config (FB at 16 MiB)
    #     sticks ERROR without activating; a 500-tick period on a
    #     1024-byte frame underruns (hash stays 0, ERROR sticky).
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 18, DISP_BASE)
    p.emit(enc_s("SD", 5, 18, DISP_FRAME_COUNT - DISP_BASE))  # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 18, 0x58))                          # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.li20(5, 1).emit(enc_s("SD", 5, 18, DISP_CTRL - DISP_BASE))
    p.emit(enc_i("LD", 3, 18, DISP_STATUS - DISP_BASE))       # error=8
    p.emit(enc_s("SD", 0, 18, DISP_CTRL - DISP_BASE))
    p.li20(5, 8).emit(enc_s("SD", 5, 18, DISP_STATUS - DISP_BASE))
    p.emit(enc_i("LD", 4, 18, DISP_STATUS - DISP_BASE))       # 0
    for reg, val in ((DISP_FB_BASE, fb), (DISP_WIDTH, 16),
                     (DISP_HEIGHT, 16), (DISP_STRIDE, 64),
                     (DISP_FORMAT, 0), (DISP_PERIOD, 500)):
        p.li20(5, val).emit(enc_s("SD", 5, 18, reg - DISP_BASE))
    lui_base(p, 19, PLIC_BASE)
    p.li20(5, 5).emit(enc_s("SD", 5, 19, PLIC_PRIORITY[6] - PLIC_BASE))
    p.li20(5, 1 << 6).emit(enc_s("SD", 5, 19, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))
    p.li20(5, 3).emit(enc_s("SD", 5, 18, DISP_CTRL - DISP_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 5, 18, DISP_STATUS - DISP_BASE))   # act|vsy|val|err
    p.emit(enc_i("LD", 9, 18, DISP_FRAME_COUNT - DISP_BASE))  # r9: handler owns r6
    p.emit(enc_i("LD", 7, 18, DISP_FRAME_HASH - DISP_BASE))
    p.emit(enc_s("SD", 0, 18, DISP_CTRL - DISP_BASE))
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_disp_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {3: 8, 4: 0, 5: 0b1111, 7: 0, 9: 1,
                           20: 3, 21: 3, 22: 3}}))

    # ---- Stage 6f boot ROM (DECISIONS #26) ----
    # Payload at 0x10000: print "kernel OK\n", s0=0xB007, check
    # boot args into s1..s3, ebreak; padded with a pattern past
    # one sector (700-byte payload: 2 sectors, partial tail) so
    # multi-sector load + checksum + cache-clean/fence.i all run.
    payload_p = Prog()
    lui_base(payload_p, 5, UART_DATA)
    for ch in b"kernel OK\n":
        payload_p.li20(10, ch).emit(enc_s("SB", 10, 5, 0))
    payload_p.li20(8, 0xB007)
    payload_p.emit(enc_alu_r("ADD", 9, 11, 0))          # s1 = a1
    payload_p.emit(enc_alu_r("ADD", 18, 12, 0))         # s2 = a2
    payload_p.emit(enc_alu_r("ADD", 19, 13, 0))         # s3 = a3
    payload_p.emit(EBREAK)
    payload = b"".join(w.to_bytes(4, "little")
                        for w in payload_p.build())
    payload += bytes((i * 7 + 3) & 0xFF
                     for i in range(700 - len(payload)))
    # 85. Boot from a valid SD image: banner + payload UART,
    #     trace-exact (SD waits are WFI-on-DONE, BUSY unobserved).
    progs.append(dict(
        name="soc_boot_sd_image", words=[], input=b"", boot=True,
        sd_card=make_sd_image(payload, 0x10000),
        trace_golden=True, max_cycles=200000,
        expected={"halted": 1, "cause": 3, "sd_reads": 3,
                  "uart": "f64 boot\nkernel OK\n",
                  "regs": {8: 0xB007, 9: BOOTROM_BASE, 18: 262144,
                           19: 0x10000}}))
    # 86/87. Fallback: bad magic (pattern card) and checksum
    #     mismatch park in WFI in ROM; trace-exact prefix (the
    #     parked WFI never commits in RTL, golden steps exactly
    #     the RTL commit count), UART + code in a0 exact.
    progs.append(dict(
        name="soc_boot_bad_magic", words=[], input=b"", boot=True,
        trace_golden=True, trace_prefix=True, max_cycles=30000,
        expected={"halted": 0, "sd_reads": 1,
                  "uart": "f64 boot\nno valid image (2)\n",
                  "regs": {10: 2}}))
    progs.append(dict(
        name="soc_boot_bad_checksum", words=[], input=b"", boot=True,
        sd_card=make_sd_image(payload, 0x10000, checksum=123),
        trace_golden=True, trace_prefix=True, max_cycles=45000,
        expected={"halted": 0, "sd_reads": 3,
                  "uart": "f64 boot\nno valid image (4)\n",
                  "regs": {10: 4}}))

    # ---- Stage 6g Ethernet MAC (DECISIONS #27) ----
    peer = bytes([0x02, 0x66, 0x34, 0, 0, 2])
    rx_frame = ETH_DEFAULT_MAC + peer + b"\x08\x00" + bytes(range(46))
    tx_frame = peer + ETH_DEFAULT_MAC + b"\x88\xb5" + b"hello f64"
    # 88. RX delivered + TX captured exact, PLIC claim=7 both ways,
    #     WFI waits (model pre-delivered/instant, RTL streams).
    p = Prog()
    lui_base(p, 20, ETH_BASE)
    lui_base(p, 21, PLIC_BASE)
    emit_li(p, 22, ETH_RX_BUF)
    emit_li(p, 23, ETH_TX_BUF)
    p.emit(enc_i("LD", 1, 20, ETH_LINK - ETH_BASE))
    p.emit(enc_i("LD", 2, 20, ETH_CAPS - ETH_BASE))
    p.emit(enc_i("LD", 3, 20, ETH_MAC_LO - ETH_BASE))
    p.li20(5, 5).emit(enc_s("SD", 5, 21, PLIC_PRIORITY[7] - PLIC_BASE))
    p.li20(5, 1 << 7).emit(enc_s("SD", 5, 21, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 7).emit(enc_s("SD", 5, 20, ETH_IRQ_ENABLE - ETH_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))          # SE, SIE=0
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 7
    p.emit(enc_i("LD", 16, 20, ETH_RX_LEN - ETH_BASE))      # 60
    p.emit(enc_i("LD", 6, 22, 0))
    p.emit(enc_i("LD", 7, 22, 48))
    p.emit(enc_i("LD", 8, 20, ETH_STATUS - ETH_BASE))       # link|rx
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_RX_ACK - ETH_BASE))
    p.emit(enc_s("SD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))   # complete
    p.emit(enc_i("LD", 9, 21, PLIC_PENDING - PLIC_BASE))    # 0
    for off in range(0, len(tx_frame), 8):
        emit_li(p, 5, int.from_bytes(
            tx_frame[off:off + 8].ljust(8, b"\0"), "little"))
        p.emit(enc_s("SD", 5, 23, off))
    p.li20(5, len(tx_frame)).emit(
        enc_s("SD", 5, 20, ETH_TX_LEN - ETH_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_TX_GO - ETH_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 10, 21, PLIC_CLAIM[0] - PLIC_BASE))  # 7
    p.emit(enc_i("LD", 11, 20, ETH_STATUS - ETH_BASE))      # link|done
    p.li20(5, 8).emit(enc_s("SD", 5, 20, ETH_STATUS - ETH_BASE))
    p.emit(enc_s("SD", 10, 21, PLIC_CLAIM[0] - PLIC_BASE))
    p.emit(enc_i("LD", 12, 20, ETH_TX_FRAMES - ETH_BASE))
    p.emit(enc_i("LD", 13, 20, ETH_RX_FRAMES - ETH_BASE))
    p.emit(enc_i("LD", 14, 20, ETH_STATUS - ETH_BASE))      # link
    p.emit(enc_i("LD", 15, 23, 0))                          # TX buf back
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_eth_frame", words=p.build(), input=b"",
        eth_rx_frames=[eth_wire(rx_frame)], trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "eth_tx_hex": eth_wire(tx_frame).hex(),
                  "eth_tx_frames": 1,
                  "regs": {1: ETH_LINK_VALUE, 2: ETH_CAPS_VALUE,
                           3: 0x00346602, 4: 7, 16: 60,
                           6: int.from_bytes(rx_frame[:8], "little"),
                           7: int.from_bytes(rx_frame[48:56], "little"),
                           8: 0b101, 9: 0, 10: 7, 11: 0b1001,
                           12: 1, 13: 1, 14: 1,
                           15: int.from_bytes(tx_frame[:8], "little")}}))
    # 89. Bad FCS + runt + oversize + filtered, then valid
    #     broadcast; RX-only IRQ so WFI waits for the valid frame
    #     and counters are final.  Bad TX lengths error-complete.
    bad = bytearray(eth_wire(rx_frame)); bad[-1] ^= 0xFF
    other = bytes([2, 0, 0, 0, 0, 9]) + peer + b"\x08\x00" + bytes(46)
    bcast = b"\xff" * 6 + peer + b"\x08\x06" + bytes(46)
    p = Prog()
    lui_base(p, 20, ETH_BASE)
    lui_base(p, 21, PLIC_BASE)
    p.li20(5, 5).emit(enc_s("SD", 5, 21, PLIC_PRIORITY[7] - PLIC_BASE))
    p.li20(5, 1 << 7).emit(enc_s("SD", 5, 21, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_IRQ_ENABLE - ETH_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 1, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 7
    p.emit(enc_i("LD", 2, 20, ETH_RX_LEN - ETH_BASE))       # 60
    p.emit(enc_i("LD", 3, 20, ETH_RX_ERRORS - ETH_BASE))    # 3
    p.emit(enc_i("LD", 4, 20, ETH_RX_FILTERED - ETH_BASE))  # 1
    p.emit(enc_i("LD", 5, 20, ETH_RX_FRAMES - ETH_BASE))    # 1
    p.emit(enc_i("LD", 6, 20, ETH_STATUS - ETH_BASE))       # link|rx|err
    p.li20(5, 16).emit(enc_s("SD", 5, 20, ETH_STATUS - ETH_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_RX_ACK - ETH_BASE))
    p.emit(enc_s("SD", 1, 21, PLIC_CLAIM[0] - PLIC_BASE))
    p.li20(5, 13).emit(enc_s("SD", 5, 20, ETH_TX_LEN - ETH_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_TX_GO - ETH_BASE))
    p.emit(enc_i("LD", 7, 20, ETH_STATUS - ETH_BASE))       # link|done|err
    p.emit(enc_i("LD", 8, 20, ETH_TX_ERRORS - ETH_BASE))    # 1
    p.li20(5, 24).emit(enc_s("SD", 5, 20, ETH_STATUS - ETH_BASE))
    p.li20(5, 1515).emit(enc_s("SD", 5, 20, ETH_TX_LEN - ETH_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, ETH_TX_GO - ETH_BASE))
    p.emit(enc_i("LD", 9, 20, ETH_TX_ERRORS - ETH_BASE))    # 2
    p.emit(enc_i("LD", 10, 20, ETH_TX_FRAMES - ETH_BASE))   # 0
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_eth_errors", words=p.build(), input=b"",
        eth_rx_frames=[bytes(bad), eth_wire(rx_frame)[:40],
                       eth_wire(rx_frame + bytes(1455)),
                       eth_wire(other), eth_wire(bcast)],
        trace_golden=True, max_cycles=200000,
        expected={"halted": 1, "cause": 3, "eth_tx_hex": "",
                  "eth_tx_frames": 0,
                  "regs": {1: 7, 2: 60, 3: 3, 4: 1, 5: 1,
                           6: 0b10101, 7: 0b11001, 8: 1, 9: 2,
                           10: 0}}))
    # 90. Ethernet MMIO faults precise: RO store, WO load, RX
    #     window store, undefined offset, past RX window.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 18, ETH_BASE)
    emit_li(p, 19, ETH_RX_BUF)
    p.emit(enc_s("SD", 5, 18, ETH_RX_LEN - ETH_BASE))       # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 18, ETH_TX_GO - ETH_BASE))        # WO: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_s("SD", 5, 19, 0))                           # RX buf: 7
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(enc_i("LD", 3, 18, 0x88))                        # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 8))
    p.emit(enc_i("LD", 3, 19, 2048))                        # past: 5
    p.emit(enc_i("ADDI", 22, 22, 16))
    p.emit(enc_i("LD", 4, 18, ETH_CTRL - ETH_BASE))         # enable=1
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_eth_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "eth_tx_frames": 0,
                  "regs": {4: 1, 20: 6, 21: 3, 22: 31}}))
    # ---- Stage 6h audio I2S/PCM (DECISIONS #28) ----
    import math as _math
    import struct as _struct
    sine = b"".join(_struct.pack(
        "<hh", round(12000 * _math.sin(2 * _math.pi * i / 16)),
        round(12000 * _math.cos(2 * _math.pi * i / 16)))
        for i in range(16))
    # 91. Sine play exact + low-watermark claim (256-frame play,
    #     watermark=level) + U8 mono; WFI waits, trace-exact.
    p = Prog()
    lui_base(p, 20, AUDIO_BASE)
    lui_base(p, 21, PLIC_BASE)
    emit_li(p, 22, AUDIO_BUF)
    p.emit(enc_i("LD", 1, 20, AUDIO_CAPS - AUDIO_BASE))
    p.emit(enc_i("LD", 2, 20, AUDIO_RATE - AUDIO_BASE))      # 48000
    p.emit(enc_i("LD", 3, 20, AUDIO_STATUS - AUDIO_BASE))    # valid
    for off in range(0, len(sine), 8):
        emit_li(p, 5, int.from_bytes(sine[off:off + 8], "little"))
        p.emit(enc_s("SD", 5, 22, off))
    p.li20(5, 16).emit(enc_s("SD", 5, 20, AUDIO_COMMIT - AUDIO_BASE))
    p.li20(5, 16).emit(enc_s("SD", 5, 20, AUDIO_TOTAL - AUDIO_BASE))
    p.li20(5, 4).emit(enc_s("SD", 5, 20, AUDIO_WATERMARK - AUDIO_BASE))
    p.li20(5, 2).emit(enc_s("SD", 5, 20, AUDIO_IRQ_ENABLE - AUDIO_BASE))
    p.li20(5, 5).emit(enc_s("SD", 5, 21, PLIC_PRIORITY[8] - PLIC_BASE))
    p.li20(5, 1 << 8).emit(enc_s("SD", 5, 21, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))    # 8
    p.emit(enc_i("LD", 5, 20, AUDIO_STATUS - AUDIO_BASE))    # done|valid
    p.emit(enc_i("LD", 6, 20, AUDIO_PLAYED - AUDIO_BASE))    # 16
    p.emit(enc_i("LD", 7, 20, AUDIO_UNDERRUNS - AUDIO_BASE))  # 0
    p.emit(enc_i("LD", 8, 20, AUDIO_LEVEL - AUDIO_BASE))     # 0
    p.emit(enc_i("LD", 9, 20, AUDIO_HEAD - AUDIO_BASE))      # 16
    p.emit(enc_i("LD", 10, 20, AUDIO_TAIL - AUDIO_BASE))     # 16
    p.li20(5, 4).emit(enc_s("SD", 5, 20, AUDIO_STATUS - AUDIO_BASE))
    p.emit(enc_s("SD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))
    # Low IRQ: flush, commit 256 (sine + zero window), watermark 256.
    p.li20(5, 2).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.li20(5, 256).emit(enc_s("SD", 5, 20, AUDIO_COMMIT - AUDIO_BASE))
    p.li20(5, 256).emit(enc_s("SD", 5, 20, AUDIO_TOTAL - AUDIO_BASE))
    p.li20(5, 256).emit(enc_s("SD", 5, 20, AUDIO_WATERMARK - AUDIO_BASE))
    p.li20(5, 3).emit(enc_s("SD", 5, 20, AUDIO_IRQ_ENABLE - AUDIO_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))          # low pends
    p.emit(enc_i("LD", 11, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 8
    p.emit(enc_i("LD", 12, 20, AUDIO_STATUS - AUDIO_BASE))   # run|low|valid
    p.li20(5, 2).emit(enc_s("SD", 5, 20, AUDIO_IRQ_ENABLE - AUDIO_BASE))
    p.emit(enc_s("SD", 11, 21, PLIC_CLAIM[0] - PLIC_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))          # done
    p.emit(enc_i("LD", 13, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 8
    p.emit(enc_i("LD", 14, 20, AUDIO_STATUS - AUDIO_BASE))   # done|valid
    p.emit(enc_i("LD", 15, 20, AUDIO_PLAYED - AUDIO_BASE))   # 272
    p.emit(enc_i("LD", 17, 20, AUDIO_LEVEL - AUDIO_BASE))    # 0
    p.emit(enc_i("LD", 18, 20, AUDIO_HEAD - AUDIO_BASE))     # 256
    p.li20(5, 4).emit(enc_s("SD", 5, 20, AUDIO_STATUS - AUDIO_BASE))
    p.emit(enc_s("SD", 13, 21, PLIC_CLAIM[0] - PLIC_BASE))
    # U8 mono at 22050: format change flushes.
    emit_li(p, 5, 22050)
    p.emit(enc_s("SD", 5, 20, AUDIO_RATE - AUDIO_BASE))
    p.li20(5, 3).emit(enc_s("SD", 5, 20, AUDIO_FORMAT - AUDIO_BASE))
    emit_li(p, 5, int.from_bytes(b"\x80\x90\xa0\xb0\xc0\xd0\xe0\xf0",
                                 "little"))
    p.emit(enc_s("SD", 5, 22, 0))
    p.li20(5, 8).emit(enc_s("SD", 5, 20, AUDIO_COMMIT - AUDIO_BASE))
    p.li20(5, 8).emit(enc_s("SD", 5, 20, AUDIO_TOTAL - AUDIO_BASE))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 19, 21, PLIC_CLAIM[0] - PLIC_BASE))   # 8
    p.emit(enc_i("LD", 15, 20, AUDIO_PLAYED - AUDIO_BASE))   # 280
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_audio_play", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "audio_tx_hex": (sine + sine + bytes(960)
                                   + b"\x80\x90\xa0\xb0\xc0\xd0\xe0\xf0"
                                   ).hex(),
                  "audio_tx_frames": 280,
                  "regs": {1: AUDIO_CAPS_VALUE, 2: 48000, 3: 32,
                           4: 8, 6: 16, 7: 0, 8: 0, 9: 16,
                           10: 16, 11: 8, 12: 35, 13: 8, 14: 36,
                           15: 280, 17: 0, 18: 256, 19: 8}}))
    # 92. Overcommit rejected, underrun silence exact, invalid
    #     rate start error-completes.
    pcm4 = b"".join((0x11111111 * (i + 1)).to_bytes(4, "little")
                    for i in range(4))
    p = Prog()
    lui_base(p, 20, AUDIO_BASE)
    lui_base(p, 21, PLIC_BASE)
    emit_li(p, 22, AUDIO_BUF)
    for off in range(0, len(pcm4), 8):
        emit_li(p, 5, int.from_bytes(pcm4[off:off + 8], "little"))
        p.emit(enc_s("SD", 5, 22, off))
    p.li20(5, 513).emit(enc_s("SD", 5, 20, AUDIO_COMMIT - AUDIO_BASE))
    p.emit(enc_i("LD", 1, 20, AUDIO_STATUS - AUDIO_BASE))    # err|valid
    p.emit(enc_i("LD", 2, 20, AUDIO_ERRORS - AUDIO_BASE))    # 1
    p.emit(enc_i("LD", 3, 20, AUDIO_LEVEL - AUDIO_BASE))     # 0
    p.li20(5, 16).emit(enc_s("SD", 5, 20, AUDIO_STATUS - AUDIO_BASE))
    p.li20(5, 4).emit(enc_s("SD", 5, 20, AUDIO_COMMIT - AUDIO_BASE))
    p.li20(5, 10).emit(enc_s("SD", 5, 20, AUDIO_TOTAL - AUDIO_BASE))
    p.li20(5, 2).emit(enc_s("SD", 5, 20, AUDIO_WATERMARK - AUDIO_BASE))
    p.li20(5, 2).emit(enc_s("SD", 5, 20, AUDIO_IRQ_ENABLE - AUDIO_BASE))  # done only
    p.li20(5, 5).emit(enc_s("SD", 5, 21, PLIC_PRIORITY[8] - PLIC_BASE))
    p.li20(5, 1 << 8).emit(enc_s("SD", 5, 21, PLIC_ENABLE[0] - PLIC_BASE))
    p.li20(5, 1 << 9).emit(csrrw(0, "sie", 5))
    p.li20(5, 1).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.emit(enc_i("SYSTEM", 0, 0, SYS_FUNCT["WFI"]))
    p.emit(enc_i("LD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))    # 8
    p.emit(enc_i("LD", 5, 20, AUDIO_STATUS - AUDIO_BASE))    # done|und|valid
    p.emit(enc_i("LD", 6, 20, AUDIO_PLAYED - AUDIO_BASE))    # 4
    p.emit(enc_i("LD", 7, 20, AUDIO_UNDERRUNS - AUDIO_BASE))  # 6
    p.emit(enc_i("LD", 8, 20, AUDIO_LEVEL - AUDIO_BASE))     # 0
    p.emit(enc_i("LD", 9, 20, AUDIO_HEAD - AUDIO_BASE))      # 4
    p.emit(enc_i("LD", 10, 20, AUDIO_TAIL - AUDIO_BASE))     # 4
    p.emit(enc_i("LD", 11, 20, AUDIO_ERRORS - AUDIO_BASE))   # 1
    p.li20(5, 12).emit(enc_s("SD", 5, 20, AUDIO_STATUS - AUDIO_BASE))
    p.emit(enc_s("SD", 4, 21, PLIC_CLAIM[0] - PLIC_BASE))
    emit_li(p, 5, 12345)
    p.emit(enc_s("SD", 5, 20, AUDIO_RATE - AUDIO_BASE))
    p.emit(enc_i("LD", 12, 20, AUDIO_STATUS - AUDIO_BASE))   # 0
    p.li20(5, 1).emit(enc_s("SD", 5, 20, AUDIO_CTRL - AUDIO_BASE))
    p.emit(enc_i("LD", 13, 20, AUDIO_STATUS - AUDIO_BASE))   # done|err
    p.emit(enc_i("LD", 14, 20, AUDIO_ERRORS - AUDIO_BASE))   # 2
    p.emit(enc_i("LD", 15, 20, AUDIO_CTRL - AUDIO_BASE))     # 0
    emit_li(p, 5, 48000)
    p.emit(enc_s("SD", 5, 20, AUDIO_RATE - AUDIO_BASE))
    p.li20(5, 20).emit(enc_s("SD", 5, 20, AUDIO_STATUS - AUDIO_BASE))
    p.emit(enc_i("LD", 16, 20, AUDIO_STATUS - AUDIO_BASE))   # valid
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_audio_underrun", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "audio_tx_hex": (pcm4 + bytes(24)).hex(),
                  "audio_tx_frames": 10,
                  "regs": {1: 48, 2: 1, 3: 0, 4: 8, 6: 4,
                           7: 6, 8: 0, 9: 4, 10: 4, 11: 1, 12: 0,
                           13: 20, 14: 2, 15: 0, 16: 32}}))
    # 93. Audio MMIO faults precise: RO store, WO load, undefined
    #     offset, past window, CAPS store.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    lui_base(p, 18, AUDIO_BASE)
    emit_li(p, 19, AUDIO_BASE + 0x7F8)  # undefined (past-buf = INF)
    p.emit(enc_s("SD", 5, 18, AUDIO_LEVEL - AUDIO_BASE))     # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_i("LD", 3, 18, AUDIO_COMMIT - AUDIO_BASE))    # WO: 5
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_i("LD", 3, 18, 0x78))                         # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(enc_i("LD", 3, 19, 0))                            # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 8))
    p.emit(enc_s("SD", 5, 18, AUDIO_CAPS - AUDIO_BASE))      # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 16))
    p.emit(enc_i("LD", 4, 18, AUDIO_RATE - AUDIO_BASE))      # 48000
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_audio_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3, "audio_tx_frames": 0,
                  "regs": {4: 48000, 20: 6, 21: 3, 22: 31}}))

    # ---- Stage 8a/8b accelerators in SoC (DECISIONS #35) ----
    def acc_wr(p, reg, off, value):
        emit_li(p, 5, value)
        return p.emit(enc_s("SD", 5, reg, off))

    def acc_cache(p, addr, length, sel):
        # CACHE clean (0) / invalidate (1) each 32-byte line: DMA is
        # not D-cache coherent (#35, scanout precedent #25).
        for line in range(addr & ~31, addr + length, 32):
            p.li20(29, line).emit(cache_op(sel, 29))
        return p

    def acc_settle(p):
        # WFI timer settle (SD contract #19): BUSY/head-while-
        # running are timing-dependent and never observed; the
        # golden model has already completed the job functionally.
        lui_base(p, 30, TIMER_BASE)
        return emit_sd_settle(p)

    def acc_poke(p, addr, value):
        return emit_poke64(p, addr, value)

    _a_bytes = bytes([1, 254, 3, 4, 5, 250])
    _b_bytes = bytes([7, 8, 247, 10, 11, 244])
    _a_word = int.from_bytes(_a_bytes.ljust(8, b"\0"), "little")
    _b_word = int.from_bytes(_b_bytes.ljust(8, b"\0"), "little")

    # 94. Direct inference + blitter: matmul exact, PLIC 9 claim,
    # alpha + fill exact, invalid direct start error-completes.
    p = Prog()
    acc_poke(p, 0x8000, _a_word)
    acc_poke(p, 0x8010, _b_word)
    acc_poke(p, 0x8100, 0xFF804020)
    acc_poke(p, 0x8140, 0xFF102030)
    acc_cache(p, 0x8000, 0x200, 0)
    lui_base(p, 10, INF_BASE)
    lui_base(p, 11, BLIT_BASE)
    lui_base(p, 12, PLIC_BASE)
    p.emit(enc_i("LD", 1, 10, ACCEL_CAPS))              # caps
    p.emit(enc_i("LD", 2, 10, ACCEL_STATUS))            # 0
    for off, v in ((INF_A, 0x8000), (INF_B, 0x8010),
                   (INF_C, 0x8040), (INF_M, 2), (INF_K, 3),
                   (INF_N, 2), (INF_CFG, 0x101)):
        acc_wr(p, 10, off, v)
    acc_wr(p, 12, PLIC_PRIORITY[9] - PLIC_BASE, 5)
    acc_wr(p, 12, PLIC_ENABLE[0] - PLIC_BASE, 1 << 9)
    acc_wr(p, 10, ACCEL_CTRL, 3)                        # irq+start
    acc_settle(p)
    acc_cache(p, 0x8040, 16, 1)
    p.li20(29, 0x8040)
    for rd, i in ((3, 0), (4, 1), (22, 2), (23, 3)):
        p.emit(enc_i("LW", rd, 29, 4 * i))              # 29,0,0,77
    p.emit(enc_i("LD", 7, 10, ACCEL_STATUS))            # done
    p.emit(enc_i("LD", 8, 10, ACCEL_COMPLETED))         # 1
    p.emit(enc_i("LD", 9, 12, PLIC_PENDING - PLIC_BASE))
    p.emit(enc_i("LD", 13, 12, PLIC_CLAIM[0] - PLIC_BASE))  # 9
    p.emit(enc_s("SD", 13, 12, PLIC_CLAIM[0] - PLIC_BASE))
    acc_wr(p, 10, ACCEL_STATUS, 1)                      # W1C done
    p.emit(enc_i("LD", 14, 12, PLIC_PENDING - PLIC_BASE))  # 0
    for off, v in ((BLIT_SRC, 0x8100), (BLIT_DST, 0x8140),
                   (BLIT_SSTRIDE, 1), (BLIT_DSTRIDE, 1),
                   (BLIT_WIDTH, 1), (BLIT_HEIGHT, 1),
                   (BLIT_CFG, 128 * 256 + 2)):
        acc_wr(p, 11, off, v)
    acc_wr(p, 11, ACCEL_CTRL, 2)                        # start
    acc_settle(p)
    acc_cache(p, 0x8140, 4, 1)
    p.li20(29, 0x8140).emit(enc_i("LW", 15, 29, 0))     # blend
    p.emit(enc_i("LD", 24, 11, ACCEL_STATUS))           # done
    for off, v in ((BLIT_DST, 0x8180), (BLIT_DSTRIDE, 4),
                   (BLIT_WIDTH, 2), (BLIT_HEIGHT, 2),
                   (BLIT_CFG, 0), (BLIT_COLOUR, 0xFF112233)):
        acc_wr(p, 11, off, v)
    acc_wr(p, 11, ACCEL_CTRL, 2)
    acc_settle(p)
    acc_cache(p, 0x8180, 32, 1)
    p.li20(29, 0x8180)
    p.emit(enc_i("LW", 17, 29, 0)).emit(enc_i("LW", 18, 29, 20))
    acc_wr(p, 10, INF_C, 0x8042)                        # misaligned
    acc_wr(p, 10, ACCEL_CTRL, 3)
    p.emit(enc_i("LD", 19, 10, ACCEL_STATUS))           # 0x205
    p.emit(enc_i("LD", 20, 10, ACCEL_ERRORS))           # 1
    p.emit(enc_i("LD", 21, 10, ACCEL_COMPLETED))        # 2
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_accel_direct", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: ACCEL_CAPS_VALUE, 2: 0, 3: 29, 4: 0,
                           22: 0, 23: 77, 7: 1, 8: 1, 9: 1 << 9,
                           13: 9, 14: 0,
                           15: 0xFF472F27 | (~0xFFFFFFFF & MASK64),
                           24: 1,
                           17: 0xFF112233 | (~0xFFFFFFFF & MASK64),
                           18: 0xFF112233 | (~0xFFFFFFFF & MASK64),
                           19: 0x205, 20: 1, 21: 2}}))

    # 95. Inference command ring: two descriptors (bad op second),
    # completion writeback, wrap with two more (shift error last).
    p = Prog()
    acc_poke(p, 0x8000, _a_word)
    acc_poke(p, 0x8010, _b_word)
    _ring = 0x8200
    for idx, words in enumerate((
            [1 | (7 << 32), 0x8000, 0x8010, 0x8080,
             2 | (3 << 16) | (2 << 32) | (1 << 48) | (1 << 56),
             0, 0, 0],
            [9 | (8 << 32), 0, 0, 0, 0, 0, 0, 0])):
        for j, w in enumerate(words):
            acc_poke(p, _ring + idx * 64 + j * 8, w)
    acc_cache(p, 0x8000, 0x300, 0)
    lui_base(p, 10, INF_BASE)
    lui_base(p, 12, PLIC_BASE)
    acc_wr(p, 10, ACCEL_RING_BASE, _ring)
    acc_wr(p, 10, ACCEL_RING_SIZE, 4)
    acc_wr(p, 12, PLIC_PRIORITY[9] - PLIC_BASE, 5)
    acc_wr(p, 12, PLIC_ENABLE[0] - PLIC_BASE, 1 << 9)
    acc_wr(p, 10, ACCEL_CTRL, 5)                        # irq+ring
    acc_wr(p, 10, ACCEL_RING_TAIL, 2)                   # doorbell
    acc_settle(p)
    acc_cache(p, 0x8080, 16, 1)
    acc_cache(p, _ring, 128, 1)
    p.emit(enc_i("LD", 1, 10, ACCEL_RING_HEAD))         # 2
    p.emit(enc_i("LD", 2, 10, ACCEL_COMPLETED))         # 2
    p.emit(enc_i("LD", 3, 10, ACCEL_ERRORS))            # 1
    p.emit(enc_i("LD", 4, 10, ACCEL_STATUS))            # 0x305
    p.li20(29, _ring)
    p.emit(enc_i("LD", 25, 29, 48))                     # comp0
    p.emit(enc_i("LD", 6, 29, 64 + 48))                 # comp1 err
    p.li20(29, 0x8080)
    p.emit(enc_i("LW", 7, 29, 0)).emit(enc_i("LW", 8, 29, 12))
    p.emit(enc_i("LD", 9, 12, PLIC_CLAIM[0] - PLIC_BASE))  # 9
    p.emit(enc_s("SD", 9, 12, PLIC_CLAIM[0] - PLIC_BASE))
    acc_wr(p, 10, ACCEL_STATUS, 5)                      # W1C both
    for idx, words in ((2, [1 | (9 << 32), 0x8000, 0x8010, 0x80C0,
                            1 | (3 << 16) | (1 << 32), 0, 0, 0]),
                       (3, [1 | (10 << 32), 0x8000, 0x8010, 0x80C4,
                            1 | (3 << 16) | (1 << 32) | (32 << 48),
                            0, 0, 0])):
        for j, w in enumerate(words):
            acc_poke(p, _ring + idx * 64 + j * 8, w)
    acc_cache(p, _ring, 256, 0)
    acc_wr(p, 10, ACCEL_RING_TAIL, 1)                   # wraps
    acc_settle(p)
    acc_cache(p, _ring, 256, 1)
    acc_cache(p, 0x80C0, 8, 1)
    p.emit(enc_i("LD", 24, 10, ACCEL_RING_HEAD))        # 1
    p.li20(29, _ring)
    p.emit(enc_i("LD", 11, 29, 3 * 64 + 48))            # comp3 err
    p.li20(29, 0x80C0).emit(enc_i("LW", 12, 29, 0))     # -36
    p.emit(enc_i("LD", 13, 10, ACCEL_COMPLETED))        # 5
    # Start + ring-enable in one CTRL write: direct job runs,
    # then the queued descriptor drains (kick latched).
    acc_wr(p, 10, ACCEL_CTRL, 1)                        # ring off
    for j, w in enumerate([1 | (11 << 32), 0x8000, 0x8010, 0x80D4,
                           1 | (3 << 16) | (1 << 32), 0, 0, 0]):
        acc_poke(p, _ring + j * 8, w)
    acc_cache(p, _ring, 64, 0)
    acc_wr(p, 10, ACCEL_RING_TAIL, 1)                   # queued, off
    for off, v in ((INF_A, 0x8000), (INF_B, 0x8010),
                   (INF_C, 0x80D0), (INF_M, 1), (INF_K, 3),
                   (INF_N, 1), (INF_CFG, 0)):
        acc_wr(p, 10, off, v)
    acc_wr(p, 10, ACCEL_CTRL, 7)                        # irq+start+ring
    acc_settle(p)
    acc_cache(p, _ring, 64, 1)
    acc_cache(p, 0x80D0, 8, 1)
    p.emit(enc_i("LD", 14, 10, ACCEL_RING_HEAD))        # 1
    p.emit(enc_i("LD", 15, 10, ACCEL_COMPLETED))        # 7
    p.li20(29, _ring).emit(enc_i("LD", 16, 29, 48))     # comp11
    p.li20(29, 0x80D0)
    p.emit(enc_i("LW", 17, 29, 0)).emit(enc_i("LW", 18, 29, 4))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_accel_ring", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 2, 2: 2, 3: 1, 4: 0x305,
                           25: 1 | (7 << 32),
                           6: 1 | (3 << 8) | (8 << 32),
                           7: 29, 8: 77, 9: 9, 24: 1,
                           11: 1 | (1 << 8) | (10 << 32),
                           12: (-36) & MASK64, 13: 5, 14: 1, 15: 7,
                           16: 1 | (11 << 32), 17: (-36) & MASK64,
                           18: (-36) & MASK64}}))

    # 96. Both rings doorbelled back to back: engines run
    # concurrently over the shared DMA arbiter; blitter copy 4x4
    # and inference matmul both land exact, PLIC 9+10 pending.
    p = Prog()
    acc_poke(p, 0x8000, _a_word)
    acc_poke(p, 0x8010, _b_word)
    for i in range(8):
        acc_poke(p, 0x8300 + 8 * i,
                 (0xFF000000 | (i * 2 + 1)) |
                 ((0xFF000000 | (i * 2 + 2)) << 32))
    _iring, _bring = 0x8400, 0x8500
    for j, w in enumerate([1 | (21 << 32), 0x8000, 0x8010, 0x8080,
                           2 | (3 << 16) | (2 << 32) | (1 << 48)
                           | (1 << 56), 0, 0, 0]):
        acc_poke(p, _iring + j * 8, w)
    for j, w in enumerate([1 | (22 << 32), 0x8300, 0x8380,
                           4 | (4 << 16) | (4 << 32) | (4 << 48),
                           1, 0, 0, 0]):
        acc_poke(p, _bring + j * 8, w)
    acc_cache(p, 0x8000, 0x600, 0)
    lui_base(p, 10, INF_BASE)
    lui_base(p, 11, BLIT_BASE)
    lui_base(p, 12, PLIC_BASE)
    acc_wr(p, 10, ACCEL_RING_BASE, _iring)
    acc_wr(p, 10, ACCEL_RING_SIZE, 2)
    acc_wr(p, 11, ACCEL_RING_BASE, _bring)
    acc_wr(p, 11, ACCEL_RING_SIZE, 2)
    acc_wr(p, 10, ACCEL_CTRL, 5)
    acc_wr(p, 11, ACCEL_CTRL, 5)
    acc_wr(p, 10, ACCEL_RING_TAIL, 1)
    acc_wr(p, 11, ACCEL_RING_TAIL, 1)
    acc_settle(p)
    acc_cache(p, 0x8080, 16, 1)
    acc_cache(p, 0x8380, 64, 1)
    acc_cache(p, _iring, 64, 1)
    acc_cache(p, _bring, 64, 1)
    p.emit(enc_i("LD", 1, 10, ACCEL_RING_HEAD))         # 1
    p.emit(enc_i("LD", 2, 11, ACCEL_RING_HEAD))         # 1
    p.li20(29, 0x8080).emit(enc_i("LW", 3, 29, 0))      # 29
    p.li20(29, 0x8380)
    p.emit(enc_i("LW", 4, 29, 0))                       # px0
    p.emit(enc_i("LW", 5, 29, 60))                      # px15
    p.li20(29, _iring).emit(enc_i("LD", 6, 29, 48))     # comp
    p.li20(29, _bring).emit(enc_i("LD", 7, 29, 48))     # comp
    p.emit(enc_i("LD", 8, 12, PLIC_PENDING - PLIC_BASE))
    p.emit(EBREAK)
    progs.append(dict(
        name="soc_accel_concurrent", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {1: 1, 2: 1, 3: 29,
                           4: 0xFF000001 | (~0xFFFFFFFF & MASK64),
                           5: 0xFF000010 | (~0xFFFFFFFF & MASK64),
                           6: 1 | (21 << 32),
                           7: 1 | (22 << 32),
                           8: (1 << 9) | (1 << 10)}}))

    # 97. Accel MMIO faults precise + ring-config errors (no trap):
    # RO caps/head stores, reserved offsets, vector MMIO; tail >=
    # size and bad ring config error-complete via STATUS.
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(2, 160).emit(csrrw(0, "sstatus", 2))         # FS+VS
    lui_base(p, 10, INF_BASE)
    lui_base(p, 11, BLIT_BASE)
    p.emit(enc_s("SD", 5, 10, ACCEL_CAPS))              # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 1))
    p.emit(enc_s("SD", 5, 11, ACCEL_RING_HEAD))         # RO: 7
    p.emit(enc_i("ADDI", 22, 22, 2))
    p.emit(enc_i("LD", 3, 10, 0x48))                    # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 4))
    p.emit(enc_i("LD", 3, 11, 0x50))                    # undef: 5
    p.emit(enc_i("ADDI", 22, 22, 8))
    p.emit(enc_vld(1, 10, 0))                           # vector: 5
    p.emit(enc_i("ADDI", 22, 22, 16))
    acc_wr(p, 10, ACCEL_RING_SIZE, 4)
    acc_wr(p, 10, ACCEL_RING_TAIL, 4)                   # >= size
    p.emit(enc_i("LD", 4, 10, ACCEL_STATUS))            # 0x405
    p.emit(enc_i("LD", 23, 10, ACCEL_RING_TAIL))        # still 0
    acc_wr(p, 10, ACCEL_STATUS, 5)                      # W1C
    acc_wr(p, 10, ACCEL_RING_BASE, 0x8004)              # misaligned
    acc_wr(p, 10, ACCEL_CTRL, 4)                        # ring_en
    acc_wr(p, 10, ACCEL_RING_TAIL, 1)                   # doorbell
    acc_settle(p)
    p.emit(enc_i("LD", 25, 10, ACCEL_STATUS))           # 0x40d
    p.emit(enc_i("LD", 7, 10, ACCEL_RING_HEAD))         # 0
    p.emit(enc_i("LD", 8, 10, ACCEL_ERRORS))            # 2
    p.emit(enc_i("LD", 9, 11, ACCEL_CAPS))              # caps
    p.emit(EBREAK)
    emit_handler(p)
    progs.append(dict(
        name="soc_accel_faults", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {4: 0x405, 23: 0, 25: 0x40d, 7: 0, 8: 2,
                           9: ACCEL_CAPS_VALUE, 20: 6, 21: 3,
                           22: 31}}))


    # 98. Performance counters (#38): each counter must move when
    # its stall/event is forced.  Values are microarchitectural,
    # so the program reduces each to a 0/1 flag (delta > 0 for the
    # dispatch-stall counters) and there is no golden trace diff.
    # r20 icache_miss, r21 dcache_miss, r22 mispredict,
    # r23 fetch_bubble, r24 slow_busy, r25 iq_full, r26 lsq_full,
    # r27 rob_full.
    p = Prog()
    # Cold D-cache miss + a taken branch loop (first iteration
    # mispredicts: BTB cold).  Cold fetch already missed/bubbled.
    p.li20(10, 0x8000).emit(enc_i("LD", 4, 10, 0))
    p.li20(1, 0).li20(2, 10)
    p.label("perf_loop").emit(enc_i("ADDI", 1, 1, 1))
    p.branch("BLT", 1, 2, "perf_loop")
    # IQ full: DIV occupies the slow unit/commit head while 64
    # dependent ADDs pile into the 32-entry IQ.  (Flood counts
    # doubled in #39: radix-4 divider halves DIV latency.)
    p.emit(csrrs(28, "perf_iq_full"))
    emit_li(p, 1, 0x123456789ABCDEF)
    # Two queued DIVs: ADDs wait on the second, restoring the
    # pre-#39 head-block window fetch needs to fill the IQ.
    p.li20(2, 3).emit(enc_alu_r("DIV", 6, 1, 2))
    p.emit(enc_alu_r("DIV", 3, 1, 2))
    for _ in range(64):
        p.emit(enc_alu_r("ADD", 4, 3, 3))
    p.emit(csrrs(5, "perf_iq_full"))
    p.emit(enc_alu_r("SLTU", 25, 28, 5))
    # LSQ full: warm one line, then DIV head + 96 hitting loads;
    # loads execute (freeing IQ) but LSQ entries wait for commit.
    p.li20(10, 0x9000).emit(enc_i("LD", 4, 10, 0))
    p.emit(csrrs(28, "perf_lsq_full"))
    emit_li(p, 1, 0x123456789ABCDEF)
    p.li20(2, 3).emit(enc_alu_r("DIV", 3, 1, 2))
    for _ in range(96):
        p.emit(enc_i("LD", 4, 10, 0))
    p.emit(csrrs(5, "perf_lsq_full"))
    p.emit(enc_alu_r("SLTU", 26, 28, 5))
    # ROB full: eight queued DIVs block commit for ~8x the slow
    # latency (one DIV is not enough: I-cache misses throttle
    # fetch of the PREFETCH flood below ROB depth), then 160
    # PREFETCHes (no IQ entry, done at dispatch) fill the
    # 96-entry ROB behind the blocked commit.
    p.emit(csrrs(28, "perf_rob_full"))
    emit_li(p, 1, 0x123456789ABCDEF)
    p.li20(2, 3)
    for _ in range(8):
        p.emit(enc_alu_r("DIV", 3, 1, 2))
    for _ in range(160):
        p.emit(enc_i("PREFETCH", 0, 10, 0))
    p.emit(csrrs(5, "perf_rob_full"))
    p.emit(enc_alu_r("SLTU", 27, 28, 5))
    # Event counters simply nonzero by now.
    for reg, csr in ((20, "perf_icache_miss"),
                     (21, "perf_dcache_miss"),
                     (22, "perf_mispredict"),
                     (23, "perf_fetch_bubble"),
                     (24, "perf_slow_busy")):
        p.emit(csrrs(5, csr))
        p.emit(enc_alu_r("SLTU", reg, 0, 5))
    p.emit(EBREAK)
    progs.append(dict(
        name="perf_counters", words=p.build(), input=b"",
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 1, 21: 1, 22: 1, 23: 1, 24: 1,
                           25: 1, 26: 1, 27: 1}}))

    # 99. Scalar store forwarding must respect store size (seed-6
    #     FLW regression): LSQ mask was all-ones for non-VST
    #     stores, so a younger load adjacent to an uncommitted
    #     SB/SH/SW/FSW forwarded poison upper bytes of the store
    #     data register.  A DIV head blocks commit while the
    #     stores/loads execute, forcing the forwarding path.
    #     Boundary sizes 1/2/4 plus FSW, loads above and below.
    p = Prog()
    enable_fs(p)
    p.li20(10, 0x2000).emit(enc_i("LD", 4, 10, 0))     # warm line
    emit_li(p, 1, 0x1122334455667788)
    p.li20(2, 3).emit(enc_alu_r("DIV", 3, 1, 2))       # commit head
    p.emit(enc_s("SW", 1, 10, 0))
    p.emit(enc_i("LWU", 20, 10, 4))                    # above: 0
    p.emit(enc_i("LWU", 21, 10, 0))                    # exact word
    p.emit(enc_s("SB", 1, 10, 8))
    p.emit(enc_i("LBU", 22, 10, 9))                    # above: 0
    p.emit(enc_s("SH", 1, 10, 16))
    p.emit(enc_i("LHU", 23, 10, 18))                   # above: 0
    p.emit(enc_fp_mv("FMV.D.X", 1, 1))
    p.emit(enc_s("FSW", 1, 10, 24))
    p.emit(enc_i("FLW", 2, 10, 28))                    # above: +0.0f
    p.emit(enc_fp_mv("FMV.X.D", 24, 2))                # NaN-boxed 0
    p.emit(enc_s("SW", 1, 10, 32))
    p.emit(enc_i("LWU", 25, 10, 28))                   # below: 0
    p.emit(EBREAK)
    progs.append(dict(
        name="ooo_store_forward_size", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {20: 0, 21: 0x55667788, 22: 0, 23: 0,
                           24: 0xFFFFFFFF00000000, 25: 0}}))

    # 100. D-cache load-read lookahead (#40): back-to-back hitting
    #      loads (same line, different sets) behind uncommitted
    #      stores (forwarding must merge over the prefetched
    #      line), a store between loads, a miss between hits
    #      (CACHE flush invalidates one line), a mispredicted
    #      loop exit flushing speculative loads, and a trapping
    #      load with younger hitting loads behind it.  Values
    #      and the golden commit trace must be exactly as if
    #      every load had requested the read port itself; a
    #      stale lookahead grant would hang or corrupt a load.
    p = Prog()
    p.li20(10, 0x2000)
    for off, val in ((0, 0x1111111111111111), (8, 0x5555555555555555),
                     (32, 0x2222222222222222), (64, 0x3333333333333333),
                     (96, 0x4444444444444444)):
        emit_li(p, 1, val)
        p.emit(enc_s("SD", 1, 10, off))
    # DIV commit head: stores stay uncommitted while loads run.
    emit_li(p, 1, 0xA5A5A5A5A5A5A5A5)
    p.li20(2, 3).emit(enc_alu_r("DIV", 3, 1, 2))
    p.emit(enc_s("SD", 1, 10, 0))
    p.emit(enc_i("LD", 20, 10, 0))       # forwarded A5..
    p.emit(enc_i("LD", 21, 10, 32))      # 222.. different set
    p.emit(enc_s("SD", 1, 10, 32))       # store between loads
    p.emit(enc_i("LD", 22, 10, 32))      # forwarded A5..
    p.emit(enc_i("LD", 23, 10, 64))      # 333..
    p.emit(enc_i("LD", 24, 10, 8))       # 555.. same line as +0
    p.emit(enc_i("LD", 25, 10, 0))       # forwarded A5..
    # Miss between hits: flush (writeback+invalidate) the +64
    # line, then hit / miss / hit / hit back to back.
    p.li20(11, 0x2040).emit(cache_op(2, 11))
    p.emit(enc_i("LD", 26, 10, 0))       # A5.. hit
    p.emit(enc_i("LD", 27, 10, 64))      # 333.. miss, from memory
    p.emit(enc_i("LD", 28, 10, 32))      # A5.. hit
    p.emit(enc_i("LD", 29, 10, 96))      # 444.. hit
    # Mispredicted loop exit: speculative loads flush, then
    # correct-path loads must still get fresh values.
    p.li20(1, 0).li20(2, 4)
    p.label("pf_loop")
    p.emit(enc_i("LD", 30, 10, 0))
    p.emit(enc_i("LD", 31, 10, 32))
    p.emit(enc_i("LD", 30, 10, 64))
    p.emit(enc_i("ADDI", 1, 1, 1))
    p.branch("BLT", 1, 2, "pf_loop")
    p.emit(enc_i("LD", 30, 10, 96))      # 444..
    p.emit(enc_i("LD", 31, 10, 8))       # 555..
    p.emit(enc_i("LD", 26, 10, 64))      # 333..
    # Trapping load with younger hitting loads behind it; the
    # handler counts (r16), skips it, and the younger loads
    # re-execute on the correct path.
    p.li20(16, 0)
    p.li20_label(13, "pf_handler").emit(csrrw(0, "stvec", 13))
    p.emit(enc_i("LD", 14, 10, 1))       # misaligned: trap
    p.emit(enc_i("LD", 17, 10, 0))       # A5..
    p.emit(enc_i("LD", 18, 10, 32))      # A5..
    p.emit(enc_i("LD", 19, 10, 96))      # 444..
    p.emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    p.label("pf_handler")
    p.emit(enc_i("ADDI", 16, 16, 1))
    p.emit(csrrs(13, "sepc")).emit(enc_i("ADDI", 13, 13, 4))
    p.emit(csrrw(0, "sepc", 13)).emit(ERET)
    progs.append(dict(
        name="dcache_load_prefetch", words=p.build(), input=b"",
        trace_dispatch=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {16: 1, 17: 0xA5A5A5A5A5A5A5A5,
                           18: 0xA5A5A5A5A5A5A5A5,
                           19: 0x4444444444444444,
                           20: 0xA5A5A5A5A5A5A5A5,
                           21: 0x2222222222222222,
                           22: 0xA5A5A5A5A5A5A5A5,
                           23: 0x3333333333333333,
                           24: 0x5555555555555555,
                           25: 0xA5A5A5A5A5A5A5A5,
                           26: 0x3333333333333333,
                           27: 0x3333333333333333,
                           28: 0xA5A5A5A5A5A5A5A5,
                           29: 0x4444444444444444,
                           30: 0x4444444444444444,
                           31: 0x5555555555555555}}))

    # 101. Multiply on lane B (#41): independent MUL/MULH/MULHSU/
    #      MULHU/MULW pairs issue across both lanes; boundary
    #      operands (INT64_MIN x -1, INT64_MAX x 2, MULW sign
    #      extension), a dependent MUL chain, WAW pair, and DIV
    #      interleaved (div/rem stay on lane A's slow unit --
    #      a lane-B DIV would return alu_r's zero).  Golden
    #      commit trace compared.
    p = Prog()
    emit_li(p, 1, 0x8000000000000000)          # INT64_MIN
    emit_li(p, 2, 0xFFFFFFFFFFFFFFFF)          # -1
    p.emit(enc_alu_r("MUL", 20, 1, 2))        # INT64_MIN
    p.emit(enc_alu_r("MULH", 21, 1, 2))       # 0
    p.emit(enc_alu_r("MULHSU", 22, 1, 2))     # INT64_MIN
    p.emit(enc_alu_r("MULHU", 23, 1, 2))      # 0x7FFF...F
    emit_li(p, 3, 0x7FFFFFFFFFFFFFFF)          # INT64_MAX
    p.li20(4, 2)
    p.emit(enc_alu_r("MUL", 24, 3, 4))        # 0xFFFF...FE
    p.emit(enc_alu_r("MULH", 25, 3, 4))       # 0
    emit_li(p, 5, 0xFFFFFFFF80000000)
    emit_li(p, 6, 0x00000000FFFFFFFF)
    p.emit(enc_alu_r("MULW", 26, 5, 6))       # sext32(0x80000000)
    p.emit(enc_alu_r("MUL", 27, 5, 6))
    # Dependent chain + WAW: rename/wakeup across lanes.
    p.li20(7, 12345).li20(8, 6789)
    p.emit(enc_alu_r("MUL", 28, 7, 8))        # 0x4FED79D
    p.emit(enc_alu_r("MUL", 29, 28, 4))       # 2x
    p.emit(enc_alu_r("MUL", 30, 7, 8))
    p.emit(enc_alu_r("MUL", 30, 7, 4))        # WAW wins: 24690
    # DIV between MUL pairs: slow unit result, MULs around it.
    p.emit(enc_alu_r("DIV", 31, 28, 4))
    p.emit(enc_alu_r("MUL", 16, 7, 4))        # 24690
    p.emit(enc_alu_r("MUL", 17, 8, 4))        # 13578
    p.emit(enc_alu_r("REM", 18, 28, 4))       # odd: 1
    p.emit(enc_alu_r("MULW", 19, 7, 8))       # 0x4FED79D
    p.emit(EBREAK)
    progs.append(dict(
        name="mul_lane_b", words=p.build(), input=b"",
        trace_golden=True,
        expected={"halted": 1, "cause": 3,
                  "regs": {16: 24690, 17: 13578, 18: 1,
                           19: 0x4FED79D,
                           20: 0x8000000000000000, 21: 0,
                           22: 0x8000000000000000,
                           23: 0x7FFFFFFFFFFFFFFF,
                           24: 0xFFFFFFFFFFFFFFFE, 25: 0,
                           26: 0xFFFFFFFF80000000,
                           28: 0x4FED79D, 29: 0x9FDAF3A,
                           30: 24690, 31: 0x27F6BCE}}))

    return progs


# --------------------------------------------------------------------------
# Randomised safe programs, diffed against the golden model
# --------------------------------------------------------------------------

def _li64_words(rd, value):
    """li rd, value expansion (same chunking as the assembler)."""
    v = value & MASK64
    words = [enc_u("LI20", rd, (v >> 44) & 0xFFFFF)]
    for sh in (30, 16, 2):
        words.append(enc_i("SLLI", rd, rd, 14))
        chunk = (v >> sh) & 0x3FFF
        if chunk:
            words.append(enc_i("ORI", rd, rd, chunk))
    words.append(enc_i("SLLI", rd, rd, 2))
    if v & 0x3:
        words.append(enc_i("ORI", rd, rd, v & 0x3))
    return words


# Interesting scalar-FP bit patterns for seeding v registers:
# zeros, ones, pi, inf, qNaN, sNaN, min/max subnormal, max finite,
# the 1+2^-53 tie neighbour, f32-boxed values, random patterns.
_FP_SEEDS = [
    0, 1 << 63, 0x3FF0000000000000, 0xBFF0000000000000,
    0x3FF8000000000000, 0x400921FB54442D18, 0x7FF0000000000000,
    0xFFF0000000000000, 0x7FF8000000000000, 0x7FF4000000000000,
    1, 0x000FFFFFFFFFFFFF, 0x0010000000000000,
    0x7FEFFFFFFFFFFFFF, 0x3CA0000000000000,
    0xFFFFFFFF3FC00000, 0xFFFFFFFFBF800000,
    0xFFFFFFFF7F800000, 0xFFFFFFFF00000001,
]


def random_program(rng, n_instr=200):
    words = []
    # Enable FP+SIMD (sstatus.FS/VS = Initial) and seed v1..v8 with
    # interesting constants via FMV.D.X.  r28 is the seed scratch;
    # it is not in the random GPR pool below.
    words.append(enc_u("LI20", 28, 160))
    words.append(csrrw(0, "sstatus", 28))
    for vd in range(1, 9):
        seed = rng.choice(_FP_SEEDS) if rng.random() < 0.8 \
            else rng.getrandbits(64)
        words += _li64_words(28, seed)
        words.append(enc_fp_mv("FMV.D.X", vd, 28))
    for r in range(1, 16):
        words.append(enc_u("LI20", r, rng.randint(-(1 << 19), (1 << 19) - 1)
                           & 0xFFFFF))
        if rng.random() < 0.3:
            words.append(enc_i("SLLI", r, r, rng.randint(0, 63)))
    words.append(enc_u("LI20", 30, 0x10000))            # scratch base
    words.append(enc_u("LI20", 31, 0x10000))            # atomic addr reg:
    # always a valid aligned scratch address (branches may skip the
    # ADDI that updates it; JAL below links into r0, not r31)
    words.append(enc_u("LI20", 29, 0x14000))            # conflicting base:
    # same cache sets as r30's range, different tags -> evictions
    pool = list(range(0, 16)) + [29, 30]
    alu_names = list(FUNCT_ALU)
    imm_ops = ["ADDI", "ANDI", "ORI", "XORI", "SLTI", "SLTIU", "ADDIW"]
    shift_ops = ["SLLI", "SRLI", "SRAI", "SLLIW", "SRLIW", "SRAIW"]
    loads = [("LB", 1), ("LBU", 1), ("LH", 2), ("LHU", 2),
             ("LW", 4), ("LWU", 4), ("LD", 8)]
    stores = [("SB", 1), ("SH", 2), ("SW", 4), ("SD", 8)]
    branches = ["BEQ", "BNE", "BLT", "BGE", "BLTU", "BGEU"]
    fp_bin = ["FADD", "FSUB", "FMUL", "FDIV", "FMIN", "FMAX",
              "FSGNJ", "FSGNJN", "FSGNJX"]
    fp_cmp = ["FEQ", "FLT", "FLE"]
    fp_fma = ["FMADD", "FMSUB", "FNMADD", "FNMSUB"]
    fp_mv_gpr = ["FCVT.W.S", "FCVT.WU.S", "FCVT.L.S", "FCVT.LU.S",
                 "FCVT.W.D", "FCVT.WU.D", "FCVT.L.D", "FCVT.LU.D",
                 "FMV.X.W", "FMV.X.D", "FCLASS.S", "FCLASS.D"]
    fp_mv_fp = ["FCVT.S.D", "FCVT.D.S"]
    fp_from_int = ["FCVT.S.W", "FCVT.S.WU", "FCVT.S.L", "FCVT.S.LU",
                   "FCVT.D.W", "FCVT.D.WU", "FCVT.D.L", "FCVT.D.LU",
                   "FMV.W.X", "FMV.D.X"]
    rms = ["RNE", "RTZ", "RDN", "RUP", "RMM", "DYN"]
    for _ in range(n_instr):
        kind = rng.random()
        rd = rng.randint(1, 15)
        if kind < 0.30:
            name = rng.choice(alu_names)
            rs2 = 0 if name in UNARY_ALU else rng.choice(pool)
            words.append(enc_alu_r(name, rd, rng.choice(pool), rs2))
        elif kind < 0.40:
            words.append(enc_i(rng.choice(imm_ops), rd, rng.choice(pool),
                               rng.randint(-16384, 16383)))
        elif kind < 0.50:
            words.append(enc_i(rng.choice(shift_ops), rd, rng.choice(pool),
                               rng.randint(0, 63)))
        elif kind < 0.54:
            words.append(enc_u(rng.choice(["LUI", "AUIPC", "LI20"]), rd,
                               rng.randint(0, 0xFFFFF)))
        elif kind < 0.63:
            op, size = rng.choice(loads)
            off = rng.randrange(0, 4096 // size) * size
            words.append(enc_i(op, rd, rng.choice([29, 30]), off))
        elif kind < 0.66:
            op, size = rng.choice(stores)
            off = rng.randrange(0, 4096 // size) * size
            words.append(enc_s(op, rng.randint(1, 15),
                               rng.choice([29, 30]), off))
        elif kind < 0.86:
            # Scalar FP (Stage 4a): arithmetic/FMA/compare/convert/
            # move/load/store, both formats, all rounding modes.
            # Valid encodings only, FS stays enabled, fcsr rounding
            # stays RNE (flags accumulate; read back at the end).
            vd = rng.randint(0, 12)
            vs1 = rng.randint(0, 12)
            vs2 = rng.randint(0, 12)
            fmt = rng.choice("SD")
            rm = rng.choice(rms)
            sub = rng.random()
            if sub < 0.38:
                words.append(enc_fp_r(rng.choice(fp_bin), vd, vs1, vs2,
                                      fmt=fmt, rm=rm))
            elif sub < 0.46:
                words.append(enc_fp_r("FSQRT", vd, vs1, 0,
                                      fmt=fmt, rm=rm))
            elif sub < 0.56:
                words.append(enc_fp_r(rng.choice(fp_cmp), rd, vs1, vs2,
                                      fmt=fmt, rm=rm))
            elif sub < 0.68:
                words.append(enc_fp_r3(rng.choice(fp_fma), vd, vs1, vs2,
                                       rng.randint(0, 12), fmt=fmt))
            elif sub < 0.78:
                words.append(enc_fp_mv(rng.choice(fp_mv_gpr), rd, vs1,
                                       rm=rm))
            elif sub < 0.86:
                words.append(enc_fp_mv(rng.choice(fp_mv_fp), vd, vs1,
                                       rm=rm))
            elif sub < 0.93:
                words.append(enc_fp_mv(rng.choice(fp_from_int), vd,
                                       rng.choice(pool), rm=rm))
            elif sub < 0.97:
                op, size = rng.choice([("FLW", 4), ("FLD", 8)])
                off = rng.randrange(0, 4096 // size) * size
                words.append(enc_i(op, vd, rng.choice([29, 30]), off))
            else:
                op, size = rng.choice([("FSW", 4), ("FSD", 8)])
                off = rng.randrange(0, 4096 // size) * size
                words.append(enc_s(op, vs1, rng.choice([29, 30]), off))
        elif kind < 0.94:
            # SIMD (Stage 4b): lane arithmetic all widths, VDOT,
            # VFMA, shuffle, saturating/widening/narrowing,
            # broadcast/splat/shift-imm, compare-to-mask, mask
            # logic, masked VLD/VST.  Valid encodings only, FS+VS
            # stay enabled, masks k1-k3 written by compares/kmov.
            vd = rng.randint(0, 12)
            vs1 = rng.randint(0, 12)
            vs2 = rng.randint(0, 12)
            mask = rng.choice([0, 0, 0, 1, 2, 3])
            iw = rng.choice(["I8", "I16", "I32", "I64"])
            fw = rng.choice(["F32", "F64"])
            sub = rng.random()
            if sub < 0.30:
                words.append(enc_v(
                    "V_R", rng.choice(
                        ["VADD", "VSUB", "VMUL", "VMIN", "VMAX",
                         "VAND", "VOR", "VXOR", "VSLL", "VSRL",
                         "VSRA"]), vd, vs1, vs2, width=iw, mask=mask))
            elif sub < 0.42:
                words.append(enc_v(
                    "V_R", rng.choice(
                        ["VADD", "VSUB", "VMUL", "VMIN", "VMAX"]),
                    vd, vs1, vs2, width=fw, mask=mask))
            elif sub < 0.50:
                words.append(enc_v(
                    "V_R", rng.choice(["VCMP_EQ", "VCMP_LT"]),
                    rng.randint(1, 3), vs1, vs2,
                    width=rng.choice([iw, fw]), mask=mask))
            elif sub < 0.58:
                words.append(enc_v("V_R", "VDOT", vd, vs1, vs2,
                                   width="I32", mask=mask))
            elif sub < 0.64:
                words.append(enc_v("V_R", "VFMA", vd, vs1, vs2,
                                   width=fw, mask=mask))
            elif sub < 0.68:
                words.append(enc_v("V_R", "VSHUFFLE", vd, vs1, vs2,
                                   width="I8", mask=mask))
            elif sub < 0.78:
                name = rng.choice(
                    ["VADD_SAT", "VSUB_SAT", "VMUL_WIDE", "VQMOVN",
                     "VDOT_U8S8", "VABS", "VNOT", "VINTERLEAVE",
                     "VDEINTERLEAVE"])
                width = {"VMUL_WIDE": rng.choice(["I8", "I16"]),
                         "VQMOVN": "I8", "VDOT_U8S8": "I32"}.get(
                             name, rng.choice([iw, fw])
                             if name in ("VABS", "VNOT",
                                         "VINTERLEAVE",
                                         "VDEINTERLEAVE") else iw)
                src2 = 0 if name in ("VABS", "VNOT",
                                     "VDEINTERLEAVE") else vs2
                words.append(enc_v("V_R2", name, vd, vs1, src2,
                                   width=width, mask=mask))
            elif sub < 0.84:
                kind_b = rng.choice(["GPR", "FP", "ELEM"])
                src = rng.choice(pool) if kind_b == "GPR" else vs1
                words.append(enc_vbcast(
                    vd, src, kind=kind_b,
                    width=rng.choice([iw, fw]), mask=mask,
                    index=rng.randint(0, 15)))
            elif sub < 0.88:
                if rng.random() < 0.5:
                    words.append(enc_vi("VSPLAT", vd, 0,
                                        rng.randint(-16, 15),
                                        width=iw, mask=mask))
                else:
                    words.append(enc_vi(
                        rng.choice(["VSLL_I", "VSRL_I", "VSRA_I"]),
                        vd, vs1, rng.randint(0, 31),
                        width=iw, mask=mask))
            elif sub < 0.92:
                name = rng.choice(["KAND", "KOR", "KXOR", "KNOT",
                                   "KMOV_K_X", "KMOV_X_K"])
                if name == "KMOV_X_K":
                    words.append(enc_k(name, rd, rng.randint(0, 3)))
                elif name == "KMOV_K_X":
                    words.append(enc_k(name, rng.randint(1, 3),
                                       rng.choice(pool)))
                elif name == "KNOT":
                    words.append(enc_k(name, rng.randint(1, 3),
                                       rng.randint(0, 3)))
                else:
                    words.append(enc_k(name, rng.randint(1, 3),
                                       rng.randint(0, 3),
                                       rng.randint(0, 3)))
            elif sub < 0.96:
                off = rng.randrange(0, 4096 // 16) * 16
                words.append(enc_vld(vd, rng.choice([29, 30]), off,
                                     mask=mask))
            else:
                off = rng.randrange(0, 4096 // 16) * 16
                words.append(enc_vst(vs1, rng.choice([29, 30]), off,
                                     mask=mask))
        elif kind < 0.96:
            words.append(enc_b(rng.choice(branches), rng.randint(0, 15),
                               rng.randint(0, 15), rng.choice([8, 12, 16])))
        elif kind < 0.965:
            words.append(enc_j(0, rng.choice([8, 12, 16])))
        elif kind < 0.995:
            # Atomics (DECISIONS #21): address materialised in r31
            # (not a random-pool/base register), LR/SC/AMO .W/.D
            # with random aq/rl.  Plain stores/loads above hit the
            # same lines, so reservation loss occurs naturally.
            off = rng.randrange(0, 4096 // 8) * 8
            words.append(enc_i("ADDI", 31, rng.choice([29, 30]), off))
            size = rng.choice("WD")
            aq, rl = rng.random() < 0.5, rng.random() < 0.5
            sub = rng.random()
            if sub < 0.3:
                words.append(enc_atomic("LR", rd, 31, size=size,
                                        aq=aq, rl=rl))
            elif sub < 0.6:
                words.append(enc_atomic("SC", rd, 31,
                                        rng.randint(1, 15),
                                        size=size, aq=aq, rl=rl))
            else:
                words.append(enc_amo(rng.choice(list(FUNCT_AMO)),
                                     rd, 31, rng.randint(1, 15),
                                     size=size, aq=aq, rl=rl))
        elif kind < 0.997:
            # CACHE clean/flush of a scratch line: architectural NOP in
            # the golden model, must be data-preserving in RTL.
            # (Invalidate of a dirty line is deliberately not randomised:
            # it discards data by design, so the flat model cannot
            # predict it.  It is covered by directed test 12.)
            words.append(cache_op(rng.choice([0, 2]),
                                  rng.choice([29, 30])))
        else:
            words.append(FENCE_I)
    words += [NOP] * 8
    # Read back accumulated FP flags, one FP register and a mask
    # register so the final GPR comparison covers fcsr/k state as
    # well as the trace.
    words.append(csrrs(15, "fcsr"))
    words.append(enc_fp_mv("FMV.X.D", 14, 3))
    words.append(enc_k("KMOV_X_K", 13, 1))
    words.append(EBREAK)
    return words


def random_paging_program(rng, n_instr=120):
    """Randomised paging program (Stage 5): identity code/handler,
    alias scratch pages (RW, RO, global, A=0, X-only, invalid),
    1 GiB superpage alias, deliberate page faults to a handler that
    fixes the A bit and retries or skips the faulting instruction.
    Diffed commit-trace-exact against the golden model with trap
    dispatch on.  Handler clobbers r6/r20/r21/r24/r31 only."""
    p = Prog()
    p.li20_label(1, "handler").emit(csrrw(0, "stvec", 1))
    p.li20(28, 160).emit(csrrw(0, "sstatus", 28))       # FS+VS
    emit_pt_setup(p, {
        0: pte_word(0x10000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        1: pte_word(0x11000, PTE_V | PTE_R | PTE_W | PTE_A | PTE_D),
        2: pte_word(0x12000, PTE_V | PTE_R | PTE_A),    # RO
        3: pte_word(0x13000, PTE_V | PTE_R | PTE_W | PTE_G
                    | PTE_A | PTE_D),
        5: pte_word(0x15000, PTE_V | PTE_R | PTE_W | PTE_D),  # A=0
        6: pte_word(0x16000, PTE_V | PTE_X | PTE_A),    # X-only
    }, root_extra={2: pte_word(0, PTE_V | PTE_R | PTE_W | PTE_X
                               | PTE_A | PTE_D)})
    emit_enable_paging(p)
    p.li20(28, 160).emit(csrrw(0, "sstatus", 28))       # FS+VS
    emit_li(p, 29, ALIAS)                               # scratch A
    emit_li(p, 30, ALIAS + 0x1000)                      # scratch B
    emit_li(p, 27, 0x80010000)                          # superpage alias
    emit_li(p, 26, ALIAS + 0x5000)                      # A=0 page
    emit_li(p, 23, ALIAS + 0x4000)                      # invalid page
    emit_li(p, 22, ALIAS + 0x2000)                      # RO page
    for r in range(1, 16):
        p.li20(r, rng.randint(-1000, 1000))
    alu_names = list(FUNCT_ALU)
    loads = [("LB", 1), ("LBU", 1), ("LH", 2), ("LHU", 2),
             ("LW", 4), ("LWU", 4), ("LD", 8)]
    stores = [("SB", 1), ("SH", 2), ("SW", 4), ("SD", 8)]
    bases = [29, 30, 27]
    for _ in range(n_instr):
        kind = rng.random()
        rd = rng.randint(1, 15)
        if kind < 0.30:
            name = rng.choice(alu_names)
            rs2 = 0 if name in UNARY_ALU else rng.randint(1, 15)
            p.emit(enc_alu_r(name, rd, rng.randint(1, 15), rs2))
        elif kind < 0.45:
            p.emit(enc_i(rng.choice(
                ["ADDI", "ANDI", "ORI", "XORI", "SLTI", "SLTIU"]),
                rd, rng.randint(1, 15), rng.randint(-100, 100)))
        elif kind < 0.56:
            op, size = rng.choice(loads)
            off = rng.randrange(0, 512 // size) * size
            p.emit(enc_i(op, rd, rng.choice(bases + [26]), off))
        elif kind < 0.77:
            op, size = rng.choice(stores)
            off = rng.randrange(0, 512 // size) * size
            p.emit(enc_s(op, rng.randint(1, 15),
                         rng.choice(bases + [26]), off))
        elif kind < 0.82:
            # Deliberate faults: invalid load, RO store.
            if rng.random() < 0.5:
                p.emit(enc_i("LD", rd, 23, 0))
            else:
                p.emit(enc_s("SD", rd, 22, 0))
        elif kind < 0.87:
            p.emit(enc_b(rng.choice(["BEQ", "BNE", "BLT", "BGE"]),
                         rng.randint(1, 15), rng.randint(1, 15),
                         rng.choice([8, 12, 16])))
        elif kind < 0.91:
            off = rng.randrange(0, 512 // 16) * 16
            if rng.random() < 0.5:
                p.emit(enc_vld(rng.randint(0, 7), rng.choice(bases), off))
            else:
                p.emit(enc_vst(rng.randint(0, 7), rng.choice(bases), off))
        elif kind < 0.95:
            off = rng.randrange(0, 512 // 8) * 8
            if rng.random() < 0.5:
                p.emit(enc_i("FLD", rng.randint(0, 7),
                             rng.choice(bases), off))
            else:
                p.emit(enc_s("FSD", rng.randint(0, 7),
                             rng.choice(bases), off))
        elif kind < 0.98:
            # Atomics via alias/RO/A=0 pages (DECISIONS #21) on a
            # base register directly (no setup instruction for a
            # branch to skip); faults skip via the handler.
            base = rng.choice(bases + [22, 26])
            size = rng.choice("WD")
            aq, rl = rng.random() < 0.5, rng.random() < 0.5
            sub = rng.random()
            if sub < 0.3:
                p.emit(enc_atomic("LR", rd, base, size=size,
                                  aq=aq, rl=rl))
            elif sub < 0.6:
                p.emit(enc_atomic("SC", rd, base, rng.randint(1, 15),
                                  size=size, aq=aq, rl=rl))
            else:
                p.emit(enc_amo(rng.choice(list(FUNCT_AMO)), rd, base,
                               rng.randint(1, 15), size=size,
                               aq=aq, rl=rl))
        elif kind < 0.99:
            p.emit(cache_op(rng.choice([0, 2]), rng.choice(bases)))
        else:
            p.emit(SFENCE_VMA)
    p.emit(EBREAK)
    p.label("handler")
    p.emit(csrrs(21, "scause")).emit(csrrs(24, "stval"))
    p.emit(enc_i("ADDI", 20, 20, 1))
    p.li20(6, 3).branch("BEQ", 21, 6, "halt")
    emit_li(p, 31, ALIAS + 0x5000)
    p.branch("BNE", 24, 31, "skip")
    emit_li(p, 31, PT_L0 + 5 * 8)
    p.emit(enc_i("LD", 6, 31, 0)).emit(enc_i("ORI", 6, 6, PTE_A))
    p.emit(enc_s("SD", 6, 31, 0)).emit(ERET)            # A fix + retry
    p.label("skip")
    p.emit(csrrs(6, "sepc")).emit(enc_i("ADDI", 6, 6, 4))
    p.emit(csrrw(0, "sepc", 6)).emit(ERET)
    p.label("halt").emit(csrrw(0, "stvec", 0)).emit(EBREAK)
    return p.build()


def random_soc_program(rng, n_instr=120, ram_size=262144):
    """Randomised Stage 6a/6b SoC program (DECISIONS #17/#19):
    GPIO, PLIC priority/enable/threshold/claim/complete (sources
    1-3), timer compare/msip registers, boot-ROM header, SD
    registers/buffer/commands, sip -- diffed commit-trace-exact
    against the golden model.  Deliberately deterministic: no mtime
    reads (timing-dependent), no UART RX consumption, interrupts
    never taken (pending bits are read via sip/PLIC pending),
    mtimecmp[0] only ever 0 or ~0 outside SD settles so ST pending
    is exact, and every SD command is followed by a timer/WFI
    settle (emit_sd_settle) so BUSY is never observed and the
    next access always sees the completed DONE/ERROR state."""
    p = Prog()
    # Bases: r26 SD, r28 GPIO, r29 PLIC, r30 TIMER, r31 BOOTROM,
    # r27 scratch.
    for rd, base in ((20, AUDIO_BASE), (22, ETH_BASE), (23, DISP_BASE),
                     (24, DDR_BASE), (25, PS2_BASE),
                     (26, SD_BASE),
                     (28, GPIO_BASE), (29, PLIC_BASE),
                     (30, TIMER_BASE), (31, BOOTROM_BASE)):
        p.emit(enc_u("LUI", rd, base >> 12))
    p.li20(27, 0x10000)
    emit_li(p, 18, ETH_TX_BUF)
    emit_li(p, 19, ETH_RX_BUF)
    emit_li(p, 21, AUDIO_BUF)
    for r in range(1, 16):
        p.li20(r, rng.randint(-1000, 1000))
    for _ in range(80):      # PS/2 injection (1 byte/cycle) settles
        p.emit(NOP)
    gpio_rw = [GPIO_OUT, GPIO_OE, GPIO_IRQ_MASK]
    gpio_ro = [GPIO_IN, GPIO_IRQ_STATUS]
    for _ in range(n_instr):
        kind = rng.random()
        rd = rng.randint(1, 15)
        if kind < 0.13:                       # GPIO write + readback
            reg = rng.choice(gpio_rw + [GPIO_OUT_SET, GPIO_OUT_CLEAR])
            p.li20(16, rng.randint(0, 0xFF))
            op = rng.choice(["SB", "SH", "SW", "SD"])
            p.emit(enc_s(op, 16, 28, reg - GPIO_BASE))
            p.emit(enc_i("LD", rd, 28,
                         rng.choice(gpio_rw + gpio_ro) - GPIO_BASE))
        elif kind < 0.29:                     # PLIC config
            sub = rng.random()
            if sub < 0.4:
                src = rng.randint(1, 10)
                p.li20(16, rng.randint(0, 7))
                p.emit(enc_s("SD", 16, 29,
                             PLIC_PRIORITY[src] - PLIC_BASE))
            elif sub < 0.7:
                ctx = rng.randint(0, 1)
                p.li20(16, rng.randint(0, 0b11111111110))
                p.emit(enc_s("SD", 16, 29, PLIC_ENABLE[ctx] - PLIC_BASE))
            else:
                ctx = rng.randint(0, 1)
                p.li20(16, rng.randint(0, 7))
                p.emit(enc_s("SD", 16, 29,
                             PLIC_THRESHOLD[ctx] - PLIC_BASE))
            p.emit(enc_i("LD", rd, 29, PLIC_PENDING - PLIC_BASE))
        elif kind < 0.44:                     # PLIC claim/complete
            ctx = rng.randint(0, 1)
            p.emit(enc_i("LD", rd, 29, PLIC_CLAIM[ctx] - PLIC_BASE))
            if rng.random() < 0.7:
                # Complete the claimed ID (or a random one: ignored
                # unless this context holds it).
                src_reg = rd if rng.random() < 0.8 else 16
                if src_reg == 16:
                    p.li20(16, rng.randint(0, 8))
                p.emit(enc_s("SD", src_reg, 29,
                             PLIC_CLAIM[ctx] - PLIC_BASE))
        elif kind < 0.51:                     # timer registers
            sub = rng.random()
            if sub < 0.35:
                hart = rng.randint(0, 3)
                p.li20(16, rng.randint(0, 1))
                p.emit(enc_s("SD", 16, 30, MSIP[hart] - TIMER_BASE))
                p.emit(enc_i("LD", rd, 30, MSIP[hart] - TIMER_BASE))
            elif sub < 0.7:
                hart = rng.randint(1, 3)
                emit_li(p, 16, rng.getrandbits(rng.choice([8, 32, 64])))
                p.emit(enc_s("SD", 16, 30, MTIMECMP[hart] - TIMER_BASE))
                p.emit(enc_i("LD", rd, 30, MTIMECMP[hart] - TIMER_BASE))
            elif sub < 0.85:
                # mtimecmp[0]: only expired/never, exact ST pending.
                p.li20(16, rng.choice([0, -1]))
                p.emit(enc_s("SD", 16, 30, MTIMECMP[0] - TIMER_BASE))
                p.emit(csrrs(rd, "sip"))
            else:
                p.emit(enc_i("LD", rd, 30, MTIME_FREQ - TIMER_BASE))
        elif kind < 0.62:                     # boot-ROM / DDR discovery
            if rng.random() < 0.5:
                p.emit(enc_i("LD", rd, 31, rng.choice(
                    [0, 8, 0x10, 0x18, 0x20, 0x28, 0x30, 0x38, 0x40,
                     0x48, 0x50, 0x58, 0x60, 0x68, 0x70, 0x78, 0x80,
                     0x88, 0x100])))
            else:
                p.emit(enc_i("LD", rd, 24, rng.choice(
                    [DDR_STATUS, DDR_SIZE, DDR_RAM_BASE]) - DDR_BASE))
        elif kind < 0.61:                     # display config (#25)
            # Never enable (vsync timing is not trace-exact); config
            # writes + status/count/hash/caps reads are exact, and
            # STATUS.valid tracks the shadow mode vs RAM size.
            sub = rng.random()
            if sub < 0.55:
                reg, vals = rng.choice([
                    (DISP_FB_BASE, [0x30000, 0x1000000, 0x30004,
                                    0x0FFFFFF8, 0]),
                    (DISP_WIDTH, [16, 64, 1280, 1920, 1921, 0]),
                    (DISP_HEIGHT, [16, 48, 720, 1200, 1201]),
                    (DISP_STRIDE, [64, 256, 288, 5120, 16384, 16392]),
                    (DISP_FORMAT, [0, 1, 2]),
                    (DISP_PERIOD, [0, 500, 12288])])
                emit_li(p, 16, rng.choice(vals))
                p.emit(enc_s("SD", 16, 23, reg - DISP_BASE))
            elif sub < 0.75:
                p.li20(16, rng.choice([0, 2]))   # irq bit only
                p.emit(enc_s("SD", 16, 23, DISP_CTRL - DISP_BASE))
            elif sub < 0.85:
                p.li20(16, rng.choice([0, 2, 8, 10]))  # W1C
                p.emit(enc_s("SD", 16, 23, DISP_STATUS - DISP_BASE))
            p.emit(enc_i("LD", rd, 23, rng.choice(
                [DISP_CTRL, DISP_STATUS, DISP_WIDTH, DISP_HEIGHT,
                 DISP_STRIDE, DISP_FORMAT, DISP_PERIOD,
                 DISP_FRAME_COUNT, DISP_FRAME_HASH, DISP_CAPS])
                - DISP_BASE))
        elif kind < 0.72:                     # Ethernet regs (#27)
            # No TX_GO / peer traffic: TX streaming timing is not
            # trace-exact (SD BUSY contract); config/status/counters
            # and both packet windows are exact with no frame in
            # flight.  CTRL toggles are safe (nothing to drop).
            sub = rng.random()
            if sub < 0.25:
                reg, vals = rng.choice([
                    (ETH_CTRL, [0, 1, 2, 3]),
                    (ETH_IRQ_ENABLE, [0, 1, 2, 4, 7]),
                    (ETH_TX_LEN, [0, 13, 14, 60, 1514, 1515]),
                    (ETH_MAC_LO, [0x00346602, 0x44332211, 0]),
                    (ETH_MAC_HI, [0x0100, 0x6655, 0])])
                emit_li(p, 16, rng.choice(vals))
                p.emit(enc_s(rng.choice(["SB", "SH", "SW", "SD"]),
                             16, 22, reg - ETH_BASE))
            elif sub < 0.4:
                p.li20(16, rng.choice([0, 8, 16, 24]))
                p.emit(enc_s("SD", 16, 22, ETH_STATUS - ETH_BASE))
            elif sub < 0.5:
                p.li20(16, rng.randint(0, 1))
                p.emit(enc_s("SD", 16, 22, ETH_RX_ACK - ETH_BASE))
            elif sub < 0.75:                  # TX window write/read
                off = rng.randrange(0, 2048 // 8) * 8
                emit_li(p, 16, rng.getrandbits(64))
                p.emit(enc_s("SD", 16, 18, off))
                p.emit(enc_i("LD", rd, 18,
                             rng.randrange(0, 2048 // 8) * 8))
            elif sub < 0.85:                  # RX window read (zeros)
                p.emit(enc_i("LD", rd, 19,
                             rng.randrange(0, 2048 // 8) * 8))
            if sub >= 0.75 or rng.random() < 0.7:
                p.emit(enc_i("LD", rd, 22, rng.choice(
                    [ETH_CTRL, ETH_STATUS, ETH_IRQ_ENABLE, ETH_MAC_LO,
                     ETH_MAC_HI, ETH_TX_LEN, ETH_RX_LEN, ETH_LINK,
                     ETH_CAPS, ETH_TX_FRAMES, ETH_RX_FRAMES,
                     ETH_TX_ERRORS, ETH_RX_ERRORS, ETH_RX_FILTERED,
                     ETH_RX_OVERFLOW]) - ETH_BASE))
        elif kind < 0.71:                     # audio regs (#28)
            # Never start (streaming timing is not trace-exact, SD
            # BUSY contract): config/commit/flush/W1C/window and
            # level/head/tail/counters are exact while stopped,
            # incl. overcommit error + PLIC source 8 pending.
            sub = rng.random()
            if sub < 0.30:
                reg, vals = rng.choice([
                    (AUDIO_RATE, [48000, 44100, 12345, 8000, 96000]),
                    (AUDIO_FORMAT, [0, 1, 2, 3, 4]),
                    (AUDIO_TOTAL, [0, 16, 1000]),
                    (AUDIO_WATERMARK, [0, 2, 64, 512, 513]),
                    (AUDIO_IRQ_ENABLE, [0, 1, 2, 4, 8, 15])])
                emit_li(p, 16, rng.choice(vals))
                p.emit(enc_s(rng.choice(["SB", "SH", "SW", "SD"]),
                             16, 20, reg - AUDIO_BASE))
            elif sub < 0.45:
                p.li20(16, rng.choice([0, 1, 4, 16, 512, 513, 2048]))
                p.emit(enc_s("SD", 16, 20, AUDIO_COMMIT - AUDIO_BASE))
            elif sub < 0.55:
                p.li20(16, rng.choice([0, 2]))   # stop / flush only
                p.emit(enc_s("SD", 16, 20, AUDIO_CTRL - AUDIO_BASE))
            elif sub < 0.65:
                p.li20(16, rng.choice([0, 4, 8, 16, 28]))  # W1C
                p.emit(enc_s("SD", 16, 20, AUDIO_STATUS - AUDIO_BASE))
            elif sub < 0.85:                  # window write/read
                off = rng.randrange(0, 2048 // 8) * 8
                emit_li(p, 16, rng.getrandbits(64))
                p.emit(enc_s("SD", 16, 21, off))
                p.emit(enc_i("LD", rd, 21,
                             rng.randrange(0, 2048 // 8) * 8))
            if sub >= 0.85 or rng.random() < 0.7:
                p.emit(enc_i("LD", rd, 20, rng.choice(
                    [AUDIO_CTRL, AUDIO_STATUS, AUDIO_IRQ_ENABLE,
                     AUDIO_RATE, AUDIO_FORMAT, AUDIO_TOTAL,
                     AUDIO_LEVEL, AUDIO_WATERMARK, AUDIO_CAPS,
                     AUDIO_PLAYED, AUDIO_UNDERRUNS, AUDIO_ERRORS,
                     AUDIO_HEAD, AUDIO_TAIL]) - AUDIO_BASE))
        elif kind < 0.735:                    # accel regs (#35)
            # Config only: never start, never ring_enable, so no
            # DMA job runs and every read is exact (tail writes
            # store or reject, head stays 0, counters exact).
            dev = rng.choice([INF_BASE, BLIT_BASE])
            p.emit(enc_u("LUI", 17, dev >> 12))
            sub = rng.random()
            if sub < 0.35:
                off = rng.choice([0x10, 0x18, 0x20, 0x28, 0x30,
                                  0x38, 0x40]
                                 + ([0x48] if dev == BLIT_BASE
                                    else []))
                emit_li(p, 16, rng.choice(
                    [0, 1, 2, 3, 16, 0x8000, 0x12345678]))
                p.emit(enc_s(rng.choice(["SB", "SH", "SW", "SD"]),
                             16, 17, off))
            elif sub < 0.5:
                p.li20(16, rng.choice([0, 1]))  # irq_en only
                p.emit(enc_s("SD", 16, 17, ACCEL_CTRL))
            elif sub < 0.6:
                p.li20(16, rng.choice([0, 1, 4, 5]))  # W1C
                p.emit(enc_s("SD", 16, 17, ACCEL_STATUS))
            elif sub < 0.8:
                off, vals = rng.choice([
                    (ACCEL_RING_BASE, [0, 0x8000, 0x8004]),
                    (ACCEL_RING_SIZE, [0, 2, 3, 4, 256, 512]),
                    (ACCEL_RING_TAIL, [0, 1, 2, 4, 255])])
                emit_li(p, 16, rng.choice(vals))
                p.emit(enc_s("SD", 16, 17, off))
            p.emit(enc_i("LD", rd, 17, rng.choice(
                [ACCEL_CTRL, ACCEL_STATUS, 0x10, 0x28, ACCEL_CAPS,
                 ACCEL_RING_BASE, ACCEL_RING_SIZE, ACCEL_RING_HEAD,
                 ACCEL_RING_TAIL, ACCEL_COMPLETED, ACCEL_ERRORS])))
        elif kind < 0.74:                     # ALU / RAM scratch
            if rng.random() < 0.5:
                name = rng.choice(list(FUNCT_ALU))
                p.emit(enc_alu_r(name, rd, rng.randint(1, 15),
                                 0 if name in UNARY_ALU
                                 else rng.randint(1, 15)))
            elif ram_size > 262144 and rng.random() < 0.5:
                # High-RAM scratch (#24): heap/stack/top regions.
                addr = rng.choice([0x200000, 0x3F0000 - 64,
                                   ram_size - 64,
                                   rng.randrange(0x100000,
                                                 ram_size - 64, 8)])
                emit_li(p, 17, addr)
                off = rng.randrange(0, 64 // 8) * 8
                p.emit(enc_s("SD", rng.randint(1, 15), 17, off))
                p.emit(enc_i("LD", rd, 17, off))
            else:
                off = rng.randrange(0, 512 // 8) * 8
                p.emit(enc_s("SD", rng.randint(1, 15), 27, off))
                p.emit(enc_i("LD", rd, 27, off))
        elif kind < 0.77:                     # sip / pending snapshot
            p.emit(csrrs(rd, "sip"))
        elif kind < 0.83:                     # PS/2 ports (6c)
            port = rng.choice(PS2_PORTS)
            off = port["data"] - PS2_BASE
            sub = rng.random()
            if sub < 0.4:
                p.emit(enc_i("LBU", rd, 25, off))
                p.emit(enc_i("LD", rng.randint(1, 15), 25, off + 0x10))
            elif sub < 0.6:
                p.emit(enc_i("LD", rd, 25, off + 8))
            elif sub < 0.75:
                p.li20(16, rng.randint(0, 1))
                p.emit(enc_s("SD", 16, 25, off + 0x18))
                p.emit(enc_i("LD", rd, 29, PLIC_PENDING - PLIC_BASE))
            elif sub < 0.9:
                p.li20(16, rng.randint(0, 0xFF))
                p.emit(enc_s("SB", 16, 25, off))
            else:
                p.li20(16, rng.choice([0, 4]))
                p.emit(enc_s("SD", 16, 25, off + 8))   # W1C overflow
                p.emit(enc_i("LD", rd, 25, off + 8))
        elif kind < 0.91:                     # SD regs / buffer window
            sub = rng.random()
            if sub < 0.35:                    # buffer word write/read
                off = rng.randrange(0, 512 // 8) * 8
                emit_li(p, 16, rng.getrandbits(64))
                p.emit(enc_s("SD", 16, 26, SD_BUFFER - SD_BASE + off))
                p.emit(enc_i("LD", rd, 26,
                             SD_BUFFER - SD_BASE
                             + rng.randrange(0, 512 // 8) * 8))
            elif sub < 0.55:                  # buffer byte write/read
                off = rng.randrange(0, 512)
                p.li20(16, rng.randint(0, 0xFF))
                p.emit(enc_s("SB", 16, 26, SD_BUFFER - SD_BASE + off))
                p.emit(enc_i("LBU", rd, 26,
                             SD_BUFFER - SD_BASE
                             + rng.randrange(0, 512)))
            elif sub < 0.70:                  # LBA write/readback
                p.li20(16, rng.choice([rng.randint(0, 7), 1024,
                                       2000, 0x12345678]))
                p.emit(enc_s(rng.choice(["SB", "SH", "SW", "SD"]),
                             16, 26, SD_LBA - SD_BASE))
                p.emit(enc_i("LD", rd, 26, SD_LBA - SD_BASE))
            elif sub < 0.85:                  # irq_enable + status
                p.li20(16, rng.randint(0, 1))
                p.emit(enc_s("SD", 16, 26, SD_IRQ_ENABLE - SD_BASE))
                p.emit(enc_i("LD", rd, 26, SD_STATUS - SD_BASE))
            else:                             # W1C / capacity / clk_div
                p.li20(16, rng.choice([0, 2, 4, 6]))
                p.emit(enc_s("SD", 16, 26, SD_STATUS - SD_BASE))
                p.emit(enc_i("LD", rd, 26,
                             rng.choice([SD_STATUS, SD_CAPACITY,
                                         SD_CLK_DIV]) - SD_BASE))
        elif kind < 0.97:                     # SD command + settle
            cmd = rng.choice([1, 2, 2, 3, 3, 0, 7])
            if cmd in (2, 3):
                p.li20(16, rng.choice([rng.randint(0, 7),
                                       rng.randint(0, 7), 1024, 2000]))
                p.emit(enc_s("SD", 16, 26, SD_LBA - SD_BASE))
            p.li20(16, cmd)
            p.emit(enc_s("SD", 16, 26, SD_CONTROL - SD_BASE))
            emit_sd_settle(p)
            p.emit(enc_i("LD", rd, 26, SD_STATUS - SD_BASE))
            if rng.random() < 0.5:
                p.emit(enc_i("LD", rng.randint(1, 15), 26,
                             SD_BUFFER - SD_BASE
                             + rng.randrange(0, 512 // 8) * 8))
        else:                                 # forward branch skip
            p.emit(enc_b(rng.choice(["BEQ", "BNE", "BLT", "BGE"]),
                         rng.randint(1, 15), rng.randint(1, 15),
                         rng.choice([8, 12])))
            p.emit(enc_i("ADDI", rd, rd, 1))
            p.emit(NOP)
    p.emit(enc_i("LD", 13, 26, SD_STATUS - SD_BASE))
    p.emit(enc_i("LD", 14, 29, PLIC_PENDING - PLIC_BASE))
    p.emit(enc_i("LD", 15, 28, GPIO_OUT - GPIO_BASE))
    p.emit(EBREAK)
    return p.build()


def golden_trace(words, dispatch=False, uart_in=b"", gpio_in=0,
                 sd_present=True, sd_blocks=1024,
                 ps2_kbd=b"", ps2_mouse=b"", mem_size=262144,
                 boot=False, sd_card=None, step_limit=1000000,
                 eth_rx_frames=(), eth_link_up=True):
    """Step the golden model, returning the full commit trace
    [(pc, rd, value), ...] with rd=-1 for non-writing instructions,
    in the same convention the RTL trace file uses.  With dispatch,
    traps vector to the handler (paging programs); a dispatched
    trap is not a commit, so it adds no trace entry."""
    cpu = F64(mem_size=mem_size, dispatch_traps=dispatch,
              uart_in=uart_in, gpio_in=gpio_in,
              sd_present=sd_present, sd_blocks=sd_blocks,
              sd_card=sd_card,
              ps2_kbd_in=ps2_kbd, ps2_mouse_in=ps2_mouse,
              eth_rx_frames=eth_rx_frames, eth_link_up=eth_link_up)
    cpu.load_program(words)
    if boot:
        cpu.pc = BOOTROM_BASE       # reset vector (#26)
    trace = []
    for _ in range(step_limit):
        pc = cpu.pc
        before = len(cpu.trace)
        traps_before = cpu.trap_count
        try:
            cpu.step()
        except Trap:
            break
        if cpu.trap_count != traps_before:
            continue                    # trap entry: no commit
        if len(cpu.trace) > before:
            trace.append(cpu.trace[-1])
        else:
            trace.append((pc, -1, 0))
    return cpu, trace


def trace_errors(rtl_trace, gold_trace):
    if rtl_trace == gold_trace:
        return []
    errors = [f"commit trace: rtl {len(rtl_trace)} entries, "
              f"golden {len(gold_trace)} entries"]
    for i, (a, b) in enumerate(zip(rtl_trace, gold_trace)):
        if a != b:
            errors.append(f"first divergence at commit {i}: "
                          f"rtl pc={a[0]:#x} rd={a[1]} val={a[2]:#018x}, "
                          f"golden pc={b[0]:#x} rd={b[1]} val={b[2]:#018x}")
            break
    return errors


def run_self_test(n_random=24, n_instr=200, n_paging=8, n_soc=8,
                  only=None):
    ghdl = Ghdl()
    failures = 0

    tests_dir = ROOT / "rtl" / "tests"
    tests_dir.mkdir(exist_ok=True)
    directed = directed_programs()
    if only:
        directed = [p for p in directed if only in p['name']]
    for prog in directed:
        (tests_dir / f"{prog['name']}.hex").write_text(
            "".join(f"{w:08x}\n" for w in prog["words"]))
        (tests_dir / f"{prog['name']}.input.hex").write_text(
            "".join(f"{b:02x}\n" for b in prog["input"]))
        (tests_dir / f"{prog['name']}.expected.json").write_text(
            json.dumps(prog["expected"], indent=2) + "\n")
        generics = dict(prog.get("generics") or {})
        if prog.get("boot"):
            generics["RESET_PC"] = BOOTROM_BASE
        result = ghdl.run(prog["words"], prog["input"],
                          max_cycles=prog.get("max_cycles", 100000),
                          generics=generics,
                          ps2_kbd=prog.get("ps2_kbd", b""),
                          ps2_mouse=prog.get("ps2_mouse", b""),
                          sd_card=prog.get("sd_card", b""),
                          eth_rx_frames=prog.get("eth_rx_frames", ()))
        errors = check_expected(result, prog["expected"])
        if prog.get("trace_golden") or prog.get("trace_dispatch"):
            cpu, gold = golden_trace(
                prog["words"], dispatch=bool(prog.get("trace_dispatch")),
                uart_in=prog["input"],
                gpio_in=(prog.get("generics") or {}).get("GPIO_IN", 0),
                sd_present=bool((prog.get("generics") or {})
                                .get("SD_PRESENT", 1)),
                sd_blocks=(prog.get("generics") or {})
                .get("SD_BLOCKS", 1024),
                ps2_kbd=prog.get("ps2_kbd", b""),
                ps2_mouse=prog.get("ps2_mouse", b""),
                mem_size=prog.get("mem_size", 262144),
                boot=bool(prog.get("boot")),
                sd_card=prog.get("sd_card"),
                step_limit=(len(result["trace"])
                            if prog.get("trace_prefix") else 1000000),
                eth_rx_frames=prog.get("eth_rx_frames", ()),
                eth_link_up=bool((prog.get("generics") or {})
                                 .get("ETH_LINK_UP", 1)))
            errors += trace_errors(result["trace"], gold)
            if result["audio_tx"] != bytes(cpu.audio_out):
                errors.append(
                    f"audio tx rtl {result['audio_tx'].hex()} golden "
                    f"{bytes(cpu.audio_out).hex()}")
            if result["eth_tx"] != b"".join(cpu.eth_out):
                errors.append(
                    f"eth tx rtl {result['eth_tx'].hex()} golden "
                    f"{b''.join(cpu.eth_out).hex()}")
        if errors:
            failures += 1
            print(f"FAIL directed {prog['name']}: " + "; ".join(errors))
        else:
            print(f"PASS directed {prog['name']} "
                  f"({len(prog['words'])} words, uart={result['uart']!r}, "
                  f"cycles={result['cycles']}, "
                  f"ic {result['icache_hits']}h/{result['icache_misses']}m, "
                  f"dc {result['dcache_hits']}h/{result['dcache_misses']}m)")

    total_instr = 0
    total_trace = 0
    for seed in range(1, n_random + 1):
        rng = random.Random(0xF64_0000 + seed)
        words = random_program(rng, n_instr)
        total_instr += n_instr
        cpu, gold = golden_trace(words)
        outcome = "ebreak"
        result = ghdl.run(words, b"", max_cycles=50000)
        errors = []
        total_trace += len(gold)
        errors += trace_errors(result["trace"], gold)
        if result["halted"] != 1:
            errors.append(f"rtl halted={result['halted']} "
                          f"pc={result['pc']:#x} cause={result['cause']:#x}")
        for r in range(32):
            if result["regs"][r] != cpu.regs[r]:
                errors.append(f"r{r}: rtl {result['regs'][r]:#018x} "
                              f"golden {cpu.regs[r]:#018x}")
        if errors:
            failures += 1
            print(f"FAIL random seed={seed}: " + "; ".join(errors[:8]))
    # Randomised paging programs (Stage 5), commit-trace-exact with
    # trap dispatch: alias/superpage accesses, deliberate faults,
    # A-bit fix-and-retry, SFENCE, CACHE by VA, FP/vector alias ops.
    paging_commits = 0
    for seed in range(1, n_paging + 1):
        rng = random.Random(0xF64_5000 + seed)
        words = random_paging_program(rng)
        cpu, gold = golden_trace(words, dispatch=True)
        result = ghdl.run(words, b"", max_cycles=50000)
        errors = trace_errors(result["trace"], gold)
        paging_commits += len(gold)
        if result["halted"] != 1:
            errors.append(f"rtl halted={result['halted']} "
                          f"pc={result['pc']:#x} cause={result['cause']:#x}")
        for r in range(32):
            if result["regs"][r] != cpu.regs[r]:
                errors.append(f"r{r}: rtl {result['regs'][r]:#018x} "
                              f"golden {cpu.regs[r]:#018x}")
        if errors:
            failures += 1
            print(f"FAIL paging-random seed={seed}: "
                  + "; ".join(errors[:8]))
    print(f"paging randomised: {n_paging} programs, commit trace "
          f"compared on {paging_commits} commits")
    # Randomised SoC programs (Stage 6a/6b), commit-trace-exact
    # with a UART byte queued (PLIC source 1 level), GPIO inputs
    # driven and the modelled SD card present.
    soc_commits = 0
    for seed in range(1, n_soc + 1):
        rng = random.Random(0xF64_6000 + seed)
        # Alternate legacy 256 KiB and 256 MiB DDR configs (#24);
        # both storages are sparse, so cost is the same.
        ram_size = RAM_SIZE_DEFAULT if seed % 2 else 262144
        words = random_soc_program(rng, ram_size=ram_size)
        cpu, gold = golden_trace(
            words, uart_in=b"Q", gpio_in=0xA5,
            ps2_kbd=bytes([0x1C, 0xF0, 0x1C, 0x32, 0xF0, 0x32, 0x5A, 0xF0]),
            ps2_mouse=bytes([0x08, 0x05, 0xFB, 0x09, 0xFF, 0x02]),
            mem_size=ram_size)
        result = ghdl.run(
            words, b"Q", max_cycles=600000,
            generics={"GPIO_IN": 0xA5, "RAM_SIZE_BYTES": ram_size},
            ps2_kbd=bytes([0x1C, 0xF0, 0x1C, 0x32, 0xF0, 0x32, 0x5A, 0xF0]),
            ps2_mouse=bytes([0x08, 0x05, 0xFB, 0x09, 0xFF, 0x02]))
        errors = trace_errors(result["trace"], gold)
        soc_commits += len(gold)
        if result["halted"] != 1:
            errors.append(f"rtl halted={result['halted']} "
                          f"pc={result['pc']:#x} cause={result['cause']:#x}")
        for r in range(32):
            if result["regs"][r] != cpu.regs[r]:
                errors.append(f"r{r}: rtl {result['regs'][r]:#018x} "
                              f"golden {cpu.regs[r]:#018x}")
        if result["ps2_kbd_tx"] != bytes(cpu.ps2_out[0]) \
                or result["ps2_mouse_tx"] != bytes(cpu.ps2_out[1]):
            errors.append(
                f"ps2 tx rtl kbd={result['ps2_kbd_tx'].hex()} "
                f"mouse={result['ps2_mouse_tx'].hex()}, golden "
                f"kbd={bytes(cpu.ps2_out[0]).hex()} "
                f"mouse={bytes(cpu.ps2_out[1]).hex()}")
        if result["eth_tx"] != b"".join(cpu.eth_out):
            errors.append("eth tx in soc-random (no traffic expected)")
        if result["audio_tx"] != bytes(cpu.audio_out):
            errors.append("audio tx in soc-random (never started)")
        if result["gpio_out"] != cpu.gpio_out \
                or result["gpio_oe"] != cpu.gpio_oe:
            errors.append(f"gpio rtl out={result['gpio_out']:#x} "
                          f"oe={result['gpio_oe']:#x}, golden "
                          f"out={cpu.gpio_out:#x} oe={cpu.gpio_oe:#x}")
        if errors:
            failures += 1
            print(f"FAIL soc-random seed={seed}: " + "; ".join(errors[:8]))
    print(f"soc randomised: {n_soc} programs, commit trace "
          f"compared on {soc_commits} commits")
    print(f"randomised: {n_random} programs x {n_instr} instructions "
          f"({total_instr} generated instructions), "
          f"commit trace compared on {total_trace} commits, "
          f"{'all registers + traces match golden model' if failures == 0 else 'FAILURES above'}")

    if failures:
        print(f"SELF-TEST FAIL ({failures} failing programs)")
        return 1
    print(f"SELF-TEST PASS ({len(directed)} directed + {n_random} "
          f"randomised + {n_paging} paging-randomised + "
          f"{n_soc} soc-randomised)")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--self-test", action="store_true")
    ap.add_argument("--only", default=None,
                    help="only directed programs matching substring")
    ap.add_argument("--random", type=int, default=24,
                    help="randomised programs in self-test (default 24)")
    ap.add_argument("--paging-random", type=int, default=8,
                    help="randomised paging programs (default 8)")
    ap.add_argument("--soc-random", type=int, default=8,
                    help="randomised SoC programs (default 8)")
    ap.add_argument("--hex", help="program .hex file (8 hex digits/line)")
    ap.add_argument("--input-hex", default="",
                    help="UART RX input as hex string, e.g. 5a0a")
    ap.add_argument("--input-file",
                    help="UART RX input file (2 hex digits/line)")
    ap.add_argument("--expected", help="expected-state JSON file")
    ap.add_argument("--max-cycles", type=int, default=100000)
    ap.add_argument("--timeout", type=int, default=300,
                    help="GHDL wall-clock timeout s (BSP image ~5 min)")
    ap.add_argument("--ram-size", type=int, default=262144,
                    help="RAM_SIZE_BYTES generic (268435456 = 256 MiB DDR, #24)")
    ap.add_argument("--gpio-in", type=lambda x: int(x, 0), default=0)
    ap.add_argument("--ps2-kbd-hex", default="")
    ap.add_argument("--ps2-mouse-hex", default="")
    ap.add_argument("--boot", action="store_true",
                    help="reset PC = boot ROM 0x20000000 (#26)")
    ap.add_argument("--sd-hex-file",
                    help="initial SD card bytes (2 hex digits/line)")
    ap.add_argument("--mem-wait", type=int, default=0,
                    help="hold each external memory beat N cycles "
                         "(wait-state trace-diff; timer-sensitive "
                         "programs may legitimately diverge)")
    ap.add_argument("--ext-irq-cycle", type=int, default=-1,
                    help="assert irq_external from this cycle (TB hook)")
    args = ap.parse_args(argv)
    global MEM_WAIT_CYCLES
    MEM_WAIT_CYCLES = args.mem_wait

    if args.self_test:
        return run_self_test(n_random=args.random, only=args.only,
                             n_paging=args.paging_random,
                             n_soc=args.soc_random)
    if not args.hex:
        ap.error("give --hex or --self-test")

    words = [int(line.strip(), 16)
             for line in Path(args.hex).read_text().splitlines()
             if line.strip()]
    if args.input_file:
        input_bytes = bytes(
            int(line.strip(), 16)
            for line in Path(args.input_file).read_text().splitlines()
            if line.strip())
    else:
        input_bytes = bytes.fromhex(args.input_hex)
    generics = {"RAM_SIZE_BYTES": args.ram_size,
                "GPIO_IN": args.gpio_in}
    if args.ext_irq_cycle >= 0:
        generics["EXT_IRQ_CYCLE"] = args.ext_irq_cycle
    if args.boot:
        generics["RESET_PC"] = BOOTROM_BASE
    sd_card = b""
    if args.sd_hex_file:
        sd_card = bytes(
            int(line.strip(), 16)
            for line in Path(args.sd_hex_file).read_text().splitlines()
            if line.strip())
    result = Ghdl().run(words, input_bytes, max_cycles=args.max_cycles,
                        generics=generics,
                        ps2_kbd=bytes.fromhex(args.ps2_kbd_hex),
                        ps2_mouse=bytes.fromhex(args.ps2_mouse_hex),
                        timeout=args.timeout, sd_card=sd_card)
    print(f"halted={result['halted']} pc={result['pc']:#x} "
          f"cause={result['cause']:#x} uart={result['uart']!r} "
          f"cycles={result['cycles']} "
          f"icache {result['icache_hits']} hits/"
          f"{result['icache_misses']} misses "
          f"dcache {result['dcache_hits']} hits/"
          f"{result['dcache_misses']} misses")
    for r in range(32):
        print(f"R{r} {result['regs'][r]:016x}")
    if args.expected:
        expected = json.loads(Path(args.expected).read_text())
        errors = check_expected(result, expected)
        if errors:
            print("FAIL: " + "; ".join(errors))
            return 1
        print("PASS")
    return 0


if __name__ == "__main__":
    sys.exit(main())
