#!/usr/bin/env python3
"""SMP boot-shim check: assemble bsp/boot.s and execute its hart-0
and secondary-hart paths on the golden model (single core with the
hartid CSR forced -- this proves the shim logic and the mailbox
protocol shape, NOT multi-hart hardware; only hart 0 is wired in
the model, so msip[1..3] do not raise SS and the park loop polls
through WFI as a NOP instead of clock-gating).

Also cross-checks the asm literals against the Rust constants so
boot.s / smp.rs / memmap cannot drift silently.

Run: python3 bsp/tests/smp_boot_check.py   (from repo root)
"""
import re
import struct
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "golden"))
from f64_asm import assemble          # noqa: E402
from f64_model import F64             # noqa: E402

SHIM_BASE = 0x1000
START_STUB = 0x20_0000
ENTRY_STUB = 0x20_1000
EBREAK_STUB = 0x20_2000
BSS_START, BSS_END = 0x21_0000, 0x21_0040
MAILBOX_BASE = 0x36_0000
MAGIC = 0x0031_504D_5334_3646

CHECKS = 0


def check(cond, msg):
    global CHECKS
    CHECKS += 1
    if not cond:
        raise AssertionError(msg)
    print(f"ok {CHECKS}: {msg}")


def shim_words():
    src = (ROOT / "bsp/boot.s").read_text()
    def hi(addr):
        return hex(addr >> 12)

    def lo(addr):
        return hex(addr & 0xFFF)

    vals = {
        "__BSS_START_HI__": hi(BSS_START), "__BSS_START_LO__": lo(BSS_START),
        "__BSS_END_HI__": hi(BSS_END), "__BSS_END_LO__": lo(BSS_END),
        "__START_HI__": hi(START_STUB), "__START_LO__": lo(START_STUB),
        "__TRAP_DISPATCH_HI__": hi(ENTRY_STUB),
        "__TRAP_DISPATCH_LO__": lo(ENTRY_STUB),
    }
    for k, v in vals.items():
        src = src.replace(k, v)
    return assemble(src, origin=SHIM_BASE)


def fresh_cpu(hartid):
    words, labels = shim_words()
    cpu = F64(mem_size=8 << 20, pc=SHIM_BASE)
    cpu.load_program(words, base=SHIM_BASE)
    cpu.csrs["hartid"] = hartid
    # Stubs: _start marker+return; secondary entry records
    # a0/a1/sp/tp in s10/s11/s9/s8 then ebreaks.
    start, _ = assemble("li s10, 0x1234\nret\n", origin=START_STUB)
    cpu.load_program(start, base=START_STUB)
    entry, _ = assemble(
        "mv s10, a0\nmv s11, a1\nmv s9, sp\nmv s8, tp\nebreak\n",
        origin=ENTRY_STUB)
    cpu.load_program(entry, base=ENTRY_STUB)
    brk, _ = assemble("ebreak\n", origin=EBREAK_STUB)
    cpu.load_program(brk, base=EBREAK_STUB)
    cpu.pc = SHIM_BASE
    cpu.regs[1] = EBREAK_STUB  # ra: hart-0 path returns here
    return cpu, labels


def put64(cpu, addr, value):
    cpu.mem[addr:addr + 8] = struct.pack("<Q", value)


def get64(cpu, addr):
    return struct.unpack("<Q", bytes(cpu.mem[addr:addr + 8]))[0]


def publish(cpu, hart, state, entry=ENTRY_STUB, arg=0xABCD,
            stack=0, generation=5, magic=MAGIC):
    base = MAILBOX_BASE + 64 * hart
    for off, val in [(0, state), (8, entry), (16, arg), (24, stack),
                     (32, generation), (40, 0), (48, magic), (56, 0)]:
        put64(cpu, base + off, val)
    return base


def reg(cpu, name):
    abi = {"ra": 1, "sp": 2, "gp": 3, "tp": 4, "s8": 24, "s9": 25,
           "s10": 26, "s11": 27}
    return cpu.regs[abi[name]]


def main():
    # --- asm/Rust constant agreement -------------------------------
    lib = (ROOT / "bsp/src/lib.rs").read_text()
    smp = (ROOT / "bsp/src/smp.rs").read_text()
    boot = (ROOT / "bsp/boot.s").read_text()
    check("SMP_ARENA_BASE: usize = 0x30_0000" in lib
          and "li    t1, 0x300000" in boot, "arena base agrees")
    check("HART_STRIDE: usize = 0x2_0000" in lib
          and "slli  t0, t0, 17" in boot, "hart stride 2^17 agrees")
    check("MAILBOX_BASE: usize = 0x36_0000" in lib
          and "li    t1, 0x360000" in boot, "mailbox base agrees")
    check("MAILBOX_MAGIC: u64 = 0x0031_504d_5334_3646" in smp
          and "0x0031504d53343646" in boot, "mailbox magic agrees")
    check("pub const RELEASED: u64 = 2" in smp
          and "pub const RUNNING: u64 = 3" in smp,
          "mailbox states RELEASED=2 RUNNING=3 in Rust")
    check("0x10001010" in boot, "msip base TIMER+0x10 in asm")

    words, labels = shim_words()
    check(labels["_boot_entry"] == SHIM_BASE, "_boot_entry at shim base")
    for name in ("_secondary_entry", "_trap_entry", "f64_fence",
                 "f64_fence_i", "f64_sfence_vma",
                 "f64_cache_invalidate"):
        check(name in labels, f"{name} assembled")

    # --- hart 0 legacy path ----------------------------------------
    cpu, _ = fresh_cpu(0)
    for addr in range(BSS_START, BSS_END, 8):
        put64(cpu, addr, 0xFFFF_FFFF_FFFF_FFFF)
    check(cpu.run(100_000) == "ebreak", "hart0 boot returns to stub")
    check(reg(cpu, "s10") == 0x1234, "hart0 called _start stub")
    check(reg(cpu, "sp") == 0x3F_0000, "hart0 legacy stack top")
    check(reg(cpu, "tp") == 0x3D_0000, "hart0 legacy tp")
    check(all(get64(cpu, a) == 0
              for a in range(BSS_START, BSS_END, 8)), "hart0 zeroed BSS")

    # --- secondary released before it starts -----------------------
    cpu, _ = fresh_cpu(2)
    base = publish(cpu, 2, state=2, generation=5)
    cpu.msip[2] = 1
    check(cpu.run(100_000) == "ebreak", "hart2 claimed release, entered")
    check(reg(cpu, "s10") == 2, "entry a0 = hartid 2")
    check(reg(cpu, "s11") == 0xABCD, "entry a1 = arg")
    check(reg(cpu, "s9") == 0x34_0000,
          "hart2 default stack top (arena+stride)")
    check(reg(cpu, "s8") == 0x32_0000, "hart2 tp = layout base")
    check(get64(cpu, base) == 3, "mailbox state RUNNING")
    check(get64(cpu, base + 40) == 5, "ack_generation echoed")
    check(cpu.msip[2] == 0, "secondary cleared its msip")

    # --- secondary parks, then release lands -----------------------
    cpu, _ = fresh_cpu(1)
    base = publish(cpu, 1, state=1, generation=0)  # PARKED
    check(cpu.run(500) == "step-limit", "hart1 parks while PARKED")
    check(reg(cpu, "s10") == 0, "hart1 did not enter early")
    publish(cpu, 1, state=2, arg=0x77, generation=1)
    cpu.msip[1] = 1
    check(cpu.run(100_000) == "ebreak", "hart1 entered after release")
    check(reg(cpu, "s10") == 1 and reg(cpu, "s11") == 0x77,
          "hart1 entry args")
    check(reg(cpu, "s9") == 0x32_0000, "hart1 default stack top")
    check(get64(cpu, base + 40) == 1, "hart1 ack generation 1")

    # --- stack override honoured -----------------------------------
    cpu, _ = fresh_cpu(3)
    publish(cpu, 3, state=2, stack=0x50_0000, generation=9)
    check(cpu.run(100_000) == "ebreak", "hart3 entered")
    check(reg(cpu, "s9") == 0x50_0000, "stack override honoured")

    # --- bad magic / out-of-map hart never enter -------------------
    cpu, _ = fresh_cpu(1)
    publish(cpu, 1, state=2, magic=0xDEAD)
    check(cpu.run(500) == "step-limit", "bad magic parks")
    check(reg(cpu, "s10") == 0, "bad magic did not enter")

    cpu, _ = fresh_cpu(7)
    check(cpu.run(200) == "step-limit", "out-of-map hartid parks")
    check(reg(cpu, "s10") == 0, "out-of-map hartid did not enter")

    print(f"\n{CHECKS} checks passed")


if __name__ == "__main__":
    main()
