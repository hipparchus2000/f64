#!/usr/bin/env python3
"""Stage A build: libc + bkunix bin/*.c, clang riscv64 lp64
freestanding, rv2f64 translate, f64-emu demo runs.
Writes build/REPORT.txt and build/results.json.  No Jeff PC."""
import json, os, shutil, subprocess, sys
ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
SRC = os.path.expanduser("~/workspace/v6-f64-feasibility-20261229/bkunix/src")
RV2F64 = os.path.expanduser("~/workspace/f64-freertos/tools/rv2f64.py")
EMU = os.path.expanduser("~/workspace/f64-tang-top/emulator/target/release/f64-emu")
B = os.path.join(ROOT, "build")
CC = ["clang", "--target=riscv64", "-march=rv64ima_zicsr_zifencei",
      "-mabi=lp64", "-ffreestanding", "-fno-builtin", "-std=gnu89",
      "-msmall-data-limit=0", "-O1", "-w", "-I" + os.path.join(ROOT, "include")]
def run(cmd, **kw):
    return subprocess.run(cmd, capture_output=True, text=True, **kw)
def compile_c(src, obj):
    r = run(CC + ["-c", src, "-o", obj])
    return r.returncode == 0, (r.stderr.strip().splitlines() or [""])[0]
def link(objs, elf):
    r = run(["ld.lld", "-T", os.path.join(ROOT, "link.ld"), "-o", elf] + objs)
    undef = sorted({l.split("undefined symbol:")[-1].strip()
                    for l in r.stderr.splitlines() if "undefined symbol" in l})
    return r.returncode == 0, undef, r.stderr.strip()[:400]

def main():
    if os.path.isdir(B): shutil.rmtree(B)
    os.makedirs(B + "/obj"); os.makedirs(B + "/bin"); os.makedirs(B + "/demo")
    res = {"libc": {}, "bin_pristine": {}, "bin_patched": {},
           "link": {}, "translate": {}, "demo": {}}
    # libc
    libc_objs = []
    libc_srcs = sorted(
        [os.path.join(ROOT, "src/portable", f)
         for f in os.listdir(os.path.join(ROOT, "src/portable")) if f.endswith(".c")] +
        [os.path.join(ROOT, "src", f) for f in ("syscall.c", "mtab_stub.c")])
    for s in libc_srcs:
        n = os.path.basename(s)[:-2]; o = f"{B}/obj/libc-{n}.o"
        ok, err = compile_c(s, o); res["libc"][n] = ok or err
        if ok: libc_objs.append(o)
    for s in ("crt0.S", "setjmp.S"):
        n = s[:-2]; o = f"{B}/obj/{n}.o"
        ok, err = compile_c(os.path.join(ROOT, "src", s), o)
        res["libc"][n] = ok or err
        if ok: libc_objs.append(o)
    crt0 = f"{B}/obj/crt0.o"
    rest = [o for o in libc_objs if o != crt0]
    # archive so unused members (e.g. pipe.o vs sh.c's pipe
    # variable) are not pulled in
    run(["ar", "rcs", f"{B}/libc.a"] + rest)
    rest = [f"{B}/libc.a"]
    # bin: pristine, then patched copies for the failures
    bins = sorted(f[:-2] for f in os.listdir(SRC + "/bin") if f.endswith(".c"))
    for n in bins:
        o = f"{B}/obj/bin-{n}.o"
        ok, err = compile_c(f"{SRC}/bin/{n}.c", o)
        res["bin_pristine"][n] = ok or err
        if not ok and os.path.exists(f"{ROOT}/patches/{n}.patch"):
            work = f"{B}/obj/{n}-patched.c"
            shutil.copy(f"{SRC}/bin/{n}.c", work)
            r = run(["patch", "-s", work, f"{ROOT}/patches/{n}.patch"])
            ok2, err2 = compile_c(work, o) if r.returncode == 0 else (False, "patch failed")
            res["bin_patched"][n] = ok2 or err2
            ok = ok2
        if not ok: continue
        elf = f"{B}/bin/{n}.elf"
        lok, undef, lerr = link([crt0, o] + rest, elf)
        res["link"][n] = lok or ("undefined: " + ",".join(undef) if undef else lerr)
        if lok:
            r = run(["python3", RV2F64, elf, f"{B}/bin/{n}.f64.bin"])
            res["translate"][n] = True if r.returncode == 0 else r.stderr.strip()
            res.setdefault("translate_info", {})[n] = r.stdout.strip()
    # demos through the harness trap handler (real ecall path)
    demos = {
        "echo": (["echo", "hello", "from", "v6"], None),
        "wc": (["wc"], "hello v6 world\nsecond line here\n"),
        "testprintf": (["testprintf"], None),
        "hello": (["hello"], None),
        "cal": (["cal", "1", "2027"], None),
    }
    harness_objs = []
    for s in ("harness.S", "harness.c"):
        o = f"{B}/obj/{s}.o"
        ok, err = compile_c(os.path.join(ROOT, "host", s), o)
        assert ok, (s, err); harness_objs.append(o)
    for name, (argv, stdin) in demos.items():
        av = f"{B}/demo/{name}-argv.S"
        asm = ["    .section .data.argv, \"aw\"", "    .globl __argv_block",
               "    .align 3", "__argv_block:", f"    .quad {len(argv)}"]
        asm += [f"    .quad .Lstr{i}" for i in range(len(argv))]
        asm += ["    .quad 0", "    .quad 0"]
        asm += [f'.Lstr{i}: .asciz {json.dumps(a)}' for i, a in enumerate(argv)]
        open(av, "w").write("\n".join(asm) + "\n")
        avo = f"{B}/demo/{name}-argv.o"
        ok, err = compile_c(av, avo); assert ok, err
        elf = f"{B}/demo/{name}.elf"
        lok, undef, lerr = link(harness_objs + [crt0, avo, f"{B}/obj/bin-{name}.o"] + rest, elf)
        if not lok:
            res["demo"][name] = {"link_failed": undef or lerr}; continue
        r = run(["python3", RV2F64, elf, f"{B}/demo/{name}.f64.bin"])
        if r.returncode != 0:
            res["demo"][name] = {"translate_failed": r.stderr.strip()}; continue
        cmd = [EMU, "--image", f"{B}/demo/{name}.f64.bin", "--load", "0x100000",
               "--max-steps", "4000000"]
        if stdin: cmd += ["--uart-in", stdin]
        r = run(cmd, timeout=60)
        open(f"{B}/demo/{name}.stdout.txt", "w").write(r.stdout)
        open(f"{B}/demo/{name}.stderr.txt", "w").write(r.stderr)
        res["demo"][name] = {"translate": r.stdout and None or None,
                             "stdout": r.stdout,
                             "emu": [l for l in r.stderr.splitlines() if "result=" in l]}
    json.dump(res, open(B + "/results.json", "w"), indent=1)
    def cnt(d): return sum(1 for v in d.values() if v is True), len(d)
    lines = []
    for k in ("libc", "bin_pristine", "bin_patched", "link", "translate"):
        a, t = cnt(res[k]); lines.append(f"{k}: {a}/{t}")
        for n, v in res[k].items():
            if v is not True: lines.append(f"  {n}: {v}")
    for n, d in res["demo"].items():
        lines.append(f"demo {n}: emu={d.get('emu')} stdout={d.get('stdout','')[:400]!r}"
                     if "stdout" in d else f"demo {n}: {d}")
    report = "\n".join(lines) + "\n"
    open(B + "/REPORT.txt", "w").write(report)
    print(report)
if __name__ == "__main__":
    main()
