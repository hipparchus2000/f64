# V6 -> F64 stage A: libc

bkunix (V6-derived) userland libc ported to the F64/LP64
syscall convention, utilities compiled with clang riscv64
and translated with rv2f64, demos run in f64-emu through a
trap-handler harness.  Licence: Caldera ancient-UNIX
(`Caldera-License`) + bkunix MIT (`LICENSE-bkunix`),
attribution retained in every derived file.

- `DESIGN.md` -- syscall convention (a7=number, a0..a5 args,
  ecall, a0=result/-errno), exec/crt0 ABI, per-call changes.
- `AUDIT.md` -- int/long/pointer audit, classified.
- `include/` -- LP64 headers (on-disk structs fixed-width
  and asserted; ABI structs documented).
- `src/syscall.c` -- ecall stubs; `src/crt0.S`,
  `src/setjmp.S`; `src/portable/` -- bkunix libc C with
  minimal LP64 patches (each marked at the top of the file);
  `src/excluded/readmtab.c` -- kernel-memory peeking, not
  ported; `src/mtab_stub.c` -- honest ENOSYS replacement.
- `patches/` -- minimal patches for df/ed/halt/od, applied
  to copies at build time; upstream bin/ is untouched.
- `host/` -- emulator harness (not the kernel).
- `tools/build.py` -- builds everything, writes
  `build/REPORT.txt` + `build/results.json`.
  `tools/audit.py` -- grep counts behind AUDIT.md.

Build: `python3 tools/build.py` (needs clang, ld.lld, ar,
patch, rv2f64 at ~/workspace/f64-freertos/tools/rv2f64.py,
f64-emu at ~/workspace/f64-tang-top/emulator/target/release/).

Stage A result (29 Dec 2026): libc 56/56 compile; bin 23/27
pristine + 4/4 with patches = 27/27 compile, link and
rv2f64-translate; echo, wc, testprintf, hello and cal run
in f64-emu through the real ecall path.  Compiling is not
running: sh.c stores pointers in int and must not be trusted
until fixed (AUDIT.md class 1); there is no kernel,
filesystem, process or signal delivery yet -- that is
stage B.
