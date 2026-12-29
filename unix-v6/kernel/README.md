# V6 -> F64 stage C: root, scheduler, fork/exec, init, shell

Verified in F64 emulator 29 Dec 2026 (`./build.sh run`):
root image mounted from RAMdisk, `/bin/init` (pid 1) forks and
execs `/bin/sh`, shell runs `echo hello-v6` and `cat /etc/motd`
(each fork+exec+wait), `exit` returns to init, init exits.
Transcript asserted by build.sh grep checks.

Layout decision: F64-native V6 root image, see ../ROOT-IMAGE.md
(sensible default taken; not PDP-11 byte-compatible).
Files: fs.c (mount/iget/namei/read, read-only), proc.c
(scheduler sleep/wakeup/swtch, fork flat-slot copy+relocation,
exec flat PIE loader, wait/exit), sys.c (V6 syscall numbers:
exit/fork/read/write/open/close/wait/exec/time/getpid),
../tools/mkroot.py, ../user/{init,sh,echo,cat}.c.
Userland clang RISC-V -fPIE -> rv2f64; kernel same route.

Honest limits: read-only fs, direct blocks only (12 KiB files),
cooperative/blocking scheduler (no timer preemption), flat slots
with fork relocation heuristic (paging stage D removes it),
no signals/pipe/chdir/write/creat yet, emulator only, hardware
gated on DDR+SD. Caldera licence retained; bkunix MIT.
