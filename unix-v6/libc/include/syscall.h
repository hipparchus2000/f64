/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SYSCALL_H_
#define _SYSCALL_H_ 1
/*
 * V6 syscall numbers, unchanged from bkunix src/libc/syscall.h
 * (which matches sys/sysent.c), plus kill/pipe slots that sysent
 * already reserves.  Calling convention: see DESIGN.md --
 * a7 = number, a0..a5 = args, ecall, a0 = result or -errno.
 */
#define SYS_exit 1
#define SYS_fork 2
#define SYS_read 3
#define SYS_write 4
#define SYS_open 5
#define SYS_close 6
#define SYS_wait 7
#define SYS_creat 8
#define SYS_link 9
#define SYS_unlink 10
#define SYS_exec 11
#define SYS_chdir 12
#define SYS_time 13
#define SYS_mknod 14
#define SYS_chmod 15
#define SYS_chown 16
#define SYS_break 17
#define SYS_stat 18
#define SYS_seek 19
#define SYS_getpid 20
#define SYS_mount 21
#define SYS_umount 22
#define SYS_setuid 23
#define SYS_getuid 24
#define SYS_stime 25
#define SYS_ptrace 26
#define SYS_alarm 27
#define SYS_fstat 28
#define SYS_pause 29
#define SYS_stty 31
#define SYS_gtty 32
#define SYS_sync 36
#define SYS_kill 37
#define SYS_dup 41
#define SYS_pipe 42
#define SYS_getgid 47
#define SYS_signal 48
#define SYS_dup2 63
/* Raw trap: returns kernel a0 verbatim (negative = -errno). */
long __syscall(long nr, long a0, long a1, long a2, long a3, long a4, long a5);
#endif
