/*
 * F64/LP64 syscall stubs for the V6 (bkunix) userland.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 *
 * Convention (DESIGN.md): a7 = V6 syscall number, a0..a5 = args,
 * ecall, a0 = result or -errno (errno in 1..4095).  This replaces
 * the PDP-11 sys instruction + carry-bit/cerror convention: there
 * is no carry flag to test, so the sign/range of a0 carries the
 * error, exactly as on RISC-V Linux.  rv2f64 translates ecall
 * word-for-word (SYSTEM/ECALL), and F64 uses the same register
 * ABI, so these stubs need no F64-specific encoding.
 */
#include <syscall.h>
#include <errno.h>
#include <unistd.h>
#include <signal.h>
#include <sgtty.h>
#include <stdarg.h>

int errno;

long __syscall(long nr, long a0, long a1, long a2, long a3, long a4, long a5)
{
    register long _a0 __asm__("a0") = a0;
    register long _a1 __asm__("a1") = a1;
    register long _a2 __asm__("a2") = a2;
    register long _a3 __asm__("a3") = a3;
    register long _a4 __asm__("a4") = a4;
    register long _a5 __asm__("a5") = a5;
    register long _a7 __asm__("a7") = nr;
    __asm__ volatile ("ecall"
        : "+r"(_a0)
        : "r"(_a1), "r"(_a2), "r"(_a3), "r"(_a4), "r"(_a5), "r"(_a7)
        : "memory");
    return _a0;
}

/* cerror() replacement: -errno -> errno set, return -1.
 * Pointer-returning calls use the same test: kernel error values
 * are -1..-4095, never a valid user pointer. */
static long err(long r)
{
    if (r < 0 && r >= -4095) {
        errno = (int)-r;
        return -1;
    }
    return r;
}
#define S1(n,a)       err(__syscall(n,(long)(a),0,0,0,0,0))
#define S2(n,a,b)     err(__syscall(n,(long)(a),(long)(b),0,0,0,0))
#define S3(n,a,b,c)   err(__syscall(n,(long)(a),(long)(b),(long)(c),0,0,0))
#define S0(n)         err(__syscall(n,0,0,0,0,0,0))

void _exit(int code)
{
    __syscall(SYS_exit, code, 0, 0, 0, 0, 0);
    for (;;) { }    /* kernel must not return; loop if it does */
}
int fork(void) { return (int)S0(SYS_fork); }       /* 0 in child */
int read(int fd, char *buf, int n) { return (int)S3(SYS_read, fd, buf, n); }
int write(int fd, char *buf, int n) { return (int)S3(SYS_write, fd, buf, n); }
int open(char *path, int mode) { return (int)S2(SYS_open, path, mode); }
int close(int fd) { return (int)S1(SYS_close, fd); }
int wait(int *status) { return (int)S1(SYS_wait, status); }
int creat(char *path, int mode) { return (int)S2(SYS_creat, path, mode); }
int link(char *a, char *b) { return (int)S2(SYS_link, a, b); }
int unlink(char *path) { return (int)S1(SYS_unlink, path); }
int execv(char *path, char **argv) { return (int)S2(SYS_exec, path, argv); }
int exec(char *path, char **argv) { return (int)S2(SYS_exec, path, argv); }
int chdir(char *path) { return (int)S1(SYS_chdir, path); }
long time(long *t) { return S1(SYS_time, t); }
int mknod(char *path, int mode, int dev) { return (int)S3(SYS_mknod, path, mode, dev); }
int chmod(char *path, int mode) { return (int)S2(SYS_chmod, path, mode); }
int chown(char *path, int uid, int gid) { return (int)S3(SYS_chown, path, uid, gid); }
int stat(char *path, struct stat *st) { return (int)S2(SYS_stat, path, st); }
int fstat(int fd, struct stat *st) { return (int)S2(SYS_fstat, fd, st); }
long lseek(int fd, long off, int whence) { return S3(SYS_seek, fd, off, whence); }
int getpid(void) { return (int)S0(SYS_getpid); }
int mount(char *dev, char *dir, int flags) { return (int)S3(SYS_mount, dev, dir, flags); }
int umount(char *dev) { return (int)S1(SYS_umount, dev); }
int setuid(int uid) { return (int)S1(SYS_setuid, uid); }
int getuid(void) { return (int)S0(SYS_getuid); }
int getgid(void) { return (int)S0(SYS_getgid); }
int stime(long *t) { return (int)S1(SYS_stime, t); }
int alarm(int sec) { return (int)S1(SYS_alarm, sec); }
int pause(void) { return (int)S0(SYS_pause); }
int stty(int fd, struct sgttyb *b) { return (int)S2(SYS_stty, fd, b); }
int gtty(int fd, struct sgttyb *b) { return (int)S2(SYS_gtty, fd, b); }
void sync(void) { __syscall(SYS_sync, 0, 0, 0, 0, 0, 0); }
int kill(int pid, int sig) { return (int)S2(SYS_kill, pid, sig); }
int dup(int fd) { return (int)S1(SYS_dup, fd); }
int dup2(int a, int b) { return (int)S2(SYS_dup2, a, b); }
sighandler_t signal(int sig, sighandler_t handler)
{
    return (sighandler_t)S2(SYS_signal, sig, handler);
}

/* sbrk over SYS_break: kernel takes the new break address and
 * returns the old break (or -errno).  The PDP stub passed an
 * increment in a register; the address form is unambiguous
 * under LP64 and matches V6 break(2) semantics.  Initial break
 * is queried with break(0) on first use. */
char *sbrk(long incr)
{
    static char *cur;
    long r;
    if (!cur) {
        r = __syscall(SYS_break, 0, 0, 0, 0, 0, 0);
        if (r < 0 && r >= -4095) { errno = (int)-r; return (char*)-1; }
        cur = (char*)r;
    }
    if (incr == 0)
        return cur;
    r = __syscall(SYS_break, (long)(cur + incr), 0, 0, 0, 0, 0);
    if (r < 0 && r >= -4095) { errno = (int)-r; return (char*)-1; }
    cur += incr;
    return cur - incr;
}

/* execl: collect varargs into a bounded argv vector.  The PDP
 * stub pointed the kernel at the caller's stack frame, which
 * does not exist under the register varargs ABI. */
int execl(char *path, char *arg0, ...)
{
    char *argv[32];
    va_list ap;
    int i = 0;
    va_start(ap, arg0);
    argv[i++] = arg0;
    while (i < 31) {
        char *a = va_arg(ap, char*);
        argv[i++] = a;
        if (!a) break;
    }
    argv[31] = 0;
    va_end(ap);
    return execv(path, argv);
}

/* sleep via alarm+pause, as the PDP sleep.S did.  Handler
 * bookkeeping is the kernel's problem in stage A: SIGALRM
 * default action must not kill a sleeping process that asked
 * for this, so install SIG_IGN first (documented in DESIGN). */
static void wake(int sig) { (void)sig; }
int sleep(unsigned sec)
{
    sighandler_t old = signal(SIGALRM, wake);
    alarm((int)sec);
    pause();
    alarm(0);
    signal(SIGALRM, old);
    return 0;
}
