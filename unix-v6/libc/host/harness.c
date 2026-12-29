/*
 * Emulator harness dispatch (stage A only, NOT the kernel).
 * Implements just enough of the DESIGN.md syscall convention
 * over the F64 UART so echo/wc/testprintf run through the real
 * ecall path in f64-emu.  Everything else returns -ENOSYS or
 * -ENOENT honestly; there is no filesystem here.
 * UART: data 0x10000000, status 0x10000008 bit0 = RX ready
 * (same map as the F64 FreeRTOS port).
 */
#include <syscall.h>
#include <errno.h>
#define UART_DATA (*(volatile unsigned char*)0x10000000ULL)
#define UART_STATUS (*(volatile unsigned long*)0x10000008ULL)
extern char __heap_start[];
static char *brk_cur;
long __harness_dispatch(long nr, long a0, long a1, long a2,
                        long a3, long a4, long a5)
{
    (void)a3; (void)a4; (void)a5;
    switch (nr) {
    case SYS_write: {           /* fd, buf, n -- any fd to UART
                                   (hello.c writes to fd 0) */
        char *p = (char*)a1; long i;
        for (i = 0; i < a2; i++) UART_DATA = p[i];
        return a2;
    }
    case SYS_read: {            /* fd 0 from UART; EOF when the
                                   preloaded input is drained */
        char *p = (char*)a1; long i = 0; int idle = 0;
        if (a0 != 0) return -EBADF;
        while (i < a2) {
            if (UART_STATUS & 1) { p[i++] = UART_DATA; idle = 0; }
            else if (++idle > 200000) break;
        }
        return i;
    }
    case SYS_exit:
        for (;;) { }            /* emu step limit ends the run */
    case SYS_break:
        if (!brk_cur) brk_cur = __heap_start;
        if (a0 == 0) return (long)brk_cur;
        { char *old = brk_cur; brk_cur = (char*)a0; return (long)old; }
    case SYS_time:
        if (a0) *(long*)a0 = 1798761600L; /* fixed: 2027-01-01 */
        return 1798761600L;
    case SYS_getpid: return 1;
    case SYS_getuid: return 0;
    case SYS_sync: return 0;
    case SYS_open: case SYS_creat: case SYS_stat: case SYS_chdir:
    case SYS_link: case SYS_unlink: case SYS_exec:
        return -ENOENT;
    case SYS_close: return 0;
    case SYS_gtty: return -ENOTTY;  /* isatty()=0, stdout buffered */
    default: {
        /* Loud, not silent: a demo hitting this is a bug or a
         * missing harness service, and the transcript shows it. */
        char *m = "[harness: unimplemented syscall ";
        while (*m) UART_DATA = *m++;
        UART_DATA = '0' + (nr / 10) % 10;
        UART_DATA = '0' + nr % 10;
        UART_DATA = ']'; UART_DATA = '\n';
        return -ENOSYS;
    }
    }
}
