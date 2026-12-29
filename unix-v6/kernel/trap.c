/*
 * Trap + syscall entry -- replaces bkunix trap.c dispatch half.
 * PDP-11 V6: trap vector -> mch.S call -> trap(dev,...) with the
 * syscall number and args inline after the `sys` instruction.
 * F64: stvec -> trap.S -> trap_handler(tf); ecall with the V6
 * syscall number in a7, args in a0..a4, result in a0, error in
 * u.u_error (and a0 = -1 on error, modernised: V6 set the PS
 * carry bit, which has no F64 equivalent -- libc must change,
 * BLOCKERS.md class 4).
 *
 * Syscall numbers are the bkunix sysent[] numbers, retained.
 * Stage B implements exit/write/getpid/time for real; the rest
 * return ENOSYS_V6 (bkunix nosys() code 100) until stage C links
 * the portable sys*.c files against the fixed proc/user types.
 */
#include "v6f64.h"

volatile ulong trap_count, syscall_count, irq_count;
extern char __trap_stack_top;
extern struct label kernel_label;   /* main.c: resume point on exit */
extern volatile long user_exit_status;
extern volatile int user_exited;

void trap_init(void)
{
    __asm volatile("csrw stvec, %0" :: "r"((ulong)trap_entry));
    __asm volatile("csrw sscratch, %0" :: "r"((ulong)&__trap_stack_top));
    /* PLIC: UART RX source on, threshold 0. */
    PLIC_PRIO(PLIC_SRC_UART) = 1;
    PLIC_THRESH0 = 0;
    PLIC_ENABLE0 = (1U << PLIC_SRC_UART);
    wr_sie(SIE_SS | SIE_ST | SIE_SE);
    /* PMP region 0: user slot RWX for U mode, unlocked so S is
     * unaffected.  Without a matching region U mode is denied
     * everywhere (emulator pmp_denied); kernel text and MMIO stay
     * denied to U.  NAPOT: pmpaddr = (base>>2) | ((size>>3)-1),
     * cfg byte = mode(3)<<3 | R|W|X.  CSR numbers are the RISC-V
     * pmpcfg0/pmpaddr0 numbers, as F64 keeps supervisor CSR
     * numbering.  This is the whole of stage-B memory protection. */
    __asm volatile("csrw 0x3b0, %0" ::
                   "r"((BOTUSR >> 2) | ((USRSIZ >> 3) - 1)));
    __asm volatile("csrw 0x3a0, %0" :: "r"(0x1FUL));
}

static int bad_user_ptr(ulong p, ulong n)
{
    /* Flat stage B: user slot + kernel image are both reachable
     * from U mode, so this is a sanity check, not protection.
     * Stage C (paging) replaces it with page-table checks and
     * copyin/copyout.  PMP already denies U access outside the
     * slot; this stops a user pointer naming kernel memory and
     * having the kernel read it on the user's behalf. */
    if (p < BOTUSR || p + n < p || p + n > TOPUSR)
        return 1;
    return 0;
}

void syscall(struct trapframe *tf)
{
    long num = tf->a[7];
    int i;
    syscall_count++;
    u.u_ar0 = tf;
    for (i = 0; i < 5; i++)
        u.u_arg[i] = tf->a[i];
    u.u_error = 0;

    switch (num) {
    case 1:     /* exit(status): no return to user */
        user_exit_status = tf->a[0];
        user_exited = 1;
        proc[cpid].p_stat = SZOMB;
        retu(&kernel_label);        /* resume unixmain self-test */
        break;
    case 4: {   /* write(fd, buf, count) -- fd 1/2 = UART for now */
        ulong n = (ulong)tf->a[2], j;
        const char *p = (const char *)tf->a[1];
        if (tf->a[0] != 1 && tf->a[0] != 2) { u.u_error = EBADF; break; }
        if (bad_user_ptr((ulong)p, n)) { u.u_error = EFAULT; break; }
        for (j = 0; j < n; j++)
            uart_putc(p[j]);
        tf->a[0] = (long)n;
        return;
    }
    case 13:    /* time() */
        tf->a[0] = time_sec;
        return;
    case 20:    /* getpid() */
        tf->a[0] = cpid;
        return;
    default:    /* sysent[] slot exists, handler not yet ported */
        u.u_error = ENOSYS_V6;
        break;
    }
    if (u.u_error)
        tf->a[0] = -1;
}

void trap_handler(struct trapframe *tf)
{
    ulong cause, tval;
    __asm volatile("csrr %0, scause" : "=r"(cause));
    __asm volatile("csrr %0, stval" : "=r"(tval));
    trap_count++;

    if (cause >> 63) {                  /* interrupt */
        ulong code = cause & 0xff;
        irq_count++;
        if (code == 5) {                /* supervisor timer */
            timer_irq();
        } else if (code == 9) {         /* external: PLIC */
            uint src;
            while ((src = PLIC_CLAIM0) != 0) {
                if (src == PLIC_SRC_UART)
                    uart_rx_irq();
                PLIC_CLAIM0 = src;      /* complete */
            }
        } else if (code == 1) {         /* software: yield, stage C */
            MSIP0 = 0;
        } else {
            uart_puts("panic: unknown interrupt cause ");
            uart_puthex(cause);
            uart_putc('\n');
            for (;;) {}
        }
        return;
    }

    if (cause == 8 || cause == 9) {     /* ecall from U / from S */
        tf->sepc += 4;                  /* skip ecall */
        syscall(tf);
        return;
    }

    /* Unexpected exception: report, halt.  V6 sent a signal to
     * the process (SIGBUS/SIGINS/...); signal delivery needs the
     * stage-C proc/user machinery. */
    uart_puts("panic: exception cause=");
    uart_putdec((long)cause);
    uart_puts(" epc=");
    uart_puthex((ulong)tf->sepc);
    uart_puts(" tval=");
    uart_puthex(tval);
    uart_puts(" from=");
    uart_puts((tf->sstatus & SSTATUS_SPP) ? "U" : "S");
    uart_putc('\n');
    for (;;) {}
}
