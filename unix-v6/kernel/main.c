/*
 * unixmain + stage-B self-tests.  Replaces bkunix main.c (PDP-11
 * icode, ttputc ROM asm).  What runs here is listed honestly in
 * README.md: banner, RAMdisk block IO, savu/retu context switch,
 * timer + PLIC/UART interrupts, U-mode ecall syscalls.  No
 * filesystem, no scheduler, no shell yet.
 */
#include "v6f64.h"

struct proc proc[NPROC];
struct user u;
int cpid;
struct label kernel_label;
volatile long user_exit_status;
volatile int user_exited;

static char worker_stack[8192];
static struct label main_label, worker_label;
static volatile int worker_done;

void *memcpy(void *to, const void *from, ulong n)
{
    uchar *t = to; const uchar *f = from;
    while (n--) *t++ = *f++;
    return to;
}
void *memset(void *to, int c, ulong n)
{
    uchar *t = to;
    while (n--) *t++ = (uchar)c;
    return to;
}
void memzero(void *to, ulong n) { memset(to, 0, n); }

void panic(const char *s)
{
    irq_off();
    uart_puts("panic: ");
    uart_puts(s);
    uart_putc('\n');
    for (;;) __asm volatile("wfi");
}

static void worker(void)
{
    int i;
    for (i = 0; i < 3; i++) {
        uart_puts("  worker round ");
        uart_putdec(i);
        uart_putc('\n');
        if (!savu(&worker_label))
            retu(&main_label);
    }
    worker_done = 1;
    retu(&main_label);
}

static int ramdisk_test(void)
{
    static char wbuf[BSIZE], rbuf[BSIZE];
    struct buf bp;
    int i;
    for (i = 0; i < BSIZE; i++)
        wbuf[i] = (char)(i * 31 + 7);
    memzero(&bp, sizeof bp);
    bp.b_addr = wbuf; bp.b_blkno = 5; bp.b_wcount = -256;
    bp.b_flags = B_WRITE;
    fdstrategy(&bp);
    if (!(bp.b_flags & B_DONE) || (bp.b_flags & B_ERROR))
        return 0;
    memzero(rbuf, BSIZE);
    memzero(&bp, sizeof bp);
    bp.b_addr = rbuf; bp.b_blkno = 5; bp.b_wcount = -256;
    bp.b_flags = B_READ;
    fdstrategy(&bp);
    if (!(bp.b_flags & B_DONE) || (bp.b_flags & B_ERROR))
        return 0;
    for (i = 0; i < BSIZE; i++)
        if (rbuf[i] != wbuf[i])
            return 0;
    /* Out-of-range must error, not scribble. */
    memzero(&bp, sizeof bp);
    bp.b_addr = rbuf; bp.b_blkno = NRAMBLK + 10; bp.b_wcount = -256;
    bp.b_flags = B_READ;
    fdstrategy(&bp);
    return (bp.b_flags & B_ERROR) != 0;
}

void unixmain(void)
{
    int c, n;
    ulong spin;

    trap_init();
    ramdisk_init();

    uart_puts("\nV6 UNIX on F64 -- stage B skeleton\n");
    uart_puts("This product includes software developed or owned by "
              "Caldera International, Inc.\n");
    uart_puts("bkunix (LSX/Mini-Unix lineage) hand port, flat memory, "
              "no paging yet\n");
    uart_puts("kernel at "); uart_puthex(KERNBASE);
    uart_puts("  user slot "); uart_puthex(BOTUSR);
    uart_puts("-"); uart_puthex(TOPUSR);
    uart_puts("  ramdisk "); uart_putdec(NRAMBLK);
    uart_puts(" blocks x "); uart_putdec(BSIZE); uart_puts(" bytes\n");

    /* proc 0, as V6 unixmain hand-crafts it */
    proc[0].p_stat = SRUN;
    cpid = 0;
    u.u_procp = &proc[0];

    uart_puts(ramdisk_test() ? "ramdisk: write/read block 5 ok, "
                               "out-of-range errors ok\n"
                             : "ramdisk: FAIL\n");

    /* Context switch: fabricate worker label on its own stack. */
    memzero(&worker_label, sizeof worker_label);
    worker_label.ra = (long)worker;
    worker_label.sp = (long)(worker_stack + sizeof worker_stack);
    worker_done = 0;
    while (!worker_done) {
        if (!savu(&main_label))
            retu(&worker_label);
        uart_puts("  main resumed\n");
    }
    uart_puts("context switch: savu/retu ping-pong ok\n");

    /* Timer + interrupts on.  Emulator mtime counts instructions,
     * so 50000 units/tick is a short wait; wfi fast-forwards. */
    timer_init(50000);
    irq_on();
    spin = 0;
    while (ticks < 3 && spin < 20000000UL) {
        __asm volatile("wfi");
        spin++;
    }
    uart_puts("timer: ticks="); uart_putdec((long)ticks);
    uart_puts(" irqs="); uart_putdec((long)irq_count);
    uart_puts(ticks >= 3 ? " ok\n" : " FAIL (no tick)\n");

    /* UART RX via PLIC: report whatever arrived (test harness
     * may preload input); absence is not a failure. */
    uart_puts("uart rx:");
    n = 0;
    while ((c = uart_ring_getc()) >= 0) {
        uart_putc(' ');
        uart_putc(c >= 32 && c < 127 ? c : '.');
        n++;
    }
    uart_puts(n ? "\n" : " none (no input supplied)\n");

    /* U mode + ecall: proc 1 runs user_stub, exit() returns here
     * via retu(&kernel_label) in the syscall handler. */
    proc[1].p_stat = SRUN;
    cpid = 1;
    u.u_procp = &proc[1];
    user_exited = 0;
    uart_puts("entering user mode (pid 1)...\n");
    /* Copy the icode-equivalent stub into the user slot: U mode
     * cannot fetch kernel text (PMP), exactly as it should be. */
    memcpy((void *)BOTUSR, (void *)user_stub,
           (ulong)(user_end - (char *)user_stub));
    __asm volatile("fence.i");
    if (!savu(&kernel_label))
        enter_user(BOTUSR, TOPUSR - 16,
                   BOTUSR + (ulong)(user_msg - (char *)user_stub));
    cpid = 0;
    u.u_procp = &proc[0];
    uart_puts("user exit status="); uart_putdec(user_exit_status);
    uart_puts(" (expect 42 = pid 1 + 41) syscalls=");
    uart_putdec((long)syscall_count);
    uart_puts(user_exited && user_exit_status == 42 ? " ok\n" : " FAIL\n");

    uart_puts("stage B self-tests done: traps=");
    uart_putdec((long)trap_count);
    uart_puts(" ticks="); uart_putdec((long)ticks);
    uart_puts("\nnot yet: filesystem mount, scheduler, shell, paging\n");
    for (;;)
        __asm volatile("wfi");
}
