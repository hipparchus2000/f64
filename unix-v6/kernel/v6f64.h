/*
 * V6 (bkunix/LSX lineage) -> F64, stage B skeleton.
 *
 * This product includes software developed or owned by Caldera
 * International, Inc.  Ancient UNIX material is used under the Caldera
 * licence of 23 Jan 2002 (see Caldera-License in this directory);
 * bkunix modifications are MIT (see LICENSE.bkunix).  New F64 port
 * code in this directory is MIT, same terms as LICENSE.bkunix.
 *
 * Flat-memory first: no paging, no per-process address spaces yet.
 * Kernel and the single user stub share one address space; U mode
 * gives trap/syscall separation only, NOT memory protection.  That
 * is a deliberate stage-B simplification, recorded in README.md.
 */
#ifndef V6F64_H
#define V6F64_H

typedef unsigned long  ulong;
typedef unsigned int   uint;
typedef unsigned short ushort;
typedef unsigned char  uchar;

/* ---- F64 SoC map (emulator / simulation SoC, as in the FreeRTOS
 * port: f64-freertos/port/port.c).  Silicon does not exist yet. ---- */
#define UART_DATA    (*(volatile uchar *)0x10000000ULL)
#define UART_STATUS  (*(volatile ulong *)0x10000008ULL) /* bit0: RX ready */
#define MTIME        (*(volatile ulong *)0x10001000ULL)
#define MSIP0        (*(volatile ulong *)0x10001010ULL)
#define MTIMECMP0    (*(volatile ulong *)0x10001040ULL)
#define PLIC_BASE    0x10003000ULL
#define PLIC_PRIO(s) (*(volatile uint *)(PLIC_BASE + 8ULL*(s)))
#define PLIC_ENABLE0 (*(volatile uint *)(PLIC_BASE + 0x1000ULL))
#define PLIC_THRESH0 (*(volatile uint *)(PLIC_BASE + 0x1008ULL))
#define PLIC_CLAIM0  (*(volatile uint *)(PLIC_BASE + 0x1010ULL))
#define PLIC_SRC_UART 1U

/* sstatus bits, F64 positions (NOT RISC-V): SIE=0, SPIE=1, SPP=2.
 * SPP polarity is opposite RISC-V: 1 means previous mode was U. */
#define SSTATUS_SIE  (1UL<<0)
#define SSTATUS_SPIE (1UL<<1)
#define SSTATUS_SPP  (1UL<<2)   /* 1 = came from U */
/* sie bits, same positions as RISC-V: SS=1, ST=5, SE=9. */
#define SIE_SS (1UL<<1)
#define SIE_ST (1UL<<5)
#define SIE_SE (1UL<<9)

/* ---- flat memory map (emulator RAM 256 MiB, image at 0x100000) ---- */
#define KERNBASE  0x00100000UL
#define RAMDISK_BASE 0x00400000UL /* reserved load addr, stage C+;
                                     stage B backing store is in .bss */
#define BOTUSR    0x00800000UL  /* first user slot (flat) */
#define USRSIZ    0x00100000UL  /* 1 MiB per slot, 8 slots in PMP region */
#define TOPUSR    (BOTUSR + USRSIZ)
#define NPROC     8             /* bkunix had 3; slots are cheap flat */
#define BSIZE     512           /* V6 block size, retained */
#define NRAMBLK   256           /* 128 KiB RAMdisk root, stage C */

/* ---- proc / user: V6 names, LP64-fixed types.  The upstream
 * int p_wchan and int u_arg[5] truncate pointers on LP64; both are
 * long here.  See BLOCKERS.md class 2. ---- */
struct label {                  /* savu/retu context (callee-saved) */
    long ra, sp;
    long s[12];                 /* s0..s11 */
};
struct trapframe {              /* layout shared with trap.S */
    long sepc;                  /* [0] */
    long sstatus;               /* [1] */
    long ra, gp, tp;            /* [2..4] */
    long t0, t1, t2;            /* [5..7] */
    long s0, s1;                /* [8..9] */
    long a[8];                  /* [10..17] a0..a7 */
    long s[10];                 /* [18..27] s2..s11 */
    long t[4];                  /* [28..31] t3..t6 */
};                              /* 256 bytes; sp = frame + 256 */
struct proc {
    char p_stat;                /* SSLEEP/SRUN/SIDL/SZOMB, as V6 */
    char p_sig;
    long p_wchan;               /* was int: wait channel is a pointer */
    int  p_clktim;
    long p_size;                /* bytes (V6: words) */
    struct label p_label;       /* kernel context when switched out */
    char *p_kstack;
    char *p_ustack;
    int p_pid, p_ppid, p_xstat;
    ulong p_slot;               /* flat slot base */
    ulong p_usp;                /* saved user sp */
    struct trapframe p_tf;      /* saved user regs (fork/exec) */
    struct { int ino; uint off; int used; } p_ofile[8];
};
#define SSLEEP 1
#define SRUN   3
#define SIDL   4
#define SZOMB  5
extern struct proc proc[NPROC];
extern int cpid;                /* current pid, as bkunix */


struct user {
    struct proc *u_procp;
    struct trapframe *u_ar0;    /* was int*: saved user registers */
    long u_arg[5];              /* was int[5]: syscall args are pointers */
    char u_error;
    char u_uid;
    char u_segflg;              /* 1 = kernel-space IO */
    char *u_base;
    uint u_count;
    long u_offset;
    long u_rsav_dummy;          /* savu label now lives in proc */
};
extern struct user u;
#define EPERM 1
#define ENOENT 2
#define EIO 5
#define EBADF 9
#define EFAULT 106              /* bkunix value, retained */
#define ENOSYS_V6 100           /* bkunix nosys() fatal code */

/* ---- buf: mirrors bkunix buf.h so bio.c can link against
 * fdstrategy() unchanged in stage C.  b_wcount keeps the V6
 * convention: negative count of 16-bit words (-256 = 512 bytes). ---- */
struct buf {
    int b_flags;
    int *b_link;
    int b_wcount;
    char *b_addr;
    uint b_blkno;
    char b_dev;
    char b_error;
};
#define B_WRITE 0
#define B_READ  01
#define B_DONE  02
#define B_ERROR 04
#define B_BUSY  010
#define B_DELWRI 01000

/* uart.c */
void uart_putc(int c);
void uart_puts(const char *s);
void uart_putdec(long v);
void uart_puthex(ulong v);
int  uart_getc_poll(void);      /* -1 if none */
void uart_rx_irq(void);         /* drain RX into ring (trap context) */
int  uart_ring_getc(void);

/* timer.c */
extern volatile ulong ticks;
extern volatile long  time_sec; /* V6 `time`, seconds since epoch */
void timer_init(ulong period);
void timer_irq(void);
void clock_tick(void);          /* V6 clock() equivalent, 1 Hz part */

/* ramdisk.c */
void fdstrategy(struct buf *bp); /* name/interface retained from bkfd.c */
void ramdisk_init(void);

/* trap.c */
void trap_init(void);
void trap_handler(struct trapframe *tf);
void syscall(struct trapframe *tf);
extern volatile ulong trap_count, syscall_count, irq_count;

/* boot.S / trap.S */
void trap_entry(void);
int  savu(struct label *l);     /* 0 first return, 1 when resumed */
void retu(struct label *l) __attribute__((noreturn));
int  spl7(void);                /* returns old sstatus */
void splx(int s);
void spl0(void);
void enter_user(ulong pc, ulong sp, ulong arg) __attribute__((noreturn));
void resume_user(struct trapframe *tf, ulong usp) __attribute__((noreturn));
extern ulong cur_kstack_top;
/* fs.c */ int fs_mount(void); int namei(const char*path); int fs_isdir(int ino);
long fs_size(int ino); long fs_read(int ino,uint off,char*dst,ulong n);
/* proc.c */ void proc_init(void); void sleep_chan(void*chan); void wakeup_chan(void*chan);
void swtch(void); long do_fork(struct trapframe*tf); long do_exec(struct trapframe*tf,const char*path,char**argv);
void do_exit(int status) __attribute__((noreturn)); long do_wait(int*status);
int bad_user_ptr(ulong p,ulong n); int start_init(void);
void user_stub(void);           /* copied to user slot, runs in U mode */
extern char user_msg[], user_end[];

/* main.c */
void panic(const char *s) __attribute__((noreturn));
void *memcpy(void *to, const void *from, ulong n);
void *memset(void *to, int c, ulong n);
void memzero(void *to, ulong n);

static inline ulong rd_sstatus(void){ ulong v; __asm volatile("csrr %0,sstatus":"=r"(v)); return v; }
static inline void wr_sie(ulong v){ __asm volatile("csrw sie,%0"::"r"(v)); }
static inline void irq_on(void){ __asm volatile("csrrsi zero,sstatus,1":::"memory"); }
static inline void irq_off(void){ __asm volatile("csrrci zero,sstatus,1":::"memory"); }

#endif
