/*
 * Timer -- replaces bkunix clock.c hardware half (BK timer at
 * 0177706, uptime() fraction arithmetic).  The V6 clock() policy
 * half (time++, alarm signals) is kept in shape: clock_tick()
 * below.  SoC timer: mtime/mtimecmp MMIO; in the emulator mtime
 * counts instructions, on FPGA it is the board timer clock --
 * TIMER_PERIOD is in mtime units either way and must be matched
 * to the board for a true 100 Hz (stage C/hardware).
 */
#include "v6f64.h"

volatile ulong ticks;
volatile long time_sec;
static ulong period_units;
#define TICKS_PER_SEC 100

void timer_init(ulong period)
{
    period_units = period;
    MSIP0 = 0;
    MTIMECMP0 = MTIME + period;
}

void timer_irq(void)
{
    ulong cmp = MTIMECMP0 + period_units;
    /* Catch up if delayed past a whole period. */
    while (cmp <= MTIME)
        cmp += period_units;
    MTIMECMP0 = cmp;
    ticks++;wakeup_chan((void*)0x10000000UL);for(int i=0;i<NPROC;i++)wakeup_chan(&proc[i]); /* lost-wakeup guard */
    if (ticks % TICKS_PER_SEC == 0)
        clock_tick();
}

/* V6 clock(1): advance time, fire alarm-clock signals. */
void clock_tick(void)
{
    int i;
    time_sec++;
    for (i = 0; i < NPROC; i++) {
        if (proc[i].p_clktim) {
            if (--proc[i].p_clktim == 0)
                proc[i].p_sig = 14;     /* SIGCLK; psignal() stage C */
        }
    }
}
