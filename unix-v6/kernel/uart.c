/*
 * UART console driver -- replaces bkunix dev/bktty.c (BK-0010
 * firmware ROM calls) and the ttputc() asm in main.c.
 * TX is polled (emulator/FPGA UART accepts a byte per write);
 * RX is PLIC source 1 into a ring, drained by uart_rx_irq().
 * The V6 tty layer (tty.c clists, canonb, erase/kill) sits above
 * this in stage C; stage B is raw bytes only.
 */
#include "v6f64.h"

#define RXRING 256
static volatile uchar rxring[RXRING];
static volatile uint rxhead, rxtail;    /* head: irq writes */

void uart_putc(int c)
{
    if (c == '\n')
        UART_DATA = '\r';
    UART_DATA = (uchar)c;
}

void uart_puts(const char *s)
{
    while (*s)
        uart_putc(*s++);
}

void uart_putdec(long v)
{
    char buf[24];
    int i = 0;
    if (v < 0) { uart_putc('-'); v = -v; }
    if (v == 0) { uart_putc('0'); return; }
    while (v > 0) { buf[i++] = '0' + (v % 10); v /= 10; }
    while (i > 0)
        uart_putc(buf[--i]);
}

void uart_puthex(ulong v)
{
    int i;
    uart_puts("0x");
    for (i = 60; i >= 0; i -= 4) {
        uint d = (uint)((v >> i) & 0xf);
        uart_putc(d < 10 ? '0' + d : 'a' + d - 10);
    }
}

int uart_getc_poll(void)
{
    if (UART_STATUS & 1)
        return UART_DATA;
    return -1;
}

void uart_rx_irq(void)
{
    while (UART_STATUS & 1) {
        uchar c = UART_DATA;
        uint next = (rxhead + 1) & (RXRING - 1);
        if (next != rxtail) {           /* drop on overflow */
            rxring[rxhead] = c;
            rxhead = next;
        }
    }
    wakeup_chan((void*)0x10000000UL);
}

int uart_ring_getc(void)
{
    uchar c;
    if (rxtail == rxhead)
        return -1;
    c = rxring[rxtail];
    rxtail = (rxtail + 1) & (RXRING - 1);
    return c;
}
