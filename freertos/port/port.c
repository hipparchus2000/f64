/*
 * F64 FreeRTOS port: scheduler start, initial task frames, tick and
 * external-interrupt handling.  See portmacro.h for the design and
 * portASM.S for the context frame layout.
 *
 * Hardware contract (f64 repo DECISIONS #17/#27, simulation SoC map):
 *   UART   data 0x10000000 (TX write / RX read), status +8 (bit0 RX)
 *   Timer  mtime 0x10001000, msip[0] +0x10, mtimecmp[0] +0x40,
 *          nominal 10 MHz (in the emulator mtime counts instructions,
 *          so one 1 kHz tick = 10000 instructions; on FPGA/silicon it
 *          is whatever clock the board feeds the timer, and
 *          F64_MTIME_FREQ_HZ must match it)
 *   PLIC   base 0x10003000, priority[src] at +8*src, context 0
 *          enable +0x1000, threshold +0x1008, claim/complete +0x1010;
 *          source 1 = UART RX, 7 = Ethernet
 *
 * SPDX-License-Identifier: MIT
 */

#include "FreeRTOS.h"
#include "task.h"

/*-----------------------------------------------------------*/
/* MMIO                                                      */
/*-----------------------------------------------------------*/
#define F64_UART_DATA        ( *( volatile unsigned char * ) 0x10000000ULL )
#define F64_UART_STATUS      ( *( volatile uint64_t * ) 0x10000008ULL )
#define F64_MTIME            ( *( volatile uint64_t * ) 0x10001000ULL )
#define F64_MSIP0            ( *( volatile uint64_t * ) 0x10001010ULL )
#define F64_MTIMECMP0        ( *( volatile uint64_t * ) 0x10001040ULL )
#define F64_PLIC_BASE        0x10003000ULL
#define F64_PLIC_PRIORITY( src ) \
    ( *( volatile uint32_t * ) ( F64_PLIC_BASE + 8ULL * ( src ) ) )
#define F64_PLIC_ENABLE0     ( *( volatile uint32_t * ) ( F64_PLIC_BASE + 0x1000ULL ) )
#define F64_PLIC_THRESHOLD0  ( *( volatile uint32_t * ) ( F64_PLIC_BASE + 0x1008ULL ) )
#define F64_PLIC_CLAIM0      ( *( volatile uint32_t * ) ( F64_PLIC_BASE + 0x1010ULL ) )

#define F64_PLIC_SRC_UART    1U
#define F64_PLIC_SRC_ETH     7U

#ifndef F64_MTIME_FREQ_HZ
    #define F64_MTIME_FREQ_HZ    10000000ULL
#endif
#define F64_TICK_PERIOD      ( F64_MTIME_FREQ_HZ / ( uint64_t ) configTICK_RATE_HZ )

/* sie bits (same positions as RISC-V): SS=1, ST=5, SE=9. */
#define F64_SIE_SS           ( 1ULL << 1 )
#define F64_SIE_ST           ( 1ULL << 5 )
#define F64_SIE_SE           ( 1ULL << 9 )

/* sstatus bits (F64 positions): SIE=0, SPIE=1, SPP=2. */
#define F64_SSTATUS_SPIE     ( 1ULL << 1 )

extern void f64_trap_entry( void );
extern void f64_restore_context( void ) __attribute__( ( noreturn ) );
extern void f64_halt( void ) __attribute__( ( noreturn ) );
extern char __trap_stack_top;
extern void * volatile pxCurrentTCB;    /* defined in tasks.c */

volatile UBaseType_t uxCriticalNesting = 0;

/* Counters the demo/tests read back as evidence. */
volatile uint64_t ullPortTickInterrupts = 0;
volatile uint64_t ullPortYieldTraps = 0;
volatile uint64_t ullPortExternalInterrupts = 0;
volatile uint64_t ullPortMissedTicks = 0;

/* Application interrupt hooks (weak: default drains and discards).
 * Return pdTRUE via pxHigherPriorityTaskWoken if a wakeup needs a
 * context switch; the port performs it after the PLIC complete. */
__attribute__( ( weak ) ) void vApplicationUARTInterruptHandler( BaseType_t * pxHigherPriorityTaskWoken )
{
    ( void ) pxHigherPriorityTaskWoken;
    while( ( F64_UART_STATUS & 1ULL ) != 0 )
    {
        ( void ) F64_UART_DATA;
    }
}

__attribute__( ( weak ) ) void vApplicationEthernetInterruptHandler( BaseType_t * pxHigherPriorityTaskWoken )
{
    ( void ) pxHigherPriorityTaskWoken;
}

/*-----------------------------------------------------------*/
static void prvPortUartPuts( const char * pc )
{
    while( *pc != '\0' )
    {
        F64_UART_DATA = ( unsigned char ) *pc++;
    }
}

static void prvPortUartPutHex( uint64_t ull )
{
    int i;
    prvPortUartPuts( "0x" );
    for( i = 60; i >= 0; i -= 4 )
    {
        unsigned int digit = ( unsigned int ) ( ( ull >> i ) & 0xFULL );
        F64_UART_DATA = ( unsigned char ) ( digit < 10 ? '0' + digit : 'a' + digit - 10 );
    }
}

static void prvTaskExitError( void )
{
    /* A task function returned: that is a programming error. */
    portDISABLE_INTERRUPTS();
    prvPortUartPuts( "\r\n[F64 port] FATAL: task function returned\r\n" );
    f64_halt();
}

/*-----------------------------------------------------------*/
StackType_t * pxPortInitialiseStack( StackType_t * pxTopOfStack,
                                     TaskFunction_t pxCode,
                                     void * pvParameters )
{
    /* Frame is 32 slots (256 bytes) ending at the (16-aligned) top
     * of the stack; layout in portASM.S. */
    uintptr_t uxTop = ( uintptr_t ) ( pxTopOfStack + 1 );
    StackType_t * pxFrame = ( StackType_t * ) ( ( uxTop - 256U ) & ~( uintptr_t ) 0xFULL );
    int i;
    uint64_t ullGp;

    for( i = 0; i < 32; i++ )
    {
        pxFrame[ i ] = 0;
    }
    __asm volatile ( "mv %0, gp" : "=r" ( ullGp ) );
    pxFrame[ 0 ] = ( StackType_t ) pxCode;              /* pc */
    pxFrame[ 1 ] = F64_SSTATUS_SPIE;                    /* ERET enables SIE */
    pxFrame[ 2 ] = ( StackType_t ) prvTaskExitError;    /* ra */
    pxFrame[ 3 ] = ullGp;                               /* gp */
    pxFrame[ 10 ] = ( StackType_t ) pvParameters;       /* a0 */
    return pxFrame;
}

/*-----------------------------------------------------------*/
BaseType_t xPortStartScheduler( void )
{
    uxCriticalNesting = 0;

    /* Trap vector (direct mode), trap stack in sscratch. */
    __asm volatile ( "csrw stvec, %0" :: "r" ( ( uint64_t ) f64_trap_entry ) );
    __asm volatile ( "csrw sscratch, %0" :: "r" ( ( uint64_t ) &__trap_stack_top ) );

    /* PLIC: UART + Ethernet sources, priority 1, threshold 0. */
    F64_PLIC_PRIORITY( F64_PLIC_SRC_UART ) = 1;
    F64_PLIC_PRIORITY( F64_PLIC_SRC_ETH ) = 1;
    F64_PLIC_THRESHOLD0 = 0;
    F64_PLIC_ENABLE0 = ( 1U << F64_PLIC_SRC_UART ) | ( 1U << F64_PLIC_SRC_ETH );

    /* First tick one period from now; software interrupt cleared. */
    F64_MSIP0 = 0;
    F64_MTIMECMP0 = F64_MTIME + F64_TICK_PERIOD;

    __asm volatile ( "csrw sie, %0" :: "r" ( F64_SIE_SS | F64_SIE_ST | F64_SIE_SE ) );

    /* Restore the first task; never returns.  Interrupts come on
     * via the frame's SPIE bit at ERET. */
    f64_restore_context();
    return 0;
}

void vPortEndScheduler( void )
{
    portDISABLE_INTERRUPTS();
    prvPortUartPuts( "\r\n[F64 port] scheduler ended\r\n" );
    f64_halt();
}

/*-----------------------------------------------------------*/
/* Called from f64_trap_entry on the trap stack, interrupts off,
 * task context already saved.  May switch pxCurrentTCB; the restore
 * path in portASM.S then resumes whichever task is current. */
void f64_trap_handler( void )
{
    uint64_t ullCause, ullEpc, ullTval;
    __asm volatile ( "csrr %0, scause" : "=r" ( ullCause ) );
    __asm volatile ( "csrr %0, sepc" : "=r" ( ullEpc ) );
    __asm volatile ( "csrr %0, stval" : "=r" ( ullTval ) );

    if( ( ullCause >> 63 ) != 0 )
    {
        uint64_t ullCode = ullCause & 0xFFULL;

        if( ullCode == 5 )    /* supervisor timer */
        {
            BaseType_t xSwitch = pdFALSE;
            uint64_t ullCmp = F64_MTIMECMP0 + F64_TICK_PERIOD;
            uint64_t ullNow = F64_MTIME;
            ullPortTickInterrupts++;
            /* Catch up if the handler was delayed past a whole
             * period: deliver each elapsed tick to the kernel so
             * delays stay honest, count them as missed. */
            while( ullCmp <= ullNow )
            {
                ullPortMissedTicks++;
                if( xTaskIncrementTick() != pdFALSE )
                {
                    xSwitch = pdTRUE;
                }
                ullCmp += F64_TICK_PERIOD;
            }
            F64_MTIMECMP0 = ullCmp;
            if( xTaskIncrementTick() != pdFALSE )
            {
                xSwitch = pdTRUE;
            }
            if( xSwitch != pdFALSE )
            {
                vTaskSwitchContext();
            }
        }
        else if( ullCode == 9 )    /* supervisor external (PLIC) */
        {
            BaseType_t xWoken = pdFALSE;
            uint32_t ulSrc;
            ullPortExternalInterrupts++;
            while( ( ulSrc = F64_PLIC_CLAIM0 ) != 0 )
            {
                if( ulSrc == F64_PLIC_SRC_UART )
                {
                    vApplicationUARTInterruptHandler( &xWoken );
                }
                else if( ulSrc == F64_PLIC_SRC_ETH )
                {
                    vApplicationEthernetInterruptHandler( &xWoken );
                }
                F64_PLIC_CLAIM0 = ulSrc;    /* complete */
            }
            if( xWoken != pdFALSE )
            {
                vTaskSwitchContext();
            }
        }
        else if( ullCode == 1 )    /* supervisor software: yield */
        {
            F64_MSIP0 = 0;
            vTaskSwitchContext();
        }
        else
        {
            prvPortUartPuts( "\r\n[F64 port] FATAL: unknown interrupt cause " );
            prvPortUartPutHex( ullCause );
            prvPortUartPuts( "\r\n" );
            f64_halt();
        }
    }
    else if( ullCause == 9 )    /* ECALL from S: portYIELD */
    {
        /* pxCurrentTCB->pxTopOfStack is the frame; slot 0 is the
         * resume pc.  Skip the ecall instruction.  (TCB layout:
         * pxTopOfStack is the first member, as every FreeRTOS port
         * assumes.) */
        StackType_t ** ppxTopOfStack = ( StackType_t ** ) pxCurrentTCB;
        ( *ppxTopOfStack )[ 0 ] += 4;
        ullPortYieldTraps++;
        vTaskSwitchContext();
    }
    else
    {
        prvPortUartPuts( "\r\n[F64 port] FATAL: exception cause=" );
        prvPortUartPutHex( ullCause );
        prvPortUartPuts( " epc=" );
        prvPortUartPutHex( ullEpc );
        prvPortUartPuts( " tval=" );
        prvPortUartPutHex( ullTval );
        prvPortUartPuts( "\r\n" );
        f64_halt();
    }
}

/* Run-time stats counter: raw mtime (instruction count in the
 * emulator, timer ticks on hardware). */
uint64_t ullPortRunTimeCounter( void )
{
    return F64_MTIME;
}
