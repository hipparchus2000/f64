/*
 * FreeRTOS port for the F64 CPU (Jeff Davies' 64-bit successor to the
 * F00; ISA in the f64 repo, docs/F64-ISA.md).
 *
 * F64 is deliberately RISC-V-shaped: same register ABI, same supervisor
 * CSR numbers, same trap causes.  This port therefore resembles the
 * official RISC-V port in structure, but it is written for F64:
 *   - supervisor mode only (F64 has S/U, no M mode; traps always go
 *     to S, stvec direct mode);
 *   - sstatus bit positions are F64's: SIE=bit0, SPIE=bit1, SPP=bit2
 *     (SPP polarity is opposite RISC-V: 1 means previous mode was U);
 *   - yield is ECALL from S (cause 9), tick is the SoC timer
 *     (mtime/mtimecmp MMIO, DECISIONS #17) raising supervisor timer
 *     interrupt (cause 5), external interrupts come via the PLIC-like
 *     controller (cause 9 interrupt) -- see port.c;
 *   - no FP/vector state is saved: the image is built soft-float
 *     (lp64, no F/D), sstatus.FS/VS stay 0, so any FP instruction
 *     traps illegal instead of silently corrupting another task.
 *     A task that needs FP needs the frame extended first.
 *
 * Silicon does not exist yet; this runs on the F64 emulator (golden
 * model port) and, by construction, on the RTL/FPGA when it lands.
 *
 * SPDX-License-Identifier: MIT (same licence as the FreeRTOS kernel)
 */

#ifndef PORTMACRO_H
#define PORTMACRO_H

#ifdef __cplusplus
    extern "C" {
#endif

/* Type definitions: 64-bit machine, 64-bit tick (config must agree:
 * configTICK_TYPE_WIDTH_IN_BITS = TICK_TYPE_WIDTH_64_BITS). */
#define portSTACK_TYPE           uint64_t
#define portBASE_TYPE            int64_t
#define portUBASE_TYPE           uint64_t
#define portMAX_DELAY            ( ( TickType_t ) 0xffffffffffffffffULL )
#define portPOINTER_SIZE_TYPE    uint64_t

typedef portSTACK_TYPE   StackType_t;
typedef portBASE_TYPE    BaseType_t;
typedef portUBASE_TYPE   UBaseType_t;
typedef portUBASE_TYPE   TickType_t;

#define portCHAR                   char
#define portFLOAT                  float
#define portDOUBLE                 double
#define portLONG                   long
#define portSHORT                  short

#define portTICK_TYPE_IS_ATOMIC    1

/* Architecture specifics. */
#define portSTACK_GROWTH          ( -1 )
#define portTICK_PERIOD_MS        ( ( TickType_t ) 1000 / configTICK_RATE_HZ )
#define portTICK_RATE_MS          portTICK_PERIOD_MS
#define portBYTE_ALIGNMENT        16

/* Scheduler utilities.  Yield is a synchronous ECALL trap; the trap
 * handler in portASM.S saves the full integer context on the task
 * stack and calls vTaskSwitchContext(). */
extern void vTaskSwitchContext( void );
#define portYIELD()                __asm volatile ( "ecall" ::: "memory" )
#define portEND_SWITCHING_ISR( xSwitchRequired ) \
    do { \
        if( ( xSwitchRequired ) != pdFALSE ) { vTaskSwitchContext(); } \
    } while( 0 )
#define portYIELD_FROM_ISR( x )    portEND_SWITCHING_ISR( x )

/* Critical section management.  F64 sstatus.SIE is bit 0, so the
 * CSR-immediate forms with imm5=1 clear/set exactly that bit.
 * Nesting count is global (not per-TCB): correct under the kernel's
 * rules because a task in a critical section cannot be preempted
 * (SIE=0) and must not block or yield. */
#define portCRITICAL_NESTING_IN_TCB    0

#define portDISABLE_INTERRUPTS()   __asm volatile ( "csrrci zero, sstatus, 1" ::: "memory" )
#define portENABLE_INTERRUPTS()    __asm volatile ( "csrrsi zero, sstatus, 1" ::: "memory" )

extern volatile UBaseType_t uxCriticalNesting;
#define portENTER_CRITICAL() \
    { \
        portDISABLE_INTERRUPTS(); \
        uxCriticalNesting++; \
        __asm volatile ( "" ::: "memory" ); \
    }
#define portEXIT_CRITICAL() \
    { \
        __asm volatile ( "" ::: "memory" ); \
        uxCriticalNesting--; \
        if( uxCriticalNesting == 0 ) { portENABLE_INTERRUPTS(); } \
    }

/* ISR critical sections: save/restore the previous SIE state.
 * portSET_INTERRUPT_MASK_FROM_ISR returns the old sstatus; only the
 * SIE bit is restored by portCLEAR_INTERRUPT_MASK_FROM_ISR. */
static inline __attribute__( ( always_inline ) ) UBaseType_t xPortSetInterruptMaskFromISR( void )
{
    UBaseType_t uxSaved;
    __asm volatile ( "csrrci %0, sstatus, 1" : "=r" ( uxSaved ) :: "memory" );
    return uxSaved;
}
static inline __attribute__( ( always_inline ) ) void vPortClearInterruptMaskFromISR( UBaseType_t uxSaved )
{
    if( ( uxSaved & 1ULL ) != 0 )
    {
        __asm volatile ( "csrrsi zero, sstatus, 1" ::: "memory" );
    }
}
#define portSET_INTERRUPT_MASK_FROM_ISR()        xPortSetInterruptMaskFromISR()
#define portCLEAR_INTERRUPT_MASK_FROM_ISR( x )   vPortClearInterruptMaskFromISR( x )

/* Architecture specific optimisations: ready-priority bitmap.
 * configMAX_PRIORITIES must be <= 32 (checked in FreeRTOSConfig.h). */
#ifndef configUSE_PORT_OPTIMISED_TASK_SELECTION
    #define configUSE_PORT_OPTIMISED_TASK_SELECTION    1
#endif
#if ( configUSE_PORT_OPTIMISED_TASK_SELECTION == 1 )
    #if ( configMAX_PRIORITIES > 32 )
        #error configUSE_PORT_OPTIMISED_TASK_SELECTION requires configMAX_PRIORITIES <= 32
    #endif
    #define portRECORD_READY_PRIORITY( uxPriority, uxReadyPriorities ) \
        ( uxReadyPriorities ) |= ( 1UL << ( uxPriority ) )
    #define portRESET_READY_PRIORITY( uxPriority, uxReadyPriorities ) \
        ( uxReadyPriorities ) &= ~( 1UL << ( uxPriority ) )
    #define portGET_HIGHEST_PRIORITY( uxTopPriority, uxReadyPriorities ) \
        uxTopPriority = ( 31UL - ( UBaseType_t ) __builtin_clz( ( unsigned int ) ( uxReadyPriorities ) ) )
#endif

#define portTASK_FUNCTION_PROTO( vFunction, pvParameters ) \
    void vFunction( void * pvParameters )
#define portTASK_FUNCTION( vFunction, pvParameters ) \
    void vFunction( void * pvParameters )

#define portNOP()               __asm volatile ( "nop" )
#define portINLINE              __inline
#ifndef portFORCE_INLINE
    #define portFORCE_INLINE    inline __attribute__( ( always_inline ) )
#endif
#define portMEMORY_BARRIER()    __asm volatile ( "" ::: "memory" )

#ifdef __cplusplus
    }
#endif

#endif /* PORTMACRO_H */
