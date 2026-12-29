/* F64 Ethernet/IP simulation proof firmware entry.
 *
 * One supervisor task: bring up Ethernet/lwIP, then (listener) start
 * echo servers or (master) wait for phase commands.  Both roles then
 * serve single-byte UART commands from the host harness:
 *   S stats, T TX probe; master also 1 A 3 4 u 5 6 R 7 phases.
 * Every command ends with "DONE <cmd> PASS|FAIL" so the harness can
 * synchronise fault injection between phases.
 *
 * SPDX-License-Identifier: MIT
 */
#include "FreeRTOS.h"
#include "task.h"
#include "console.h"
#include "eth_net.h"
#include <stdint.h>

extern void f64_halt( void ) __attribute__( ( noreturn ) );

void vAssertCalled( const char * pcFile, unsigned long ulLine )
{
    taskDISABLE_INTERRUPTS();
    vConsolePrintf( "\nASSERT FAILED %s:%lu\n", pcFile, ulLine );
    f64_halt();
}

void vApplicationMallocFailedHook( void )
{
    taskDISABLE_INTERRUPTS();
    vConsolePuts( "\nMALLOC FAILED\n" );
    f64_halt();
}

void vApplicationStackOverflowHook( TaskHandle_t xTask, char * pcTaskName )
{
    ( void ) xTask;
    taskDISABLE_INTERRUPTS();
    vConsolePrintf( "\nSTACK OVERFLOW in %s\n", pcTaskName );
    f64_halt();
}

void vApplicationGetIdleTaskMemory( StaticTask_t ** ppxIdleTaskTCBBuffer,
                                    StackType_t ** ppxIdleTaskStackBuffer,
                                    configSTACK_DEPTH_TYPE * pulIdleTaskStackSize )
{
    static StaticTask_t xIdleTaskTCB;
    static StackType_t xIdleTaskStack[ configMINIMAL_STACK_SIZE ];
    *ppxIdleTaskTCBBuffer = &xIdleTaskTCB;
    *ppxIdleTaskStackBuffer = xIdleTaskStack;
    *pulIdleTaskStackSize = configMINIMAL_STACK_SIZE;
}

void vApplicationGetTimerTaskMemory( StaticTask_t ** ppxTimerTaskTCBBuffer,
                                     StackType_t ** ppxTimerTaskStackBuffer,
                                     configSTACK_DEPTH_TYPE * pulTimerTaskStackSize )
{
    static StaticTask_t xTimerTaskTCB;
    static StackType_t xTimerTaskStack[ configTIMER_TASK_STACK_DEPTH ];
    *ppxTimerTaskTCBBuffer = &xTimerTaskTCB;
    *ppxTimerTaskStackBuffer = xTimerTaskStack;
    *pulTimerTaskStackSize = configTIMER_TASK_STACK_DEPTH;
}

void vApplicationIdleHook( void )
{
    __asm volatile ( "wfi" );
}

static void vSupervisorTask( void * pv )
{
    ( void ) pv;
    vConsolePrintf( "%s: FreeRTOS %s tick %d Hz heap %lu\n",
                    ROLE_NAME, tskKERNEL_VERSION_NUMBER, configTICK_RATE_HZ,
                    ( unsigned long ) xPortGetFreeHeapSize() );
    xEthBringup();
#ifndef ROLE_MASTER
    vEthStartServers();
#endif
    vConsolePrintf( "READY %s\n", ROLE_NAME );

    for( ;; )
    {
        int iCmd = xConsoleGetc();
        int xFailures = 0;
        if( iCmd < 0 || iCmd == '\r' || iCmd == '\n' )
        {
            continue;
        }
        switch( iCmd )
        {
            case 'S':
                vEthPrintStats();
                break;
            case 'T':
                xFailures = ( xEthTxProbe() > 0 ) ? 0 : 1;
                break;
#ifdef ROLE_MASTER
            case '1': xFailures = xPhaseArp(); break;
            case 'A': xFailures = xPhaseArpCheck(); break;
            case '3': xFailures = xPhasePing(); break;
            case '4': xFailures = xPhaseUdp(); break;
            case 'u': xFailures = xPhaseUdpOne(); break;
            case '5': xFailures = xPhaseTcp( 4096U ); break;
            case '6': xFailures = xPhaseTcp( 65536U ); break;
            case 'R': xFailures = xPhaseTcp( 4096U ); break;
            case '7': xFailures = xPhaseSoak(); break;
#endif
            default:
                vConsolePrintf( "%s: unknown command %c\n", ROLE_NAME, iCmd );
                xFailures = 1;
                break;
        }
        vConsolePrintf( "DONE %c %s\n", iCmd,
                        xFailures == 0 ? "PASS" : "FAIL" );
    }
}

int main( void )
{
    vConsoleInit();
    vConsolePrintf( "\nF64 Ethernet sim proof: %s (emulator only)\n", ROLE_NAME );
    xTaskCreate( vSupervisorTask, "supervisor", 2048, NULL, 4, NULL );
    vTaskStartScheduler();
    vConsolePuts( "scheduler returned!\n" );
    f64_halt();
    return 0;
}
