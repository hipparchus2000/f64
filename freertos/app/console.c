/* See console.h.  SPDX-License-Identifier: MIT */
#include "console.h"
#include "semphr.h"
#include <stdarg.h>
#include <stdint.h>

#define UART_DATA    ( *( volatile unsigned char * ) 0x10000000ULL )
#define UART_STATUS  ( *( volatile uint64_t * ) 0x10000008ULL )

QueueHandle_t xConsoleRxQueue = NULL;
static SemaphoreHandle_t xConsoleMutex = NULL;
static volatile uint32_t ulRxDropped = 0;

void vConsoleInit( void )
{
    xConsoleRxQueue = xQueueCreate( 512, sizeof( unsigned char ) );
    xConsoleMutex = xSemaphoreCreateMutex();
}

/* Port hook: PLIC source 1 (UART RX), called in trap context with
 * interrupts off.  Drain the UART into the queue. */
void vApplicationUARTInterruptHandler( BaseType_t * pxHigherPriorityTaskWoken )
{
    while( ( UART_STATUS & 1ULL ) != 0 )
    {
        unsigned char uc = UART_DATA;
        if( xConsoleRxQueue == NULL ||
            xQueueSendFromISR( xConsoleRxQueue, &uc, pxHigherPriorityTaskWoken ) != pdTRUE )
        {
            ulRxDropped++;
        }
    }
}

int xConsoleGetc( void )
{
    unsigned char uc;
    if( xQueueReceive( xConsoleRxQueue, &uc, portMAX_DELAY ) == pdTRUE )
    {
        return uc;
    }
    return -1;
}

void vConsolePutc( char c )
{
    if( c == '\n' )
    {
        UART_DATA = '\r';
    }
    UART_DATA = ( unsigned char ) c;
}

static void prvPutsLocked( const char * pc )
{
    while( *pc != '\0' )
    {
        vConsolePutc( *pc++ );
    }
}

static void prvPutUnsigned( uint64_t ull, unsigned int uxBase, int xUpper )
{
    char buf[ 24 ];
    int i = 0;
    if( ull == 0 )
    {
        vConsolePutc( '0' );
        return;
    }
    while( ull != 0 )
    {
        unsigned int d = ( unsigned int ) ( ull % uxBase );
        buf[ i++ ] = ( char ) ( d < 10 ? '0' + d : ( xUpper ? 'A' : 'a' ) + d - 10 );
        ull /= uxBase;
    }
    while( i > 0 )
    {
        vConsolePutc( buf[ --i ] );
    }
}

void vConsolePuts( const char * pc )
{
    if( xConsoleMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING )
    {
        xSemaphoreTake( xConsoleMutex, portMAX_DELAY );
        prvPutsLocked( pc );
        xSemaphoreGive( xConsoleMutex );
    }
    else
    {
        prvPutsLocked( pc );
    }
}

/* Minimal printf: %s %c %d %i %u %x %X with optional l/ll, %%. */
void vConsolePrintf( const char * pcFmt, ... )
{
    va_list ap;
    int xLocked = 0;
    va_start( ap, pcFmt );
    if( xConsoleMutex != NULL && xTaskGetSchedulerState() == taskSCHEDULER_RUNNING )
    {
        xSemaphoreTake( xConsoleMutex, portMAX_DELAY );
        xLocked = 1;
    }
    while( *pcFmt != '\0' )
    {
        if( *pcFmt != '%' )
        {
            vConsolePutc( *pcFmt++ );
            continue;
        }
        pcFmt++;
        int xLong = 0;
        while( *pcFmt == 'l' )
        {
            xLong++;
            pcFmt++;
        }
        char c = *pcFmt++;
        switch( c )
        {
            case 's':
            {
                const char * pc = va_arg( ap, const char * );
                prvPutsLocked( pc != NULL ? pc : "(null)" );
                break;
            }
            case 'c':
                vConsolePutc( ( char ) va_arg( ap, int ) );
                break;
            case 'd':
            case 'i':
            {
                int64_t ll = ( xLong >= 2 ) ? va_arg( ap, long long )
                             : ( xLong == 1 ) ? va_arg( ap, long )
                                              : va_arg( ap, int );
                if( ll < 0 )
                {
                    vConsolePutc( '-' );
                    prvPutUnsigned( ( uint64_t ) ( -ll ), 10, 0 );
                }
                else
                {
                    prvPutUnsigned( ( uint64_t ) ll, 10, 0 );
                }
                break;
            }
            case 'u':
            {
                uint64_t ull = ( xLong >= 2 ) ? va_arg( ap, unsigned long long )
                               : ( xLong == 1 ) ? va_arg( ap, unsigned long )
                                                : va_arg( ap, unsigned int );
                prvPutUnsigned( ull, 10, 0 );
                break;
            }
            case 'x':
            case 'X':
            {
                uint64_t ull = ( xLong >= 2 ) ? va_arg( ap, unsigned long long )
                               : ( xLong == 1 ) ? va_arg( ap, unsigned long )
                                                : va_arg( ap, unsigned int );
                prvPutUnsigned( ull, 16, c == 'X' );
                break;
            }
            case '%':
                vConsolePutc( '%' );
                break;
            case '\0':
                pcFmt--;
                break;
            default:
                vConsolePutc( '%' );
                vConsolePutc( c );
                break;
        }
    }
    va_end( ap );
    if( xLocked )
    {
        xSemaphoreGive( xConsoleMutex );
    }
}
