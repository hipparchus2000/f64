/*
 * DOS on top of FreeRTOS on F64 -- feasible shell task.
 *
 * Honest scope: this is a DOS-style command shell (DIR/HELP/VER/CLS/
 * TYPE/ECHO plus TASKS/HEAP/UPTIME into the RTOS) running as an
 * ordinary FreeRTOS task, reading the UART through the RX queue the
 * PLIC interrupt handler fills.  It is not the full F00 DOS: the
 * 32-program DOS port (f64-dos-browser) is a standalone bare-metal
 * image with its own screen/keyboard model; running those programs
 * as tasks would need them rebuilt as relocatable task images with a
 * DOS API shim (INT-style services -> queue/semaphore calls), which
 * is assessed in README.md but not claimed here.  The file table
 * below mirrors the F00 DOS directory listing; only README.TXT has
 * real contents in this image.
 *
 * SPDX-License-Identifier: MIT
 */
#include "FreeRTOS.h"
#include "task.h"
#include "console.h"
#include "dos_shell.h"
#include <string.h>

struct DosFile
{
    const char * pcName;
    unsigned int uxSize;
    const char * pcText;    /* NULL: listed, no contents in this image */
};

static const char pcReadme[] =
    "F00 DOS shell on FreeRTOS on F64.\n"
    "The full 32-program F00 DOS runs standalone in the browser\n"
    "simulator (f64-dos-browser); this task is the DOS command\n"
    "shell hosted on the RTOS: it blocks on the UART RX queue,\n"
    "so the CPU idles in WFI between keystrokes and other tasks\n"
    "preempt it freely.  Try TASKS, HEAP and UPTIME.\n";

static const struct DosFile xFiles[] = {
    { "DOS.SYS",     16384, NULL },
    { "DIRECT.F00",    406, NULL },
    { "HANGMAN.F00",   686, NULL },
    { "GUESS.F00",     406, NULL },
    { "WUMPUS.F00",    992, NULL },
    { "QUIZ.F00",      590, NULL },
    { "BANNER.F00",    324, NULL },
    { "MONITOR.F00",  1060, NULL },
    { "EDIT.F00",     8684, NULL },
    { "VI.F00",       9726, NULL },
    { "CALC.F00",     9366, NULL },
    { "BASIC.F00",   10366, NULL },
    { "FORTH.F00",    9694, NULL },
    { "ADVENT.F00",  10890, NULL },
    { "TREK.F00",     8774, NULL },
    { "SNAKE.F00",    7156, NULL },
    { "BLOCKS.F00",   7396, NULL },
    { "GALAXIAN.F00", 7804, NULL },
    { "PACMAN.F00",   8758, NULL },
    { "README.TXT",    0,   pcReadme },
    { NULL, 0, NULL }
};

static int xEqNoCase( const char * pcA, const char * pcB )
{
    while( *pcA != '\0' && *pcB != '\0' )
    {
        char a = *pcA++, b = *pcB++;
        if( a >= 'a' && a <= 'z' ) { a = ( char ) ( a - 32 ); }
        if( b >= 'a' && b <= 'z' ) { b = ( char ) ( b - 32 ); }
        if( a != b ) { return 0; }
    }
    return *pcA == *pcB;
}

static const char * pcSkipSpaces( const char * pc )
{
    while( *pc == ' ' )
    {
        pc++;
    }
    return pc;
}

static void vCmdDir( void )
{
    int i, n = 0;
    unsigned long ulTotal = 0;
    vConsolePuts( " Volume in drive A is F00DOS\n Directory of A:\\\n\n" );
    for( i = 0; xFiles[ i ].pcName != NULL; i++ )
    {
        unsigned int uxSize = xFiles[ i ].uxSize;
        if( xFiles[ i ].pcText != NULL )
        {
            uxSize = ( unsigned int ) strlen( xFiles[ i ].pcText );
        }
        vConsolePrintf( "%s", xFiles[ i ].pcName );
        {
            size_t uxPad = 16 - strlen( xFiles[ i ].pcName );
            while( uxPad-- != 0 )
            {
                vConsolePutc( ' ' );
            }
        }
        vConsolePrintf( "%u\n", uxSize );
        n++;
        ulTotal += uxSize;
    }
    vConsolePrintf( "%d file(s)  %lu bytes\n", n, ulTotal );
}

static void vCmdType( const char * pcArg )
{
    int i;
    pcArg = pcSkipSpaces( pcArg );
    for( i = 0; xFiles[ i ].pcName != NULL; i++ )
    {
        if( xEqNoCase( pcArg, xFiles[ i ].pcName ) )
        {
            if( xFiles[ i ].pcText != NULL )
            {
                vConsolePuts( xFiles[ i ].pcText );
            }
            else
            {
                vConsolePrintf( "%s: listed in the DOS directory, but its "
                                "contents are in the standalone DOS image, "
                                "not this RTOS image.\n", xFiles[ i ].pcName );
            }
            return;
        }
    }
    vConsolePuts( "File not found\n" );
}

static void vCmdTasks( void )
{
    TaskStatus_t xStatus[ 16 ];
    UBaseType_t uxCount, i;
    uint64_t ullTotalRunTime = 0;
    uxCount = uxTaskGetSystemState( xStatus, 16, &ullTotalRunTime );
    vConsolePrintf( "%lu tasks, total run time %llu (mtime units)\n",
                    ( unsigned long ) uxCount,
                    ( unsigned long long ) ullTotalRunTime );
    vConsolePuts( "name            prio state stack-free run-time\n" );
    for( i = 0; i < uxCount; i++ )
    {
        const char * pcState = "?";
        switch( xStatus[ i ].eCurrentState )
        {
            case eRunning:   pcState = "running"; break;
            case eReady:     pcState = "ready";   break;
            case eBlocked:   pcState = "blocked"; break;
            case eSuspended: pcState = "susp";    break;
            case eDeleted:   pcState = "deleted"; break;
            default: break;
        }
        vConsolePrintf( "%s", xStatus[ i ].pcTaskName );
        {
            size_t uxPad = 16 - strlen( xStatus[ i ].pcTaskName );
            while( uxPad-- != 0 )
            {
                vConsolePutc( ' ' );
            }
        }
        vConsolePrintf( "%lu    %s", ( unsigned long ) xStatus[ i ].uxCurrentPriority, pcState );
        {
            size_t uxPad = 8 - strlen( pcState );
            while( uxPad-- != 0 )
            {
                vConsolePutc( ' ' );
            }
        }
        vConsolePrintf( "%lu        %llu\n",
                        ( unsigned long ) xStatus[ i ].usStackHighWaterMark,
                        ( unsigned long long ) xStatus[ i ].ulRunTimeCounter );
    }
}

static void vExecute( char * pcLine )
{
    char * pcArg = pcLine;
    while( *pcArg != '\0' && *pcArg != ' ' )
    {
        pcArg++;
    }
    if( *pcArg == ' ' )
    {
        *pcArg++ = '\0';
    }

    if( pcLine[ 0 ] == '\0' )
    {
    }
    else if( xEqNoCase( pcLine, "DIR" ) )
    {
        vCmdDir();
    }
    else if( xEqNoCase( pcLine, "HELP" ) )
    {
        vConsolePuts( "DIR HELP VER CLS TYPE <file> ECHO <text>\n"
                      "TASKS HEAP UPTIME\n" );
    }
    else if( xEqNoCase( pcLine, "VER" ) )
    {
        vConsolePuts( "F00 DOS shell on FreeRTOS (F64 port, emulator)\n" );
    }
    else if( xEqNoCase( pcLine, "CLS" ) )
    {
        vConsolePuts( "\x1b[2J\x1b[H" );
    }
    else if( xEqNoCase( pcLine, "TYPE" ) )
    {
        vCmdType( pcArg );
    }
    else if( xEqNoCase( pcLine, "ECHO" ) )
    {
        vConsolePrintf( "%s\n", pcSkipSpaces( pcArg ) );
    }
    else if( xEqNoCase( pcLine, "TASKS" ) )
    {
        vCmdTasks();
    }
    else if( xEqNoCase( pcLine, "HEAP" ) )
    {
        vConsolePrintf( "heap free %lu bytes, minimum ever %lu bytes\n",
                        ( unsigned long ) xPortGetFreeHeapSize(),
                        ( unsigned long ) xPortGetMinimumEverFreeHeapSize() );
    }
    else if( xEqNoCase( pcLine, "UPTIME" ) )
    {
        vConsolePrintf( "uptime %llu ticks (%llu ms at %d Hz)\n",
                        ( unsigned long long ) xTaskGetTickCount(),
                        ( unsigned long long ) ( xTaskGetTickCount() * portTICK_PERIOD_MS ),
                        configTICK_RATE_HZ );
    }
    else
    {
        vConsolePrintf( "Bad command or file name: %s\n", pcLine );
    }
}

void vDosShellTask( void * pvParameters )
{
    char pcLine[ 128 ];
    ( void ) pvParameters;
    vConsolePuts( "\nF00 DOS shell task on FreeRTOS/F64. Type HELP.\n" );
    for( ;; )
    {
        int i = 0;
        vConsolePuts( "A> " );
        for( ;; )
        {
            int c = xConsoleGetc();    /* blocks: idle task runs WFI */
            if( c == '\r' || c == '\n' )
            {
                vConsolePutc( '\n' );
                break;
            }
            if( c == 8 || c == 127 )
            {
                if( i > 0 )
                {
                    i--;
                    vConsolePuts( "\b \b" );
                }
                continue;
            }
            if( c >= 32 && c < 127 && i < ( int ) sizeof( pcLine ) - 1 )
            {
                pcLine[ i++ ] = ( char ) c;
                vConsolePutc( ( char ) c );
            }
        }
        pcLine[ i ] = '\0';
        vExecute( pcLine );
    }
}
