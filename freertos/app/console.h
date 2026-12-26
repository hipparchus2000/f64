/* UART console for the F64 FreeRTOS demo.  TX is polled (the SoC
 * UART is always TX-ready); RX bytes arrive via PLIC source 1 into a
 * FreeRTOS queue from the port's external-interrupt handler.
 * SPDX-License-Identifier: MIT */
#ifndef CONSOLE_H
#define CONSOLE_H

#include "FreeRTOS.h"
#include "queue.h"

void vConsoleInit( void );                 /* before scheduler starts */
void vConsolePutc( char c );
void vConsolePuts( const char * pc );
void vConsolePrintf( const char * pcFmt, ... );
/* Blocking read of one RX byte (task context). */
int xConsoleGetc( void );
extern QueueHandle_t xConsoleRxQueue;

#endif
