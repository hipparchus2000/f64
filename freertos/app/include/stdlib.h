/* Minimal freestanding stdlib.h for the F64 FreeRTOS image.
 * Only what the kernel/app use; allocation is heap_4, not malloc.
 * SPDX-License-Identifier: MIT */
#ifndef STDLIB_H
#define STDLIB_H
#include <stddef.h>
#define EXIT_SUCCESS 0
#define EXIT_FAILURE 1
#define RAND_MAX 2147483647
int abs( int x );
long labs( long x );
int atoi( const char * pc );
void abort( void ) __attribute__( ( noreturn ) );
#endif
