/* Minimal freestanding stdio.h (snprintf only; console output is
 * vConsolePrintf).  SPDX-License-Identifier: MIT */
#ifndef STDIO_H
#define STDIO_H
#include <stddef.h>
#include <stdarg.h>
int snprintf( char * pcBuf, size_t uxSize, const char * pcFmt, ... );
int vsnprintf( char * pcBuf, size_t uxSize, const char * pcFmt, va_list ap );
#endif
