/* Minimal freestanding string.h; implementations in app/libc.c.
 * SPDX-License-Identifier: MIT */
#ifndef STRING_H
#define STRING_H
#include <stddef.h>
void * memcpy( void * pvDst, const void * pvSrc, size_t uxN );
void * memmove( void * pvDst, const void * pvSrc, size_t uxN );
void * memset( void * pvDst, int iVal, size_t uxN );
int memcmp( const void * pvA, const void * pvB, size_t uxN );
size_t strlen( const char * pc );
char * strcpy( char * pcDst, const char * pcSrc );
char * strncpy( char * pcDst, const char * pcSrc, size_t uxN );
int strcmp( const char * pcA, const char * pcB );
int strncmp( const char * pcA, const char * pcB, size_t uxN );
char * strcat( char * pcDst, const char * pcSrc );
#endif
