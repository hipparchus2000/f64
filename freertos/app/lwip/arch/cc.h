/*
 * lwIP compiler/architecture definitions for clang RV64-shape ->
 * F64 (little-endian, 64-bit, naturally aligned accesses only).
 * SPDX-License-Identifier: MIT
 */
#ifndef LWIP_ARCH_CC_H
#define LWIP_ARCH_CC_H

#include <stdint.h>
#include <stddef.h>

typedef uint8_t  u8_t;
typedef int8_t   s8_t;
typedef uint16_t u16_t;
typedef int16_t  s16_t;
typedef uint32_t u32_t;
typedef int32_t  s32_t;
typedef uintptr_t mem_ptr_t;

#define BYTE_ORDER LITTLE_ENDIAN

/* lwIP's printf-style diagnostics go to the UART console. */
extern void vConsolePrintf( const char * pcFmt, ... );
extern void vAssertCalled( const char * pcFile, unsigned long ulLine );
#define LWIP_PLATFORM_DIAG( x )    do { vConsolePrintf x; } while( 0 )
#define LWIP_PLATFORM_ASSERT( x )  do { vConsolePrintf( "lwIP assert: %s\n", x ); \
                                        vAssertCalled( __FILE__, __LINE__ ); } while( 0 )

#define LWIP_NO_STDINT_H    0
#define LWIP_NO_LIMITS_H    1
#define LWIP_NO_UNISTD_H    1
#define LWIP_NO_CTYPE_H     1
#define INT_MAX             2147483647
#define INT_MIN             ( -2147483647 - 1 )
#define UINT_MAX            4294967295U

/* errno values + variable provided by lwIP (single global; the demo
 * uses sockets from a couple of tasks -- a real product wants
 * thread-local errno). */
#define LWIP_PROVIDE_ERRNO  1

#endif /* LWIP_ARCH_CC_H */
