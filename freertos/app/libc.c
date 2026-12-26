/* Minimal freestanding libc pieces the kernel/compiler need.
 * No heap here (heap_4 provides pvPortMalloc); no FP.
 * SPDX-License-Identifier: MIT */
#include <stddef.h>
#include <stdint.h>
#include <stdarg.h>

int errno = 0;

int abs( int x ) { return x < 0 ? -x : x; }
long labs( long x ) { return x < 0 ? -x : x; }
int atoi( const char * pc )
{
    int x = 0, xNeg = 0;
    while( *pc == ' ' ) { pc++; }
    if( *pc == '-' ) { xNeg = 1; pc++; }
    while( *pc >= '0' && *pc <= '9' ) { x = x * 10 + ( *pc++ - '0' ); }
    return xNeg ? -x : x;
}
extern void f64_halt( void ) __attribute__( ( noreturn ) );
void abort( void ) { f64_halt(); }

void * memcpy( void * pvDst, const void * pvSrc, size_t uxN )
{
    unsigned char * pucDst = ( unsigned char * ) pvDst;
    const unsigned char * pucSrc = ( const unsigned char * ) pvSrc;
    /* Word path when both aligned (the common kernel case). */
    if( ( ( ( uintptr_t ) pucDst | ( uintptr_t ) pucSrc ) & 7U ) == 0 )
    {
        uint64_t * pullDst = ( uint64_t * ) pucDst;
        const uint64_t * pullSrc = ( const uint64_t * ) pucSrc;
        while( uxN >= 8 )
        {
            *pullDst++ = *pullSrc++;
            uxN -= 8;
        }
        pucDst = ( unsigned char * ) pullDst;
        pucSrc = ( const unsigned char * ) pullSrc;
    }
    while( uxN-- != 0 )
    {
        *pucDst++ = *pucSrc++;
    }
    return pvDst;
}

void * memmove( void * pvDst, const void * pvSrc, size_t uxN )
{
    unsigned char * pucDst = ( unsigned char * ) pvDst;
    const unsigned char * pucSrc = ( const unsigned char * ) pvSrc;
    if( pucDst < pucSrc )
    {
        return memcpy( pvDst, pvSrc, uxN );
    }
    while( uxN-- != 0 )
    {
        pucDst[ uxN ] = pucSrc[ uxN ];
    }
    return pvDst;
}

void * memset( void * pvDst, int iVal, size_t uxN )
{
    unsigned char * pucDst = ( unsigned char * ) pvDst;
    unsigned char uc = ( unsigned char ) iVal;
    if( ( ( uintptr_t ) pucDst & 7U ) == 0 )
    {
        uint64_t ull = uc;
        ull |= ull << 8;
        ull |= ull << 16;
        ull |= ull << 32;
        uint64_t * pullDst = ( uint64_t * ) pucDst;
        while( uxN >= 8 )
        {
            *pullDst++ = ull;
            uxN -= 8;
        }
        pucDst = ( unsigned char * ) pullDst;
    }
    while( uxN-- != 0 )
    {
        *pucDst++ = uc;
    }
    return pvDst;
}

int memcmp( const void * pvA, const void * pvB, size_t uxN )
{
    const unsigned char * pucA = ( const unsigned char * ) pvA;
    const unsigned char * pucB = ( const unsigned char * ) pvB;
    while( uxN-- != 0 )
    {
        if( *pucA != *pucB )
        {
            return ( int ) *pucA - ( int ) *pucB;
        }
        pucA++;
        pucB++;
    }
    return 0;
}

size_t strlen( const char * pc )
{
    size_t ux = 0;
    while( pc[ ux ] != '\0' )
    {
        ux++;
    }
    return ux;
}

char * strcpy( char * pcDst, const char * pcSrc )
{
    char * pc = pcDst;
    while( ( *pc++ = *pcSrc++ ) != '\0' )
    {
    }
    return pcDst;
}

char * strncpy( char * pcDst, const char * pcSrc, size_t uxN )
{
    size_t ux = 0;
    while( ux < uxN && pcSrc[ ux ] != '\0' )
    {
        pcDst[ ux ] = pcSrc[ ux ];
        ux++;
    }
    while( ux < uxN )
    {
        pcDst[ ux++ ] = '\0';
    }
    return pcDst;
}

int strcmp( const char * pcA, const char * pcB )
{
    while( *pcA != '\0' && *pcA == *pcB )
    {
        pcA++;
        pcB++;
    }
    return ( int ) ( unsigned char ) *pcA - ( int ) ( unsigned char ) *pcB;
}

int strncmp( const char * pcA, const char * pcB, size_t uxN )
{
    while( uxN-- != 0 )
    {
        if( *pcA != *pcB || *pcA == '\0' )
        {
            return ( int ) ( unsigned char ) *pcA - ( int ) ( unsigned char ) *pcB;
        }
        pcA++;
        pcB++;
    }
    return 0;
}

char * strcat( char * pcDst, const char * pcSrc )
{
    strcpy( pcDst + strlen( pcDst ), pcSrc );
    return pcDst;
}

/* snprintf-lite: %s %c %d %i %u %x %X, optional l/ll, %%. */
static int prvSnPutc( char * pcBuf, size_t uxSize, int iPos, char c )
{
    if( pcBuf != NULL && ( size_t ) iPos + 1 < uxSize )
    {
        pcBuf[ iPos ] = c;
    }
    return iPos + 1;
}

static int prvSnUnsigned( char * pcBuf, size_t uxSize, int iPos,
                          uint64_t ull, unsigned int uxBase, int xUpper )
{
    char buf[ 24 ];
    int i = 0;
    if( ull == 0 )
    {
        return prvSnPutc( pcBuf, uxSize, iPos, '0' );
    }
    while( ull != 0 )
    {
        unsigned int d = ( unsigned int ) ( ull % uxBase );
        buf[ i++ ] = ( char ) ( d < 10 ? '0' + d : ( xUpper ? 'A' : 'a' ) + d - 10 );
        ull /= uxBase;
    }
    while( i > 0 )
    {
        iPos = prvSnPutc( pcBuf, uxSize, iPos, buf[ --i ] );
    }
    return iPos;
}

int vsnprintf( char * pcBuf, size_t uxSize, const char * pcFmt, va_list ap )
{
    int iPos = 0;
    while( *pcFmt != '\0' )
    {
        if( *pcFmt != '%' )
        {
            iPos = prvSnPutc( pcBuf, uxSize, iPos, *pcFmt++ );
            continue;
        }
        pcFmt++;
        int xLong = 0;
        while( *pcFmt == 'l' ) { xLong++; pcFmt++; }
        char c = *pcFmt++;
        switch( c )
        {
            case 's':
            {
                const char * pc = va_arg( ap, const char * );
                if( pc == NULL ) { pc = "(null)"; }
                while( *pc != '\0' )
                {
                    iPos = prvSnPutc( pcBuf, uxSize, iPos, *pc++ );
                }
                break;
            }
            case 'c':
                iPos = prvSnPutc( pcBuf, uxSize, iPos, ( char ) va_arg( ap, int ) );
                break;
            case 'd':
            case 'i':
            {
                int64_t ll = ( xLong >= 2 ) ? va_arg( ap, long long )
                             : ( xLong == 1 ) ? va_arg( ap, long )
                                              : va_arg( ap, int );
                if( ll < 0 )
                {
                    iPos = prvSnPutc( pcBuf, uxSize, iPos, '-' );
                    iPos = prvSnUnsigned( pcBuf, uxSize, iPos, ( uint64_t ) ( -ll ), 10, 0 );
                }
                else
                {
                    iPos = prvSnUnsigned( pcBuf, uxSize, iPos, ( uint64_t ) ll, 10, 0 );
                }
                break;
            }
            case 'u':
            case 'x':
            case 'X':
            {
                uint64_t ull = ( xLong >= 2 ) ? va_arg( ap, unsigned long long )
                               : ( xLong == 1 ) ? va_arg( ap, unsigned long )
                                                : va_arg( ap, unsigned int );
                iPos = prvSnUnsigned( pcBuf, uxSize, iPos, ull,
                                      c == 'u' ? 10 : 16, c == 'X' );
                break;
            }
            case '%':
                iPos = prvSnPutc( pcBuf, uxSize, iPos, '%' );
                break;
            case '\0':
                pcFmt--;
                break;
            default:
                iPos = prvSnPutc( pcBuf, uxSize, iPos, '%' );
                iPos = prvSnPutc( pcBuf, uxSize, iPos, c );
                break;
        }
    }
    if( pcBuf != NULL && uxSize > 0 )
    {
        pcBuf[ ( size_t ) iPos < uxSize ? ( size_t ) iPos : uxSize - 1 ] = '\0';
    }
    return iPos;
}

int snprintf( char * pcBuf, size_t uxSize, const char * pcFmt, ... )
{
    va_list ap;
    int iRet;
    va_start( ap, pcFmt );
    iRet = vsnprintf( pcBuf, uxSize, pcFmt, ap );
    va_end( ap );
    return iRet;
}
