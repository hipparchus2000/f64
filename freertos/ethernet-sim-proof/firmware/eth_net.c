/* F64 Ethernet MAC driver + lwIP bring-up + listener servers +
 * master client phases for the two-device simulation proof.
 *
 * The driver is the f64-freertos net_test.c driver, parametrised by
 * role (IP/MAC) so master and listener can both run it.  See
 * eth_net.h for the addressing plan.
 *
 * SPDX-License-Identifier: MIT
 */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "console.h"
#include "eth_net.h"
#include <string.h>
#include <stdint.h>

#include "lwip/tcpip.h"
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/sockets.h"
#include "lwip/inet_chksum.h"
#include "lwip/stats.h"
#include "netif/ethernet.h"

extern volatile uint64_t ullPortMissedTicks;
extern volatile uint64_t ullPortExternalInterrupts;

/*-----------------------------------------------------------*/
/* F64 Ethernet MAC driver (DECISIONS #27)                   */
/*-----------------------------------------------------------*/
#define ETH_BASE        0x10009000ULL
#define ETH_CTRL        ( *( volatile uint32_t * ) ( ETH_BASE + 0x00 ) )
#define ETH_STATUS      ( *( volatile uint32_t * ) ( ETH_BASE + 0x08 ) )
#define ETH_IRQ_ENABLE  ( *( volatile uint32_t * ) ( ETH_BASE + 0x10 ) )
#define ETH_MAC_LO      ( *( volatile uint32_t * ) ( ETH_BASE + 0x18 ) )
#define ETH_MAC_HI      ( *( volatile uint32_t * ) ( ETH_BASE + 0x20 ) )
#define ETH_TX_LEN      ( *( volatile uint32_t * ) ( ETH_BASE + 0x28 ) )
#define ETH_TX_GO       ( *( volatile uint32_t * ) ( ETH_BASE + 0x30 ) )
#define ETH_RX_LEN      ( *( volatile uint32_t * ) ( ETH_BASE + 0x38 ) )
#define ETH_RX_ACK      ( *( volatile uint32_t * ) ( ETH_BASE + 0x40 ) )
#define ETH_LINK        ( *( volatile uint32_t * ) ( ETH_BASE + 0x48 ) )
#define ETH_COUNTER( i ) ( *( volatile uint32_t * ) ( ETH_BASE + 0x58 + 8 * ( i ) ) )
#define ETH_TX_BUF      ( ( volatile unsigned char * ) ( ETH_BASE + 0x800 ) )
#define ETH_RX_BUF      ( ( volatile unsigned char * ) ( ETH_BASE + 0x1000 ) )

#define ETH_CTRL_ENABLE   1U
#define ETH_ST_TX_BUSY    2U
#define ETH_ST_RX_READY   4U
#define ETH_ST_TX_DONE    8U
#define ETH_ST_ERROR      16U
#define ETH_IRQ_RX        1U

static struct netif xEthNetif;
static SemaphoreHandle_t xEthRxSem = NULL;
static volatile uint32_t ulEthRxFrames = 0;
static volatile uint32_t ulEthTxFrames = 0;
static volatile uint32_t ulUdpEchoCount = 0;
static volatile uint32_t ulUdpEchoBytes = 0;
static volatile uint32_t ulTcpEchoConns = 0;
static volatile uint32_t ulTcpEchoBytes = 0;

/* Port hook: PLIC source 7, trap context.  Mask the level-sensitive
 * RX source until the driver task has drained the window, or the
 * PLIC would re-interrupt immediately after complete. */
void vApplicationEthernetInterruptHandler( BaseType_t * pxHigherPriorityTaskWoken )
{
    ETH_IRQ_ENABLE &= ~ETH_IRQ_RX;
    if( xEthRxSem != NULL )
    {
        xSemaphoreGiveFromISR( xEthRxSem, pxHigherPriorityTaskWoken );
    }
}

static err_t prvEthLinkOutput( struct netif * pxNetif, struct pbuf * pxPbuf )
{
    struct pbuf * pxQ;
    uint32_t ulOffset = 0;
    int iSpin;
    ( void ) pxNetif;

    if( pxPbuf->tot_len > 1514 )
    {
        return ERR_IF;
    }
    /* One frame at a time in the PIO window; wait for the previous
     * transmission (tcpip thread context, yielding is safe). */
    for( iSpin = 0; iSpin < 100000; iSpin++ )
    {
        if( ( ETH_STATUS & ETH_ST_TX_BUSY ) == 0 )
        {
            break;
        }
        taskYIELD();
    }
    if( ( ETH_STATUS & ETH_ST_TX_BUSY ) != 0 )
    {
        return ERR_IF;
    }
    ETH_STATUS = ETH_ST_TX_DONE | ETH_ST_ERROR;    /* W1C clear */
    for( pxQ = pxPbuf; pxQ != NULL; pxQ = pxQ->next )
    {
        const unsigned char * puc = ( const unsigned char * ) pxQ->payload;
        uint32_t i;
        for( i = 0; i < pxQ->len; i++ )
        {
            ETH_TX_BUF[ ulOffset++ ] = puc[ i ];
        }
    }
    ETH_TX_LEN = pxPbuf->tot_len;
    ETH_TX_GO = 1;
    ulEthTxFrames++;
    return ERR_OK;
}

static err_t prvEthNetifInit( struct netif * pxNetif )
{
    pxNetif->name[ 0 ] = 'e';
    pxNetif->name[ 1 ] = '0';
    pxNetif->hwaddr_len = ETH_HWADDR_LEN;
    pxNetif->hwaddr[ 0 ] = 0x02;
    pxNetif->hwaddr[ 1 ] = 0x00;
    pxNetif->hwaddr[ 2 ] = 0x00;
    pxNetif->hwaddr[ 3 ] = 0x64;
    pxNetif->hwaddr[ 4 ] = 0x00;
    pxNetif->hwaddr[ 5 ] = MY_MAC_LAST;
    pxNetif->mtu = 1500;
    pxNetif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_LINK_UP;
    pxNetif->output = etharp_output;
    pxNetif->linkoutput = prvEthLinkOutput;

    ETH_MAC_LO = 0x64000002U;    /* 02:00:00:64, byte 0 = LSB */
    /* MAC bytes 4..5, byte 4 = LSB (DECISIONS #27): 00:0x is
     * 0x0x00, not 0x000x.  Writing the latter programs the filter
     * for 02:00:00:64:0x:00 and every unicast frame to the real
     * address is filtered -- the RX bug this proof found (see
     * evidence/repro-mac-hi-bug/). */
    ETH_MAC_HI = ( uint32_t ) MY_MAC_LAST << 8;
    ETH_CTRL = ETH_CTRL_ENABLE;
    ETH_IRQ_ENABLE = ETH_IRQ_RX;
    return ERR_OK;
}

static void vEthRxTask( void * pv )
{
    ( void ) pv;
    for( ;; )
    {
        xSemaphoreTake( xEthRxSem, portMAX_DELAY );
        while( ( ETH_STATUS & ETH_ST_RX_READY ) != 0 )
        {
            uint32_t ulLen = ETH_RX_LEN;
            struct pbuf * pxPbuf = NULL;
            if( ulLen >= 14 && ulLen <= 1514 )
            {
                pxPbuf = pbuf_alloc( PBUF_RAW, ( u16_t ) ulLen, PBUF_POOL );
            }
            if( pxPbuf != NULL )
            {
                unsigned char * puc = ( unsigned char * ) pxPbuf->payload;
                uint32_t i;
                /* pbuf pool buffers are contiguous for tot_len here
                 * (PBUF_POOL_BUFSIZE 1536 > max frame). */
                for( i = 0; i < ulLen; i++ )
                {
                    puc[ i ] = ETH_RX_BUF[ i ];
                }
                ETH_RX_ACK = 1;
                ulEthRxFrames++;
                if( xEthNetif.input( pxPbuf, &xEthNetif ) != ERR_OK )
                {
                    pbuf_free( pxPbuf );
                }
            }
            else
            {
                ETH_RX_ACK = 1;    /* drop */
            }
        }
        ETH_IRQ_ENABLE |= ETH_IRQ_RX;
    }
}

/*-----------------------------------------------------------*/
/* lwIP bring-up                                             */
/*-----------------------------------------------------------*/
unsigned int xLwipRand( void )
{
    /* Fixed seed per role: deterministic ISNs/ephemeral ports, and
     * the two ends do not walk the same sequence. */
#ifdef ROLE_MASTER
    static uint32_t ulState = 0x9E3779B9U;
#else
    static uint32_t ulState = 0x85EBCA6BU;
#endif
    ulState ^= ulState << 13;
    ulState ^= ulState >> 17;
    ulState ^= ulState << 5;
    return ulState;
}

static SemaphoreHandle_t xTcpipReadySem = NULL;
static void vTcpipInitDone( void * pv )
{
    ( void ) pv;
    xSemaphoreGive( xTcpipReadySem );
}

int xEthBringup( void )
{
    ip4_addr_t xIp, xMask, xGw;

    xTcpipReadySem = xSemaphoreCreateBinary();
    tcpip_init( vTcpipInitDone, NULL );
    xSemaphoreTake( xTcpipReadySem, portMAX_DELAY );

    xEthRxSem = xSemaphoreCreateBinary();
    IP4_ADDR( &xIp, 192, 168, 64, MY_IP_LAST );
    IP4_ADDR( &xMask, 255, 255, 255, 0 );
    IP4_ADDR( &xGw, 192, 168, 64, PEER_IP_LAST );
    netif_add( &xEthNetif, &xIp, &xMask, &xGw, NULL,
               prvEthNetifInit, tcpip_input );
    netif_set_default( &xEthNetif );
    netif_set_up( &xEthNetif );
    xTaskCreate( vEthRxTask, "eth-rx", 1024, NULL, 4, NULL );
    vConsolePrintf( "%s: eth0 192.168.64.%d MAC 02:00:00:64:00:%x link %s %lu Mb/s\n",
                    ROLE_NAME, MY_IP_LAST, MY_MAC_LAST,
                    ( ETH_LINK & 1 ) ? "up" : "down",
                    ( unsigned long ) ( ETH_LINK >> 16 ) );
    return 0;
}

void vEthPrintStats( void )
{
    vConsolePrintf( "STATS role=%s tx=%lu rx=%lu txerr=%lu rxerr=%lu filt=%lu ovf=%lu"
                    " drv_tx=%lu drv_rx=%lu udp_echo=%lu/%lu tcp_echo=%lu/%lu"
                    " heap=%lu heapmin=%lu missed=%llu extirq=%llu tick=%llu"
                    " ip_x=%lu ip_r=%lu ip_drop=%lu tcp_x=%lu tcp_r=%lu"
                    " udp_x=%lu udp_r=%lu memerr=%lu pbuf_used=%lu pbuf_max=%lu\n",
                    ROLE_NAME,
                    ( unsigned long ) ETH_COUNTER( 0 ),
                    ( unsigned long ) ETH_COUNTER( 1 ),
                    ( unsigned long ) ETH_COUNTER( 2 ),
                    ( unsigned long ) ETH_COUNTER( 3 ),
                    ( unsigned long ) ETH_COUNTER( 4 ),
                    ( unsigned long ) ETH_COUNTER( 5 ),
                    ( unsigned long ) ulEthTxFrames,
                    ( unsigned long ) ulEthRxFrames,
                    ( unsigned long ) ulUdpEchoCount,
                    ( unsigned long ) ulUdpEchoBytes,
                    ( unsigned long ) ulTcpEchoConns,
                    ( unsigned long ) ulTcpEchoBytes,
                    ( unsigned long ) xPortGetFreeHeapSize(),
                    ( unsigned long ) xPortGetMinimumEverFreeHeapSize(),
                    ( unsigned long long ) ullPortMissedTicks,
                    ( unsigned long long ) ullPortExternalInterrupts,
                    ( unsigned long long ) xTaskGetTickCount(),
                    ( unsigned long ) lwip_stats.ip.xmit,
                    ( unsigned long ) lwip_stats.ip.recv,
                    ( unsigned long ) lwip_stats.ip.drop,
                    ( unsigned long ) lwip_stats.tcp.xmit,
                    ( unsigned long ) lwip_stats.tcp.recv,
                    ( unsigned long ) lwip_stats.udp.xmit,
                    ( unsigned long ) lwip_stats.udp.recv,
                    ( unsigned long ) lwip_stats.mem.err,
                    ( unsigned long ) lwip_stats.memp[ MEMP_PBUF_POOL ]->used,
                    ( unsigned long ) lwip_stats.memp[ MEMP_PBUF_POOL ]->max );
}

static void prvPeerAddr( struct sockaddr_in * pxAddr, int iPort )
{
    memset( pxAddr, 0, sizeof( *pxAddr ) );
    pxAddr->sin_family = AF_INET;
    pxAddr->sin_port = htons( ( u16_t ) iPort );
    pxAddr->sin_addr.s_addr = inet_addr( PEER_IP_LAST == 1
                                         ? "192.168.64.1" : "192.168.64.2" );
}

static void prvSetTimeout( int xSock, int iSeconds )
{
    struct timeval xTimeout;
    xTimeout.tv_sec = iSeconds;
    xTimeout.tv_usec = 0;
    setsockopt( xSock, SOL_SOCKET, SO_RCVTIMEO, &xTimeout, sizeof( xTimeout ) );
    setsockopt( xSock, SOL_SOCKET, SO_SNDTIMEO, &xTimeout, sizeof( xTimeout ) );
}

int xEthTxProbe( void )
{
    int xSock = socket( AF_INET, SOCK_DGRAM, 0 );
    struct sockaddr_in xAddr;
    const char * pcMsg = "f64-tx-probe";
    int iSent;
    prvPeerAddr( &xAddr, 9 );
    iSent = sendto( xSock, pcMsg, strlen( pcMsg ), 0,
                    ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    close( xSock );
    vConsolePrintf( "%s: tx-probe sendto=%d mac_tx=%lu mac_txerr=%lu\n",
                    ROLE_NAME, iSent,
                    ( unsigned long ) ETH_COUNTER( 0 ),
                    ( unsigned long ) ETH_COUNTER( 2 ) );
    return iSent;
}

/*-----------------------------------------------------------*/
/* Listener servers (bound to the Ethernet address)          */
/*-----------------------------------------------------------*/
static volatile int xUdpServerReady = 0;
static unsigned char ucUdpBuf[ 2048 ];
static void vUdpEchoTask( void * pv )
{
    int xSock;
    struct sockaddr_in xAddr;
    ( void ) pv;
    xSock = socket( AF_INET, SOCK_DGRAM, 0 );
    memset( &xAddr, 0, sizeof( xAddr ) );
    xAddr.sin_family = AF_INET;
    xAddr.sin_port = htons( 7 );
    xAddr.sin_addr.s_addr = inet_addr( "192.168.64.2" );
    bind( xSock, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    xUdpServerReady = 1;
    for( ;; )
    {
        struct sockaddr_in xFrom;
        socklen_t xFromLen = sizeof( xFrom );
        int iLen = recvfrom( xSock, ucUdpBuf, sizeof( ucUdpBuf ), 0,
                             ( struct sockaddr * ) &xFrom, &xFromLen );
        if( iLen > 0 )
        {
            ulUdpEchoCount++;
            ulUdpEchoBytes += ( uint32_t ) iLen;
            sendto( xSock, ucUdpBuf, iLen, 0,
                    ( struct sockaddr * ) &xFrom, xFromLen );
        }
    }
}

static volatile int xTcpServerReady = 0;
static unsigned char ucTcpBuf[ 2048 ];
static void vTcpEchoTask( void * pv )
{
    int xListen;
    struct sockaddr_in xAddr;
    ( void ) pv;
    xListen = socket( AF_INET, SOCK_STREAM, 0 );
    memset( &xAddr, 0, sizeof( xAddr ) );
    xAddr.sin_family = AF_INET;
    xAddr.sin_port = htons( 8 );
    xAddr.sin_addr.s_addr = inet_addr( "192.168.64.2" );
    bind( xListen, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    listen( xListen, 2 );
    xTcpServerReady = 1;
    for( ;; )
    {
        int xConn = accept( xListen, NULL, NULL );
        int iLen;
        if( xConn < 0 )
        {
            continue;
        }
        ulTcpEchoConns++;
        while( ( iLen = recv( xConn, ucTcpBuf, sizeof( ucTcpBuf ), 0 ) ) > 0 )
        {
            int iSent = 0;
            ulTcpEchoBytes += ( uint32_t ) iLen;
            while( iSent < iLen )
            {
                int i = send( xConn, ucTcpBuf + iSent, iLen - iSent, 0 );
                if( i <= 0 )
                {
                    break;
                }
                iSent += i;
            }
            if( iSent < iLen )
            {
                break;
            }
        }
        close( xConn );
    }
}

void vEthStartServers( void )
{
    xTaskCreate( vUdpEchoTask, "udp-echo", 2048, NULL, 4, NULL );
    xTaskCreate( vTcpEchoTask, "tcp-echo", 2048, NULL, 4, NULL );
    while( !xUdpServerReady || !xTcpServerReady )
    {
        vTaskDelay( 1 );
    }
    vConsolePuts( "listener: UDP echo :7 and TCP echo :8 on 192.168.64.2\n" );
}

/*-----------------------------------------------------------*/
/* Master phases                                             */
/*-----------------------------------------------------------*/
static unsigned char ucPattern( unsigned int uxSeed, unsigned int uxIndex )
{
    return ( unsigned char ) ( uxSeed * 131U + uxIndex * 31U +
                               ( uxIndex >> 3 ) + 7U );
}

static int xCheckPattern( const unsigned char * puc, unsigned int uxSeed,
                          unsigned int uxOffset, unsigned int uxLen )
{
    unsigned int i;
    for( i = 0; i < uxLen; i++ )
    {
        if( puc[ i ] != ucPattern( uxSeed, uxOffset + i ) )
        {
            return 0;
        }
    }
    return 1;
}

static uint32_t ulFnv( const unsigned char * puc, unsigned int uxLen )
{
    uint32_t ulHash = 2166136261U;
    unsigned int i;
    for( i = 0; i < uxLen; i++ )
    {
        ulHash = ( ulHash ^ puc[ i ] ) * 16777619U;
    }
    return ulHash;
}

static int xArpCacheCheckQuiet( const char * pcWhat, int xQuiet )
{
    ip4_addr_t xPeer;
    struct eth_addr * pxEth = NULL;
    const ip4_addr_t * pxIp = NULL;
    int xOk = 0;

    IP4_ADDR( &xPeer, 192, 168, 64, PEER_IP_LAST );
    LOCK_TCPIP_CORE();
    ( void ) etharp_find_addr( &xEthNetif, &xPeer, &pxEth, &pxIp );
    if( pxEth != NULL )
    {
        xOk = ( pxEth->addr[ 0 ] == 0x02 && pxEth->addr[ 1 ] == 0x00 &&
                pxEth->addr[ 2 ] == 0x00 && pxEth->addr[ 3 ] == 0x64 &&
                pxEth->addr[ 4 ] == 0x00 &&
                pxEth->addr[ 5 ] == PEER_MAC_LAST );
        if( !xQuiet ) vConsolePrintf( "master: ARP cache %s 192.168.64.%d -> "
                        "%x:%x:%x:%x:%x:%x %s\n",
                        pcWhat, PEER_IP_LAST,
                        pxEth->addr[ 0 ], pxEth->addr[ 1 ], pxEth->addr[ 2 ],
                        pxEth->addr[ 3 ], pxEth->addr[ 4 ], pxEth->addr[ 5 ],
                        xOk ? "as expected" : "UNEXPECTED" );
    }
    else
    {
        if( !xQuiet ) vConsolePrintf( "master: ARP cache %s no entry for 192.168.64.%d\n",
                        pcWhat, PEER_IP_LAST );
    }
    UNLOCK_TCPIP_CORE();
    return xOk ? 0 : 1;
}

int xPhaseArp( void )
{
    ip4_addr_t xPeer;
    int i;
    IP4_ADDR( &xPeer, 192, 168, 64, PEER_IP_LAST );
    LOCK_TCPIP_CORE();
    etharp_request( &xEthNetif, &xPeer );
    UNLOCK_TCPIP_CORE();
    for( i = 0; i < 300; i++ )
    {
        if( xArpCacheCheckQuiet( "resolve", 1 ) == 0 )
        {
            return xArpCacheCheckQuiet( "resolve", 0 );
        }
        vTaskDelay( pdMS_TO_TICKS( 10 ) );
    }
    vConsolePuts( "master: ARP resolve timed out\n" );
    return 1;
}

int xPhaseArpCheck( void )
{
    return xArpCacheCheckQuiet( "check", 0 );
}

static int xPingOnce( int iSeq )
{
    int xSock = socket( AF_INET, SOCK_RAW, IPPROTO_ICMP );
    unsigned char ucReq[ 64 ];
    unsigned char ucResp[ 128 ];
    struct sockaddr_in xAddr;
    int iLen, xOk = 0, i;

    if( xSock < 0 )
    {
        return 1;
    }
    memset( ucReq, 0, sizeof( ucReq ) );
    ucReq[ 0 ] = 8;                    /* echo request */
    ucReq[ 4 ] = 0xF6; ucReq[ 5 ] = 0x40;   /* id */
    ucReq[ 6 ] = 0;    ucReq[ 7 ] = ( unsigned char ) iSeq;
    for( i = 0; i < 32; i++ )
    {
        ucReq[ 8 + i ] = ucPattern( 0xC0U + ( unsigned int ) iSeq,
                                    ( unsigned int ) i );
    }
    {
        u16_t usCsum = inet_chksum( ucReq, 40 );
        memcpy( ucReq + 2, &usCsum, 2 );
    }
    prvSetTimeout( xSock, 3 );
    prvPeerAddr( &xAddr, 0 );
    sendto( xSock, ucReq, 40, 0, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    while( ( iLen = recvfrom( xSock, ucResp, sizeof( ucResp ), 0,
                              NULL, NULL ) ) >= 20 )
    {
        int iIhl = ( ucResp[ 0 ] & 0x0F ) * 4;
        if( iLen >= iIhl + 40 && ucResp[ iIhl ] == 0 &&
            ucResp[ iIhl + 4 ] == 0xF6 && ucResp[ iIhl + 5 ] == 0x40 &&
            ucResp[ iIhl + 7 ] == ( unsigned char ) iSeq &&
            xCheckPattern( ucResp + iIhl + 8,
                           0xC0U + ( unsigned int ) iSeq, 0, 32 ) )
        {
            xOk = 1;
            break;
        }
    }
    close( xSock );
    vConsolePrintf( "master: ICMP echo seq=%d %s (reply %d bytes)\n",
                    iSeq, xOk ? "ok" : "FAILED", iLen );
    return xOk ? 0 : 1;
}

int xPhasePing( void )
{
    int xFailures = 0;
    int iSeq;
    for( iSeq = 1; iSeq <= 3; iSeq++ )
    {
        xFailures += xPingOnce( iSeq );
    }
    return xFailures;
}

static unsigned char ucUdpTx[ 1472 ];
static unsigned char ucUdpRx[ 1472 ];
static int xUdpEchoOnce( int xSock, unsigned int uxSize, unsigned int uxSeq )
{
    struct sockaddr_in xAddr;
    unsigned int i;
    int iLen, xOk;
    for( i = 0; i < uxSize; i++ )
    {
        ucUdpTx[ i ] = ucPattern( uxSeq, i );
    }
    prvPeerAddr( &xAddr, 7 );
    if( sendto( xSock, ucUdpTx, uxSize, 0,
                ( struct sockaddr * ) &xAddr, sizeof( xAddr ) ) != ( int ) uxSize )
    {
        vConsolePrintf( "master: UDP size=%u seq=%u sendto FAILED\n", uxSize, uxSeq );
        return 1;
    }
    iLen = recvfrom( xSock, ucUdpRx, sizeof( ucUdpRx ), 0, NULL, NULL );
    xOk = ( iLen == ( int ) uxSize &&
            memcmp( ucUdpTx, ucUdpRx, uxSize ) == 0 );
    vConsolePrintf( "master: UDP echo size=%u seq=%u %s (got %d, fnv=%x)\n",
                    uxSize, uxSeq, xOk ? "ok" : "FAILED", iLen,
                    iLen > 0 ? ulFnv( ucUdpRx, ( unsigned int ) iLen ) : 0U );
    return xOk ? 0 : 1;
}

int xPhaseUdp( void )
{
    static const unsigned int uxSizes[ 4 ] = { 1, 64, 512, 1472 };
    int xSock = socket( AF_INET, SOCK_DGRAM, 0 );
    int xFailures = 0;
    unsigned int i;
    prvSetTimeout( xSock, 3 );
    for( i = 0; i < 4; i++ )
    {
        xFailures += xUdpEchoOnce( xSock, uxSizes[ i ], 0xD0U + i );
    }
    close( xSock );
    return xFailures;
}

int xPhaseUdpOne( void )
{
    int xSock = socket( AF_INET, SOCK_DGRAM, 0 );
    int xFailures;
    prvSetTimeout( xSock, 3 );
    xFailures = xUdpEchoOnce( xSock, 64, 0xD9U );
    close( xSock );
    return xFailures;
}

static unsigned char ucTcpTx[ 4096 ];
static unsigned char ucTcpRx[ 4096 ];
int xPhaseTcp( unsigned int uxBytes )
{
    int xSock = socket( AF_INET, SOCK_STREAM, 0 );
    struct sockaddr_in xAddr;
    unsigned int uxDone = 0;
    uint32_t ulHash = 2166136261U;
    int xOk = 1;

    prvSetTimeout( xSock, 15 );
    prvPeerAddr( &xAddr, 8 );
    if( connect( xSock, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) ) != 0 )
    {
        vConsolePrintf( "master: TCP connect FAILED (bytes=%u)\n", uxBytes );
        close( xSock );
        return 1;
    }
    vConsolePrintf( "master: TCP connected, echoing %u bytes\n", uxBytes );
    while( xOk && uxDone < uxBytes )
    {
        unsigned int uxChunk = uxBytes - uxDone;
        unsigned int i, uxGot = 0;
        int iSent = 0;
        if( uxChunk > 4096U )
        {
            uxChunk = 4096U;
        }
        for( i = 0; i < uxChunk; i++ )
        {
            ucTcpTx[ i ] = ucPattern( 0xE0U, uxDone + i );
        }
        while( iSent < ( int ) uxChunk )
        {
            int iN = send( xSock, ucTcpTx + iSent,
                           ( int ) uxChunk - iSent, 0 );
            if( iN <= 0 ) { xOk = 0; break; }
            iSent += iN;
        }
        while( xOk && uxGot < uxChunk )
        {
            int iN = recv( xSock, ucTcpRx + uxGot,
                           ( int ) ( uxChunk - uxGot ), 0 );
            if( iN <= 0 ) { xOk = 0; break; }
            uxGot += ( unsigned int ) iN;
        }
        if( xOk && !xCheckPattern( ucTcpRx, 0xE0U, uxDone, uxChunk ) )
        {
            xOk = 0;
        }
        for( i = 0; i < uxGot; i++ )
        {
            ulHash = ( ulHash ^ ucTcpRx[ i ] ) * 16777619U;
        }
        uxDone += uxChunk;
    }
    vConsolePrintf( "master: TCP echo %u/%u bytes %s fnv=%x, closing\n",
                    uxDone, uxBytes, xOk ? "ok" : "FAILED", ulHash );
    close( xSock );
    vTaskDelay( pdMS_TO_TICKS( 200 ) );
    return xOk ? 0 : 1;
}

int xPhaseSoak( void )
{
    int xUdp = socket( AF_INET, SOCK_DGRAM, 0 );
    int xTcp = socket( AF_INET, SOCK_STREAM, 0 );
    struct sockaddr_in xAddr;
    int xFailures = 0;
    int i;
    size_t uxHeapBefore = xPortGetFreeHeapSize();

    prvSetTimeout( xUdp, 3 );
    prvSetTimeout( xTcp, 15 );
    prvPeerAddr( &xAddr, 8 );
    if( connect( xTcp, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) ) != 0 )
    {
        vConsolePuts( "master: soak TCP connect FAILED\n" );
        close( xUdp );
        close( xTcp );
        return 1;
    }
    for( i = 0; i < 40; i++ )
    {
        unsigned int j, uxGot = 0;
        int iSent = 0;
        xFailures += xUdpEchoOnce( xUdp, 512, 0xF0U + ( unsigned int ) i );
        for( j = 0; j < 1024U; j++ )
        {
            ucTcpTx[ j ] = ucPattern( 0xF1U,
                                      ( unsigned int ) i * 1024U + j );
        }
        while( iSent < 1024 )
        {
            int iN = send( xTcp, ucTcpTx + iSent, 1024 - iSent, 0 );
            if( iN <= 0 ) { xFailures++; break; }
            iSent += iN;
        }
        while( uxGot < 1024U )
        {
            int iN = recv( xTcp, ucTcpRx + uxGot, ( int ) ( 1024U - uxGot ), 0 );
            if( iN <= 0 ) { xFailures++; break; }
            uxGot += ( unsigned int ) iN;
        }
        if( uxGot == 1024U &&
            !xCheckPattern( ucTcpRx, 0xF1U, ( unsigned int ) i * 1024U, 1024U ) )
        {
            xFailures++;
        }
        if( ( i % 10 ) == 9 )
        {
            xFailures += xPingOnce( 10 + i / 10 );
        }
    }
    close( xTcp );
    close( xUdp );
    vTaskDelay( pdMS_TO_TICKS( 200 ) );
    vConsolePrintf( "master: soak 40x(UDP512+TCP1024)+4xICMP failures=%d"
                    " heap_before=%lu heap_after=%lu missed=%llu\n",
                    xFailures,
                    ( unsigned long ) uxHeapBefore,
                    ( unsigned long ) xPortGetFreeHeapSize(),
                    ( unsigned long long ) ullPortMissedTicks );
    return xFailures;
}
