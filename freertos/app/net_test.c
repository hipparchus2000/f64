/*
 * BSD network stack on FreeRTOS/F64: lwIP assessment + prototype.
 *
 * Choice: lwIP over FreeRTOS+TCP.  Reasons: lwIP is BSD-3-Clause,
 * has a maintained FreeRTOS sys_arch in its contrib tree, provides
 * the BSD sockets API (FreeRTOS+TCP has its own API, not BSD), and
 * its loopback interface lets the whole stack be tested in the
 * emulator with no peer.  FreeRTOS+TCP would also work (it needs a
 * NetworkInterface driver + BufferAllocation, both straightforward
 * against the F64 MAC), but nothing about F64 favours it and the
 * task asked for a BSD stack.
 *
 * What runs here:
 *   - lwIP threaded (tcpip thread) on the FreeRTOS sys_arch port;
 *   - a real netif driver for the F64 Ethernet MAC (DECISIONS #27:
 *     PIO TX/RX windows at 0x10009000, PLIC source 7), static IP
 *     192.168.64.2/24 -- TX is exercised (ARP request, MAC counters
 *     read back); RX path is interrupt -> semaphore -> driver task
 *     -> tcpip_input, but the emulator CLI has no peer to inject
 *     frames, so RX is untested here (eth_inject exists in the
 *     emulator library for a future harness);
 *   - BSD sockets over the loopback interface: UDP echo, TCP echo
 *     (4 KiB), ICMP echo via a raw socket, all to 127.0.0.1.
 *
 * Limits: no DHCP/DNS (compiled out), IPv4 only, errno is one global
 * (see arch/cc.h), no TLS.  Silicon does not exist; emulator only.
 *
 * SPDX-License-Identifier: MIT
 */
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"
#include "console.h"
#include "net_test.h"
#include <string.h>
#include <stdint.h>

#include "lwip/tcpip.h"
#include "lwip/netif.h"
#include "lwip/etharp.h"
#include "lwip/sockets.h"
#include "lwip/inet_chksum.h"
#include "lwip/stats.h"
#include "netif/ethernet.h"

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
    pxNetif->hwaddr[ 5 ] = 0x01;
    pxNetif->mtu = 1500;
    pxNetif->flags = NETIF_FLAG_BROADCAST | NETIF_FLAG_ETHARP | NETIF_FLAG_LINK_UP;
    pxNetif->output = etharp_output;
    pxNetif->linkoutput = prvEthLinkOutput;

    ETH_MAC_LO = 0x64000002U;    /* 02:00:00:64 little-endian */
    ETH_MAC_HI = 0x0100U;        /* 00:01, byte 4 = LSB (DECISIONS #27).
                                  * Was 0x0001, which programmed the RX
                                  * filter for 02:00:00:64:01:00 and
                                  * filtered all unicast RX; found by
                                  * the two-device sim proof
                                  * (f64-ethernet-sim-proof, 29 Dec 2026). */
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
/* lwIP bring-up + socket tests                              */
/*-----------------------------------------------------------*/
unsigned int xLwipRand( void )
{
    static uint32_t ulState = 0x9E3779B9U;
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

static volatile int xUdpServerReady = 0;
static void vUdpEchoTask( void * pv )
{
    int xSock;
    struct sockaddr_in xAddr;
    char pcBuf[ 256 ];
    ( void ) pv;
    xSock = socket( AF_INET, SOCK_DGRAM, 0 );
    memset( &xAddr, 0, sizeof( xAddr ) );
    xAddr.sin_family = AF_INET;
    xAddr.sin_port = htons( 7 );
    xAddr.sin_addr.s_addr = inet_addr( "127.0.0.1" );
    bind( xSock, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    xUdpServerReady = 1;
    for( ;; )
    {
        struct sockaddr_in xFrom;
        socklen_t xFromLen = sizeof( xFrom );
        int iLen = recvfrom( xSock, pcBuf, sizeof( pcBuf ), 0,
                             ( struct sockaddr * ) &xFrom, &xFromLen );
        if( iLen > 0 )
        {
            sendto( xSock, pcBuf, iLen, 0,
                    ( struct sockaddr * ) &xFrom, xFromLen );
        }
    }
}

static volatile int xTcpServerReady = 0;
static void vTcpEchoTask( void * pv )
{
    int xListen, xConn;
    struct sockaddr_in xAddr;
    char pcBuf[ 512 ];
    ( void ) pv;
    xListen = socket( AF_INET, SOCK_STREAM, 0 );
    memset( &xAddr, 0, sizeof( xAddr ) );
    xAddr.sin_family = AF_INET;
    xAddr.sin_port = htons( 8 );
    xAddr.sin_addr.s_addr = inet_addr( "127.0.0.1" );
    bind( xListen, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
    listen( xListen, 1 );
    xTcpServerReady = 1;
    xConn = accept( xListen, NULL, NULL );
    if( xConn >= 0 )
    {
        int iLen;
        while( ( iLen = recv( xConn, pcBuf, sizeof( pcBuf ), 0 ) ) > 0 )
        {
            int iSent = 0;
            while( iSent < iLen )
            {
                int i = send( xConn, pcBuf + iSent, iLen - iSent, 0 );
                if( i <= 0 )
                {
                    break;
                }
                iSent += i;
            }
        }
        close( xConn );
    }
    close( xListen );
    vTaskDelete( NULL );
}

static int xCheck( const char * pcName, int xCond )
{
    vConsolePrintf( "%s %s\n", xCond ? "PASS" : "FAIL", pcName );
    return xCond ? 0 : 1;
}

int xNetLoopbackTest( void )
{
    int xFailures = 0;
    ip4_addr_t xIp, xMask, xGw;
    struct sockaddr_in xAddr;
    struct timeval xTimeout;

    vConsolePuts( "net: lwIP (BSD sockets) bring-up\n" );
    xTcpipReadySem = xSemaphoreCreateBinary();
    tcpip_init( vTcpipInitDone, NULL );
    xSemaphoreTake( xTcpipReadySem, portMAX_DELAY );

    /* Ethernet netif on the F64 MAC, static address. */
    xEthRxSem = xSemaphoreCreateBinary();
    IP4_ADDR( &xIp, 192, 168, 64, 2 );
    IP4_ADDR( &xMask, 255, 255, 255, 0 );
    IP4_ADDR( &xGw, 192, 168, 64, 1 );
    netif_add( &xEthNetif, &xIp, &xMask, &xGw, NULL,
               prvEthNetifInit, tcpip_input );
    netif_set_up( &xEthNetif );
    xTaskCreate( vEthRxTask, "eth-rx", 1024, NULL, 4, NULL );
    {
        uint32_t ulLink = ETH_LINK;
        vConsolePrintf( "net: eth0 192.168.64.2 MAC 02:00:00:64:00:01 link %s %lu Mb/s\n",
                        ( ulLink & 1 ) ? "up" : "down",
                        ( unsigned long ) ( ulLink >> 16 ) );
    }
    /* Exercise real TX: ARP request for the gateway.  No peer in
     * the emulator, so no reply is expected; the MAC TX counter is
     * the evidence the frame left through the PIO window. */
    {
        uint32_t ulTxBefore = ETH_COUNTER( 0 );
        LOCK_TCPIP_CORE();
        etharp_request( &xEthNetif, &xGw );
        UNLOCK_TCPIP_CORE();
        vTaskDelay( pdMS_TO_TICKS( 50 ) );
        vConsolePrintf( "net: MAC counters tx %lu rx %lu tx-err %lu rx-err %lu"
                        " filtered %lu overflow %lu\n",
                        ( unsigned long ) ETH_COUNTER( 0 ),
                        ( unsigned long ) ETH_COUNTER( 1 ),
                        ( unsigned long ) ETH_COUNTER( 2 ),
                        ( unsigned long ) ETH_COUNTER( 3 ),
                        ( unsigned long ) ETH_COUNTER( 4 ),
                        ( unsigned long ) ETH_COUNTER( 5 ) );
        xFailures += xCheck( "ethernet MAC TX (ARP request via PIO window)",
                             ETH_COUNTER( 0 ) > ulTxBefore );
    }

    xTimeout.tv_sec = 2;
    xTimeout.tv_usec = 0;

    /* UDP echo over loopback BSD sockets. */
    xTaskCreate( vUdpEchoTask, "udp-echo", 2048, NULL, 4, NULL );
    while( !xUdpServerReady )
    {
        vTaskDelay( 1 );
    }
    {
        int xSock = socket( AF_INET, SOCK_DGRAM, 0 );
        char pcBuf[ 64 ];
        const char * pcMsg = "f64-udp-loopback";
        int iLen;
        setsockopt( xSock, SOL_SOCKET, SO_RCVTIMEO, &xTimeout, sizeof( xTimeout ) );
        memset( &xAddr, 0, sizeof( xAddr ) );
        xAddr.sin_family = AF_INET;
        xAddr.sin_port = htons( 7 );
        xAddr.sin_addr.s_addr = inet_addr( "127.0.0.1" );
        sendto( xSock, pcMsg, strlen( pcMsg ), 0,
                ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
        iLen = recvfrom( xSock, pcBuf, sizeof( pcBuf ) - 1, 0, NULL, NULL );
        if( iLen > 0 )
        {
            pcBuf[ iLen ] = '\0';
        }
        vConsolePrintf( "net: UDP echo reply \"%s\" (%d bytes)\n",
                        iLen > 0 ? pcBuf : "", iLen );
        xFailures += xCheck( "BSD UDP socket echo via loopback",
                             iLen == ( int ) strlen( pcMsg ) &&
                             strcmp( pcBuf, pcMsg ) == 0 );
        close( xSock );
    }

    /* TCP echo, 4 KiB pattern. */
    xTaskCreate( vTcpEchoTask, "tcp-echo", 2048, NULL, 4, NULL );
    while( !xTcpServerReady )
    {
        vTaskDelay( 1 );
    }
    {
        static unsigned char ucTx[ 4096 ];
        static unsigned char ucRx[ 4096 ];
        int xSock = socket( AF_INET, SOCK_STREAM, 0 );
        int i, iGot = 0, xOk;
        for( i = 0; i < 4096; i++ )
        {
            ucTx[ i ] = ( unsigned char ) ( i * 31 + 7 );
        }
        setsockopt( xSock, SOL_SOCKET, SO_RCVTIMEO, &xTimeout, sizeof( xTimeout ) );
        memset( &xAddr, 0, sizeof( xAddr ) );
        xAddr.sin_family = AF_INET;
        xAddr.sin_port = htons( 8 );
        xAddr.sin_addr.s_addr = inet_addr( "127.0.0.1" );
        xOk = ( connect( xSock, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) ) == 0 );
        if( xOk )
        {
            int iSent = 0;
            while( iSent < 4096 )
            {
                int iN = send( xSock, ucTx + iSent, 4096 - iSent, 0 );
                if( iN <= 0 ) { xOk = 0; break; }
                iSent += iN;
            }
            while( xOk && iGot < 4096 )
            {
                int iN = recv( xSock, ucRx + iGot, 4096 - iGot, 0 );
                if( iN <= 0 ) { xOk = 0; break; }
                iGot += iN;
            }
        }
        vConsolePrintf( "net: TCP echo %d/4096 bytes back\n", iGot );
        xFailures += xCheck( "BSD TCP socket echo 4 KiB via loopback",
                             xOk && iGot == 4096 &&
                             memcmp( ucTx, ucRx, 4096 ) == 0 );
        close( xSock );
    }

    /* ICMP echo via raw socket. */
    {
        int xSock = socket( AF_INET, SOCK_RAW, IPPROTO_ICMP );
        unsigned char ucReq[ 64 ];
        unsigned char ucResp[ 128 ];
        int iLen, xOk = 0;
        memset( ucReq, 0, sizeof( ucReq ) );
        ucReq[ 0 ] = 8;                    /* echo request */
        ucReq[ 4 ] = 0xF6; ucReq[ 5 ] = 0x40;   /* id */
        ucReq[ 6 ] = 0;    ucReq[ 7 ] = 1;      /* seq */
        memcpy( ucReq + 8, "f64-ping", 8 );
        {
            /* inet_chksum returns the checksum in wire byte order. */
            u16_t usCsum = inet_chksum( ucReq, 16 );
            memcpy( ucReq + 2, &usCsum, 2 );
        }
        setsockopt( xSock, SOL_SOCKET, SO_RCVTIMEO, &xTimeout, sizeof( xTimeout ) );
        memset( &xAddr, 0, sizeof( xAddr ) );
        xAddr.sin_family = AF_INET;
        xAddr.sin_addr.s_addr = inet_addr( "127.0.0.1" );
        sendto( xSock, ucReq, 16, 0, ( struct sockaddr * ) &xAddr, sizeof( xAddr ) );
        /* Raw sockets on loopback also see the outgoing request;
         * read until the echo reply (type 0) or timeout.  Packets
         * include the IP header: IHL in low nibble. */
        iLen = 0;
        while( ( iLen = recvfrom( xSock, ucResp, sizeof( ucResp ), 0, NULL, NULL ) ) >= 20 )
        {
            int iIhl = ( ucResp[ 0 ] & 0x0F ) * 4;
            if( iLen >= iIhl + 16 && ucResp[ iIhl ] == 0 &&
                memcmp( ucResp + iIhl + 8, "f64-ping", 8 ) == 0 )
            {
                xOk = 1;
                break;
            }
        }
        vConsolePrintf( "net: ICMP echo reply %d bytes\n", iLen );
        xFailures += xCheck( "ICMP echo via raw socket (ping 127.0.0.1)", xOk );
        close( xSock );
    }

#if LWIP_STATS
    vConsolePrintf( "net: lwIP stats ip xmit %lu recv %lu, tcp xmit %lu recv %lu,"
                    " udp xmit %lu recv %lu, mem err %lu\n",
                    ( unsigned long ) lwip_stats.ip.xmit,
                    ( unsigned long ) lwip_stats.ip.recv,
                    ( unsigned long ) lwip_stats.tcp.xmit,
                    ( unsigned long ) lwip_stats.tcp.recv,
                    ( unsigned long ) lwip_stats.udp.xmit,
                    ( unsigned long ) lwip_stats.udp.recv,
                    ( unsigned long ) lwip_stats.mem.err );
#endif
    return xFailures;
}
