/*
 * lwIP options for FreeRTOS on F64: threaded (NO_SYS=0) with the
 * contrib FreeRTOS sys_arch, BSD sockets + netconn, IPv4, loopback
 * interface for self-test, Ethernet netif for the F64 MAC.
 * SPDX-License-Identifier: MIT
 */
#ifndef LWIPOPTS_H
#define LWIPOPTS_H

#define NO_SYS                          0
#define SYS_LIGHTWEIGHT_PROT            1
#define LWIP_COMPAT_MUTEX               0
#define LWIP_TCPIP_CORE_LOCKING         1
#define LWIP_TCPIP_CORE_LOCKING_INPUT   1

#define LWIP_IPV4                       1
#define LWIP_IPV6                       0
#define LWIP_ARP                        1
#define LWIP_ETHERNET                   1
#define LWIP_ICMP                       1
#define LWIP_RAW                        1
#define LWIP_UDP                        1
#define LWIP_TCP                        1
#define LWIP_DHCP                       0
#define LWIP_AUTOIP                     0
#define LWIP_DNS                        0
#define LWIP_NETCONN                    1
#define LWIP_SOCKET                     1
#define LWIP_NETIF_API                  1
#define LWIP_NETIF_LOOPBACK             1
#define LWIP_HAVE_LOOPIF                1
#define LWIP_NETIF_HOSTNAME             0
#define LWIP_NETIF_STATUS_CALLBACK      0
#define LWIP_NETIF_LINK_CALLBACK        0
#define LWIP_SINGLE_NETIF               0

#define MEM_ALIGNMENT                   8
#define MEM_SIZE                        ( 64 * 1024 )
#define MEMP_NUM_PBUF                   32
#define MEMP_NUM_UDP_PCB                8
#define MEMP_NUM_TCP_PCB                8
#define MEMP_NUM_TCP_PCB_LISTEN         4
#define MEMP_NUM_TCP_SEG                32
#define MEMP_NUM_NETBUF                 16
#define MEMP_NUM_NETCONN                16
#define MEMP_NUM_TCPIP_MSG_INPKT        16
#define MEMP_NUM_TCPIP_MSG_API          16
#define MEMP_NUM_SYS_TIMEOUT            16
#define PBUF_POOL_SIZE                  32
#define PBUF_POOL_BUFSIZE               1536

#define TCP_MSS                         1460
#define TCP_WND                         ( 8 * TCP_MSS )
#define TCP_SND_BUF                     ( 8 * TCP_MSS )
#define TCP_SND_QUEUELEN                32
#define LWIP_TCP_SACK_OUT               0

#define TCPIP_THREAD_NAME               "tcpip"
#define TCPIP_THREAD_STACKSIZE          4096
#define TCPIP_THREAD_PRIO               5
#define TCPIP_MBOX_SIZE                 16
#define DEFAULT_THREAD_STACKSIZE        4096
#define DEFAULT_THREAD_PRIO             4
#define DEFAULT_RAW_RECVMBOX_SIZE       8
#define DEFAULT_UDP_RECVMBOX_SIZE       8
#define DEFAULT_TCP_RECVMBOX_SIZE       16
#define DEFAULT_ACCEPTMBOX_SIZE         8

#define LWIP_STATS                      1
#define LWIP_STATS_DISPLAY              0
#define LWIP_DEBUG                      0
#define ETH_PAD_SIZE                    0
#define LWIP_CHKSUM_ALGORITHM           2
#define LWIP_RAND                       xLwipRand

unsigned int xLwipRand( void );

#endif /* LWIPOPTS_H */
