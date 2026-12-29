/* F64 Ethernet/IP simulation proof firmware: shared driver + roles.
 *
 * Two builds of the same code (ROLE_MASTER / listener default) run on
 * two emulated F64 devices joined by the host harness's virtual wire.
 * Listener: 192.168.64.2, MAC 02:00:00:64:00:01, UDP/TCP echo servers
 * bound to the Ethernet address (not loopback).
 * Master:   192.168.64.1, MAC 02:00:00:64:00:02, client test script
 * driven one phase at a time by single-byte UART commands from the
 * harness, so the harness can arm fault injection between phases.
 *
 * Simulation only: nothing here claims FPGA/hardware behaviour.
 * SPDX-License-Identifier: MIT
 */
#ifndef ETH_NET_H
#define ETH_NET_H

#ifdef ROLE_MASTER
#define ROLE_NAME      "master"
#define MY_IP_LAST     1
#define PEER_IP_LAST   2
#define MY_MAC_LAST    0x02
#define PEER_MAC_LAST  0x01
#else
#define ROLE_NAME      "listener"
#define MY_IP_LAST     2
#define PEER_IP_LAST   1
#define MY_MAC_LAST    0x01
#define PEER_MAC_LAST  0x02
#endif

/* Bring up lwIP + Ethernet netif + RX driver task.  Returns 0. */
int xEthBringup( void );

/* Listener only: start UDP/TCP echo servers, wait until listening. */
void vEthStartServers( void );

/* Print one STATS line (MAC counters, driver counters, heap, missed
 * ticks, lwIP counters) for the harness to parse. */
void vEthPrintStats( void );

/* Send one UDP datagram to the peer (TX probe; used for the
 * link-down test).  Returns sendto() result. */
int xEthTxProbe( void );

/* Master phases.  Each prints its own detail lines and returns the
 * number of failures. */
int xPhaseArp( void );        /* '1' resolve peer, verify cache MAC */
int xPhaseArpCheck( void );   /* 'A' verify cache still holds peer MAC */
int xPhasePing( void );       /* '3' ICMP echo x3 over the wire */
int xPhaseUdp( void );        /* '4' UDP echo 1/64/512/1472 */
int xPhaseUdpOne( void );     /* 'u' UDP echo 64 (post-fault alive) */
int xPhaseTcp( unsigned int uxBytes ); /* '5' 4 KiB, '6' 64 KiB, 'R' 4 KiB */
int xPhaseSoak( void );       /* '7' mixed UDP+TCP+ICMP soak */

#endif
