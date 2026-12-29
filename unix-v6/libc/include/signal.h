/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SIGNAL_H_
#define _SIGNAL_H_ 1
#include <ansidecl.h>
#define NSIG 20
#define SIGHUP 1
#define SIGINT 2
#define SIGQUIT 3
#define SIGILL 4
#define SIGTRAP 5
#define SIGIOT 6
#define SIGEMT 7
#define SIGFPE 8
#define SIGKILL 9
#define SIGBUS 10
#define SIGSEGV 11
#define SIGSYS 12
#define SIGPIPE 13
#define SIGALRM 14
#define SIGTERM 15
/* Handler is a full 64-bit function pointer.  bkunix declared
 * signal(int,int) and tested handler&01 for SIG_IGN -- that
 * truncates the pointer under LP64.  SIG_IGN keeps the value 1
 * as a sentinel; compare pointers, never mask them. */
typedef void (*sighandler_t)(); /* unprototyped: V6 handlers are int()/void() */
sighandler_t signal(int, sighandler_t);
#define SIG_DFL ((sighandler_t)0)
#define SIG_IGN ((sighandler_t)1)
#endif
