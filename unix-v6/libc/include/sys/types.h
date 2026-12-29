/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SYS_TYPES_H_
#define _SYS_TYPES_H_ 1
/* LP64: int 32, long/pointer 64.  time_t/off_t are long (V6 long
 * was 32 bits; widening is safe for userland, on-disk fields use
 * fixed-width types in sys/fs.h instead). */
typedef long time_t;
typedef long off_t;
typedef unsigned long size_t;
typedef int pid_t;
#endif
