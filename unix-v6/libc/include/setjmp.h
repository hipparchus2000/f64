/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SETJMP_H_
#define _SETJMP_H_ 1
/* ra, sp, s0..s11 = 14 longs.  bkunix jmp_buf was int[3]
 * (r2..r4-ish PDP state) -- far too small under LP64. */
typedef long jmp_buf[14];
int setjmp(jmp_buf);
void longjmp(jmp_buf, int);
#endif
