/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _MTAB_H_
#define _MTAB_H_ 1
#include <ansidecl.h>
int openmtab(void);
int readmtab(int, int*, int*, int*, int*);
void resetmtab(int);
#endif
