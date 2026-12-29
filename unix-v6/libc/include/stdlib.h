/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _STDLIB_H_
#define _STDLIB_H_ 1
#include <ansidecl.h>
#ifndef NULL
#define NULL 0
#endif
void exit(int);
void qsort(char*, int, int, int (*)());
int atoi(char*);
/* Sizes widened unsigned -> unsigned long: a 32-bit size_t
 * truncates allocations/pointer differences under LP64.  Return is void* (bkunix char* forced casts at ls/ed and
 * hid type errors); C callers assigning to char* still work. */
void *malloc(unsigned long);
void free(void*);
void *realloc(void*, unsigned long);
void *calloc(unsigned long, unsigned long);
#endif
