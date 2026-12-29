/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _STRING_H_
#define _STRING_H_ 1
#include <ansidecl.h>
/* Length/count returns stay int (V6 interface; buffers in this
 * userland are far below 2^31).  Flagged in AUDIT.md: do not use
 * these on unbounded data without widening first. */
int strlen(char*);
int strcmp(char*, char*);
int strncmp(char*, char*, int);
char *strcat(char*, char*);
char *strcpy(char*, char*);
char *strncat(char*, char*, int);
char *strncpy(char*, char*, int);
char *strchr(char*, int);
char *strrchr(char*, int);
int memcmp(char*, char*, int);
char *memccpy(char*, char*, int, int);
char *memchr(char*, int, int);
char *memcpy(char*, char*, int);
char *memset(char*, int, int);
#endif
