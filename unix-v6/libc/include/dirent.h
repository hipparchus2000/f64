/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _DIRENT_H_
#define _DIRENT_H_ 1
#include <ansidecl.h>
/* On-disk directory entry: 16 bytes fixed, do not widen. */
struct dirent {
    short d_ino;
    char d_name[14];
};
_Static_assert(sizeof(struct dirent) == 16, "dirent disk layout");
/* bkunix had #define DIR int and cast the fd to DIR* -- a
 * pointer/integer pun that only worked because both were 16
 * bits.  DIR is now a real (opaque-ish) struct. */
typedef struct _DIR { int fd; struct dirent ent; } DIR;
DIR *opendir(char*);
struct dirent *readdir(DIR*);
int closedir(DIR*);
int dirfd(DIR*);
#endif
