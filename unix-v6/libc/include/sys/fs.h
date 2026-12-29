/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SYS_FS_H_
#define _SYS_FS_H_ 1
#include <ansidecl.h>
/*
 * On-disk V6 filesystem structures: FIXED WIDTH, independent of
 * LP64.  bkunix declared size/time as (unsigned) long, which is
 * 4 bytes on the PDP-11 but 8 under LP64, silently breaking the
 * disk overlay df/fsck rely on.  Here they are unsigned int and
 * the sizes are asserted.  In-core-only tail fields of the
 * bkunix structs are dropped from the disk structs; fsutil-style
 * code must keep its own in-core wrapper.
 */
#define FS_BSIZE 512
#define FS_ROOT_INODE 1
#define FS_INODES_PER_BLOCK 16
struct filesys {
    unsigned short isize;
    unsigned short fsize;
    unsigned short nfree;
    unsigned short free[100];
    unsigned short ninode;
    unsigned short inode[100];
    unsigned char flock;
    unsigned char ilock;
    unsigned char fmod;
    unsigned char ronly;
    unsigned int time;          /* was unsigned long (PDP: 32-bit) */
};
#define FS_SUPERB_SIZE (2*208)
struct inode {
    unsigned short mode;
    unsigned char nlink;
    unsigned char uid;
    unsigned int size;          /* was unsigned long (PDP: 32-bit) */
    unsigned short addr[8];
    unsigned int atime;
    unsigned int mtime;
};
#define FS_INODE_SIZE 32
_Static_assert(sizeof(struct inode) == FS_INODE_SIZE, "inode disk layout");
_Static_assert(sizeof(struct filesys) == FS_SUPERB_SIZE, "superblock disk layout");
#endif
