/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _SYS_STAT_H_
#define _SYS_STAT_H_ 1
/*
 * LP64 struct stat -- a kernel/user ABI struct, NOT the on-disk
 * inode (that is struct inode in sys/fs.h, 32 bytes fixed).
 * bkunix's version overlaid the two on the PDP-11 (ls -i read an
 * inode straight into &st_mode); that hack is #ifdef __pdp11__
 * in ls.c and must not be revived.  Fields widened so dev/ino/
 * size/times cannot truncate; mode/nlink/uid stay int.
 */
struct stat {
    long st_dev;
    long st_ino;
    int  st_mode;
    int  st_nlink;
    int  st_uid;
    long st_size;
    long st_addr[8];
    long st_atime;
    long st_mtime;
};
#define S_ALLOC 0100000
#define S_IFMT  0060000
#define S_IFDIR 0040000
#define S_IFCHR 0020000
#define S_IFBLK 0060000
#define S_IFREG 0000000
#define S_LARGE 0010000
#define S_ISUID 0004000
#define S_ISGID 0002000
#define S_ISVTX 0001000
#define S_IRWXU 0000700
#define S_IRUSR 0000400
#define S_IWUSR 0000200
#define S_IXUSR 0000100
#define S_IRWXG 0000070
#define S_IRGRP 0000040
#define S_IWGRP 0000020
#define S_IXGRP 0000010
#define S_IRWXO 0000007
#define S_IROTH 0000004
#define S_IWOTH 0000002
#define S_IXOTH 0000001
#define S_ISDIR(m) (((m) & S_IFMT) == S_IFDIR)
#define S_ISCHR(m) (((m) & S_IFMT) == S_IFCHR)
#define S_ISBLK(m) (((m) & S_IFMT) == S_IFBLK)
#define S_ISREG(m) (((m) & S_IFMT) == S_IFREG)
int stat(char*, struct stat*);
int fstat(int, struct stat*);
#endif
