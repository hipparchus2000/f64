/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _UNISTD_H_
#define _UNISTD_H_ 1
#include <ansidecl.h>
void _exit(int);
int fork(void);
/* read/write count and return stay int (V6); kernel must cap a
 * single transfer below 2^31 -- trivially true for V6 buffers. */
int read(int, char*, int);
int write(int, char*, int);
int open(char*, int);
int close(int);
int wait(int*);
int creat(char*, int);
int link(char*, char*);
int unlink(char*);
int execv(char*, char**);
int exec(char*, char**);            /* V6 name, same syscall */
int execl(char*, char*, ...);
int execvp(char*, char**);
int chdir(char*);
long time(long*);                   /* returns time; also stores if ptr */
int mknod(char*, int, int);
int chmod(char*, int);
int chown(char*, int, int);
char *sbrk(long);                   /* widened from int */
long lseek(int, long, int);         /* returns new offset (PDP stub returned 0) */
int getpid(void);
int getuid(void);
int getgid(void);                   /* uid only; gid packing dropped, see DESIGN */
int setuid(int);
int stime(long*);
int alarm(int);
int pause(void);
void sync(void);
int dup(int);
int dup2(int, int);
int kill(int, int);
/* pipe() prototype omitted: sh.c has a variable named pipe;
 * declare it locally where needed. */
int isatty(int);
int sleep(unsigned);
struct stat;
int stat(char*, struct stat*);
int fstat(int, struct stat*);
#endif
