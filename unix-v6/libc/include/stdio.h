/*
 * F64/LP64 port of the bkunix (V6-derived) userland interface.
 * Derived from bkunix, distributed under the MIT License
 * (see LICENSE-bkunix); the underlying V6 source is used under
 * the Caldera ancient-UNIX licence (see Caldera-License).
 * Attribution retained per both licences.
 */
#ifndef _STDIO_H_
#define _STDIO_H_ 1
#include <ansidecl.h>
#include <stdarg.h>
#define BUFSIZ 512
#define _NFILE 15
struct _iobuf {
    char *_ptr;
    int _cnt;
    char *_base;
    char _flag;
    char _file;
};
#define _IOREAD 01
#define _IOWRT 02
#define _IONBF 04
#define _IOMYBUF 010
#define _IOEOF 020
#define _IOERR 040
#define _IOSTRG 0100
#define _IORW 0200
#ifndef NULL
#define NULL 0
#endif
#define FILE struct _iobuf
#define EOF (-1)
#define stdin (&_iob[0])
#define stdout (&_iob[1])
#define stderr (&_iob[2])
#define getc(p) (--(p)->_cnt >= 0 ? *(p)->_ptr++ & 0377 : _filbuf(p))
#define getchar() getc(stdin)
#define putc(x,p) (--(p)->_cnt >= 0 ? \
    (unsigned char) (*(p)->_ptr++ = (x)) : _flsbuf((unsigned)(x), p))
#define putchar(x) putc(x,stdout)
#define feof(p) (((p)->_flag & _IOEOF) != 0)
#define ferror(p) (((p)->_flag & _IOERR) != 0)
#define fileno(p) (p)->_file
extern FILE _iob[_NFILE];
FILE *fopen(char*, char*);
FILE *freopen(char*, char*, FILE*);
FILE *fdopen(int, char*);
int fclose(FILE*);
long ftell(FILE*);
int fseek(FILE*, long, int);
char *fgets(char*, int, FILE*);
char *gets(char*);
int fgetc(FILE*);
int fputc(int, FILE*);
int fputs(char*, FILE*);
int puts(char*);
int printf(char*, ...);
int fprintf(FILE*, char*, ...);
int sprintf(char*, char*, ...);
int vprintf(char*, va_list);
int vfprintf(FILE*, char*, va_list);
int _filbuf(FILE*);
int _flsbuf(unsigned, FILE*);
void setbuf(FILE*, char*);
void clrerr(FILE*);
int ungetc(int, FILE*);
void rewind(FILE*);
#endif
