/* Stage C userland: V6 syscall numbers, register convention.
 * Caldera licence applies to V6-derived material; see ../Caldera-License. */
static inline long sys3(long n,long a,long b,long c){
 register long _a0 __asm__("a0")=a; register long _a1 __asm__("a1")=b;
 register long _a2 __asm__("a2")=c; register long _a7 __asm__("a7")=n;
 __asm__ volatile("ecall":"+r"(_a0):"r"(_a1),"r"(_a2),"r"(_a7):"memory");
 return _a0; }
#define exit(c) sys3(1,c,0,0)
#define fork() sys3(2,0,0,0)
#define read(f,b,n) sys3(3,f,(long)(b),n)
#define write(f,b,n) sys3(4,f,(long)(b),n)
#define open(p,m) sys3(5,(long)(p),m,0)
#define close(f) sys3(6,f,0,0)
#define wait(s) sys3(7,(long)(s),0,0)
#define exec(p,v) sys3(11,(long)(p),(long)(v),0)
#define getpid() sys3(20,0,0,0)
static int slen(const char*s){int n=0;while(s[n])n++;return n;}
static void puts1(const char*s){write(1,s,slen(s));}
