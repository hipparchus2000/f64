/* Portable V6 filesystem logic (alloc/bio/iget/nami/rdwri shape),
 * adapted to F64-native on-disk format, ROOT-IMAGE.md. Read-only
 * stage C; write/alloc/free stage D. Caldera licence retained. */
#include "v6f64.h"
static uchar blkbuf[BSIZE];
static uint rd32(const uchar*p){return p[0]|p[1]<<8|((uint)p[2]<<16)|((uint)p[3]<<24);}
static uint rd16(const uchar*p){return p[0]|p[1]<<8;}
static int bread(uint b){struct buf bp;memzero(&bp,sizeof bp);
 bp.b_addr=(char*)blkbuf;bp.b_blkno=b;bp.b_wcount=-256;bp.b_flags=B_READ;
 fdstrategy(&bp);return (bp.b_flags&B_ERROR)?-1:0;}
struct dinode{uint mode;uint size;uint addr[24];};
static int iget(int ino,struct dinode*ip){
 if(ino<1||ino>64)return -1;
 if(bread(2+(ino-1)/4))return -1;
 const uchar*p=blkbuf+((ino-1)%4)*128;
 ip->mode=rd16(p);ip->size=rd32(p+8);
 for(int i=0;i<24;i++)ip->addr[i]=rd32(p+16+4*i);
 return ip->mode?0:-1;}
int fs_mount(void){
 if(bread(1))return -1;
 const char*m="V6F64FS1";for(int i=0;i<8;i++)if(blkbuf[i]!=m[i])return -1;
 uart_puts("root: V6F64FS1 mounted, blocks=");uart_putdec(rd32(blkbuf+8));
 uart_puts(" inodes=");uart_putdec(rd32(blkbuf+12));uart_putc('\n');return 0;}
int fs_isdir(int ino){struct dinode ip;return iget(ino,&ip)==0&&(ip.mode&040000);}
long fs_size(int ino){struct dinode ip;return iget(ino,&ip)?-1:(long)ip.size;}
long fs_read(int ino,uint off,char*dst,ulong n){
 struct dinode ip;if(iget(ino,&ip))return -1;
 if(off>=ip.size)return 0; if(off+n>ip.size)n=ip.size-off;
 ulong done=0;
 while(done<n){uint b=(off+done)/BSIZE,bo=(off+done)%BSIZE;
  if(b>=24||!ip.addr[b])break;
  if(bread(ip.addr[b]))return -1;
  ulong chunk=BSIZE-bo;if(chunk>n-done)chunk=n-done;
  memcpy(dst+done,blkbuf+bo,chunk);done+=chunk;}
 return (long)done;}
static int eq14(const char*a,const uchar*b){
 for(int i=0;i<14;i++){if(a[i]!=b[i])return 0;if(!a[i])return 1;}return a[14]==0;}
int namei(const char*path){ /* nami() equivalent, absolute paths */
 int ino=1;const char*p=path;
 if(*p=='/')p++;
 while(*p){char comp[16];int n=0;
  while(p[n]&&p[n]!='/'&&n<15){comp[n]=p[n];n++;}comp[n]=0;
  struct dinode ip;if(iget(ino,&ip)||!(ip.mode&040000))return -1;
  int found=-1;
  for(uint off=0;off+16<=ip.size;off+=16){
   uchar ent[16];if(fs_read(ino,off,(char*)ent,16)!=16)return -1;
   int eino=rd16(ent);if(eino&&eq14(comp,ent+2)){found=eino;break;}}
  if(found<0)return -1;ino=found;p+=n;if(*p=='/')p++;}
 return ino;}
