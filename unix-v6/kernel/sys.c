/* Syscall dispatch -- V6 sysent numbers, register convention.
 * Portable sys*.c bodies adapted: open/read/write/close/fork/exec/
 * wait/exit/getpid/time. Others ENOSYS until stage D. */
#include "v6f64.h"
extern volatile ulong syscall_count;
void syscall(struct trapframe*tf){
 long num=tf->a[7];syscall_count++;u.u_ar0=tf;
 for(int i=0;i<5;i++)u.u_arg[i]=tf->a[i];
 u.u_error=0;struct proc*p=&proc[cpid];
 switch(num){
 case 1: do_exit((int)tf->a[0]);break;
 case 2: tf->a[0]=do_fork(tf);if(tf->a[0]<0)u.u_error=11;return;
 case 3:{ /* read */
  int fd=tf->a[0];char*buf=(char*)tf->a[1];ulong n=tf->a[2];
  if(fd<0||fd>7||bad_user_ptr((ulong)buf,n)){u.u_error=9;break;}
  if(fd==0){ulong done=0;
   while(done<n){uart_rx_irq();int c=uart_ring_getc();
    if(c<0){if(done)break;sleep_chan((void*)0x10000000UL);continue;}
    buf[done++]=c;if(c=='\n')break;}
   tf->a[0]=done;return;}
  if(!p->p_ofile[fd].used){u.u_error=9;break;}
  long r=fs_read(p->p_ofile[fd].ino,p->p_ofile[fd].off,buf,n);
  if(r<0){u.u_error=5;break;}p->p_ofile[fd].off+=r;tf->a[0]=r;return;}
 case 4:{int fd=tf->a[0];const char*buf=(const char*)tf->a[1];ulong n=tf->a[2];
  if((fd!=1&&fd!=2)||bad_user_ptr((ulong)buf,n)){u.u_error=9;break;}
  for(ulong j=0;j<n;j++)uart_putc(buf[j]);tf->a[0]=n;return;}
 case 5:{const char*path=(const char*)tf->a[0];
  if(bad_user_ptr((ulong)path,1)){u.u_error=14;break;}
  char kp[64];int i=0;while(path[i]&&i<63){kp[i]=path[i];i++;}kp[i]=0;
  int ino=namei(kp);if(ino<0){u.u_error=2;break;}
  for(int fd=3;fd<8;fd++)if(!p->p_ofile[fd].used){
   p->p_ofile[fd].used=1;p->p_ofile[fd].ino=ino;p->p_ofile[fd].off=0;
   tf->a[0]=fd;return;}
  u.u_error=24;break;}
 case 6:{int fd=tf->a[0];
  if(fd>=3&&fd<8)p->p_ofile[fd].used=0;tf->a[0]=0;return;}
 case 7: tf->a[0]=do_wait((int*)tf->a[0]);
  if(tf->a[0]<0)u.u_error=10;return;
 case 11: tf->a[0]=do_exec(tf,(const char*)tf->a[0],(char**)tf->a[1]);
  u.u_error=2;break; /* only returns on failure */
 case 13: tf->a[0]=time_sec;return;
 case 20: tf->a[0]=cpid;return;
 default: u.u_error=ENOSYS_V6;break;}
 if(u.u_error)tf->a[0]=-(long)u.u_error;}
