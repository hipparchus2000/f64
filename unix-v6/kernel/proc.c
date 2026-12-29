/* Scheduler/fork/exec/wait/exit -- V6 slp.c/sys1.c shape on flat
 * slots. Cooperative + blocking sleep/wakeup; timer preemption
 * stage D. Caldera licence retained for V6-derived design. */
#include "v6f64.h"
ulong cur_kstack_top;
static char kstacks[NPROC][8192];
extern struct label kernel_label;
int bad_user_ptr(ulong p,ulong n){
 ulong base=proc[cpid].p_slot;
 return p<base||p+n<p||p+n>base+USRSIZ;}
void proc_init(void){
 for(int i=0;i<NPROC;i++){memzero(&proc[i],sizeof proc[i]);
  proc[i].p_pid=i;proc[i].p_kstack=kstacks[i]+8192;
  proc[i].p_slot=BOTUSR+(ulong)(i?i-1:0)*USRSIZ;}
 proc[0].p_stat=SRUN;cpid=0;u.u_procp=&proc[0];
 cur_kstack_top=(ulong)proc[0].p_kstack;}
void swtch(void){ /* pick next SRUN, else proc 0 idle */
 int cur=cpid,next=0;
 for(int i=1;i<=NPROC;i++){int j=(cur+i)%NPROC;
  if(j&&proc[j].p_stat==SRUN){next=j;break;}}
 if(next==cur&&cur!=0)return;
 if(proc[cur].p_stat==SRUN&&cur!=0&&next==0){
   /* only us runnable: keep running unless we blocked */
 }
 struct proc*old=&proc[cur];
 cpid=next;u.u_procp=&proc[next];
 cur_kstack_top=(ulong)proc[next].p_kstack;
 __asm volatile("csrw sscratch,%0"::"r"(cur_kstack_top));
 if(!savu(&old->p_label))retu(&proc[next].p_label);
 /* resumed: cpid already set by switcher */
}
void sleep_chan(void*chan){
 proc[cpid].p_wchan=(long)chan;proc[cpid].p_stat=SSLEEP;swtch();}
void wakeup_chan(void*chan){
 for(int i=1;i<NPROC;i++)
  if(proc[i].p_stat==SSLEEP&&proc[i].p_wchan==(long)chan)
   proc[i].p_stat=SRUN;}
static void child_resume(void){
 struct proc*p=&proc[cpid];
 resume_user(&p->p_tf,p->p_usp);}
static void relocate_image(ulong slot,long size){
 /* -fPIE userland: GOT/data words hold link-base(0) addresses.
  * Add slot base to aligned words pointing inside the image.
  * Stage D ELF loader replaces this heuristic with relocations. */
 for(long off=0;off+8<=size;off+=8){ulong*w=(ulong*)(slot+off);
  if(*w>=0x100&&*w<(ulong)size)*w+=slot;}}
long do_fork(struct trapframe*tf){
 for(int i=1;i<NPROC;i++)if(proc[i].p_stat==0){
  struct proc*ch=&proc[i],*par=&proc[cpid];
  int pid=i;memcpy(ch,par,sizeof*ch);
  ch->p_pid=pid;ch->p_ppid=par->p_pid;ch->p_stat=SRUN;ch->p_wchan=0;
  ch->p_kstack=kstacks[i]+8192;
  ch->p_slot=BOTUSR+(ulong)(i-1)*USRSIZ;
  memcpy((void*)ch->p_slot,(void*)par->p_slot,65536);
  memcpy((void*)(ch->p_slot+USRSIZ-65536),(void*)(par->p_slot+USRSIZ-65536),65536);
  ch->p_tf=*tf;ch->p_tf.a[0]=0;
  { /* flat fork relocation: child slot differs, so pc/regs/stack
     * words pointing into parent slot move by the slot delta.
     * Paging (stage D) removes this entirely. */
    long delta=(long)ch->p_slot-(long)par->p_slot;
    ch->p_tf.sepc+=delta;
    long*regs=(long*)&ch->p_tf;
    for(int r=2;r<32;r++)if(regs[r]>=(long)par->p_slot&&regs[r]<(long)(par->p_slot+USRSIZ))regs[r]+=delta;
    for(int region=0;region<2;region++){
     ulong*stk=(ulong*)(ch->p_slot+(region?USRSIZ-65536:0));
     for(int w=0;w<8192;w++)if(stk[w]>=par->p_slot&&stk[w]<par->p_slot+USRSIZ)stk[w]+=delta;}
  }
  ch->p_usp=ch->p_slot+(((ulong)tf+256)-par->p_slot);
  memzero(&ch->p_label,sizeof ch->p_label);
  ch->p_label.ra=(long)child_resume;
  ch->p_label.sp=(long)ch->p_kstack;
  __asm volatile("fence.i");
  return pid;}
 return -1;}
long do_exec(struct trapframe*tf,const char*path,char**argv){
 (void)tf;
 char kpath[64];int n=0;
 if(bad_user_ptr((ulong)path,1))return -1;
 while(path[n]&&n<63){if(bad_user_ptr((ulong)path+n,1))return -1;kpath[n]=path[n];n++;}
 kpath[n]=0;
 int ino=namei(kpath);if(ino<0||fs_isdir(ino))return -1;
 long size=fs_size(ino);if(size<=0||size>(long)USRSIZ/2)return -1;
 /* copy argv strings first (exec overwrites slot) */
 char args[8][64];int argc=0;
 if(argv){for(;argc<8;argc++){
   if(bad_user_ptr((ulong)&argv[argc],8))return -1;
   char*s=argv[argc];if(!s)break;
   if(bad_user_ptr((ulong)s,1))return -1;
   int j=0;while(s[j]&&j<63){args[argc][j]=s[j];j++;}args[argc][j]=0;}}
 struct proc*p=&proc[cpid];
 if(fs_read(ino,0,(char*)p->p_slot,(ulong)size)!=size)return -1;
 relocate_image(p->p_slot,size);
 ulong sp=p->p_slot+USRSIZ;
 ulong straddr[8];
 for(int i=argc-1;i>=0;i--){int l=0;while(args[i][l])l++;
  sp-=l+1;memcpy((void*)sp,args[i],l+1);straddr[i]=sp;}
 sp&=~15UL;sp-=(argc+1)*8;
 for(int i=0;i<argc;i++)((ulong*)sp)[i]=straddr[i];
 ((ulong*)sp)[argc]=0;
 memzero(&p->p_tf,sizeof p->p_tf);
 p->p_tf.sepc=(long)p->p_slot;
 p->p_tf.sstatus=6; /* SPIE|SPP(U) */
 p->p_tf.a[0]=argc;p->p_tf.a[1]=(long)sp;
 p->p_usp=sp&~15UL;
 __asm volatile("fence.i");
 resume_user(&p->p_tf,p->p_usp);}
void do_exit(int status){
 struct proc*p=&proc[cpid];
 uart_puts("[exit pid=");uart_putdec(cpid);
 uart_puts(" status=");uart_putdec(status);uart_puts("]\n");
 if(cpid==1){uart_puts("stage C: init exited, shell session complete\n");
  for(;;)__asm volatile("wfi");}
 p->p_xstat=status;p->p_stat=SZOMB;
 wakeup_chan(&proc[p->p_ppid]);
 swtch();
 for(;;)__asm volatile("wfi");}
long do_wait(int*status){
 for(;;){int any=0;
  for(int i=1;i<NPROC;i++)if(proc[i].p_ppid==cpid){
   any=1;
   if(proc[i].p_stat==SZOMB){int pid=i;
    if(status&&!bad_user_ptr((ulong)status,4))*status=proc[i].p_xstat;
    proc[i].p_stat=0;proc[i].p_ppid=0;return pid;}}
  if(!any)return -1;
  sleep_chan(&proc[cpid]);}}
int start_init(void){
 int ino=namei("/bin/init");if(ino<0)return -1;
 long size=fs_size(ino);struct proc*p=&proc[1];
 if(fs_read(ino,0,(char*)p->p_slot,(ulong)size)!=size)return -1;
 relocate_image(p->p_slot,size);
 memzero(&p->p_tf,sizeof p->p_tf);
 p->p_tf.sepc=(long)p->p_slot;p->p_tf.sstatus=6;
 p->p_usp=(p->p_slot+USRSIZ)&~15UL;
 memzero(&p->p_label,sizeof p->p_label);
 p->p_label.ra=(long)child_resume;p->p_label.sp=(long)p->p_kstack;
 p->p_stat=SRUN;p->p_ppid=0;
 __asm volatile("fence.i");return 0;}
