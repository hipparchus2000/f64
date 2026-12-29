/* unixmain stage C: mount root, start init, idle/scheduler. */
#include "v6f64.h"
struct proc proc[NPROC];struct user u;int cpid;
struct label kernel_label;volatile long user_exit_status;volatile int user_exited;
void *memcpy(void*to,const void*from,ulong n){uchar*t=to;const uchar*f=from;while(n--)*t++=*f++;return to;}
void *memset(void*to,int c,ulong n){uchar*t=to;while(n--)*t++=(uchar)c;return to;}
void memzero(void*to,ulong n){memset(to,0,n);}
void panic(const char*s){irq_off();uart_puts("panic: ");uart_puts(s);uart_putc('\n');for(;;)__asm volatile("wfi");}
void unixmain(void){
 trap_init();proc_init();ramdisk_init();
 uart_puts("\nV6 UNIX on F64 -- stage C\n");
 uart_puts("This product includes software developed or owned by Caldera International, Inc.\n");
 if(fs_mount())panic("root mount failed");
 timer_init(50000);irq_on();
 if(start_init())panic("cannot load /bin/init");
 uart_puts("init: exec /bin/init (pid 1)\n");
 for(;;){int any=0;
  for(int i=1;i<NPROC;i++)if(proc[i].p_stat==SRUN)any=1;
  if(any)swtch();else __asm volatile("wfi");}}
