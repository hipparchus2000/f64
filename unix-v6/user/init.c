#include "user.h"
void _start(long argc,char**argv){(void)argc;(void)argv;
 puts1("init: pid 1, starting /bin/sh\n");
 long pid=fork();
 if(pid==0){ char*v[]={"sh",0}; exec("/bin/sh",v); puts1("init: exec sh failed\n"); exit(127); }
 int st=0; long w=wait(&st);
 puts1(w>0?"init: shell exited, status ":"init: wait failed\n");
 if(w>0){ char c='0'+(st&7); write(1,&c,1); puts1("\n"); }
 exit(0); for(;;){} }
