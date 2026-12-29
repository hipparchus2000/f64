#include "user.h"
void _start(long argc,char**argv){
 if(argc<2){puts1("usage: cat file\n");exit(1);}
 long fd=open(argv[1],0); if(fd<0){puts1("cat: cannot open\n");exit(1);}
 char buf[256]; long n;
 while((n=read(fd,buf,sizeof buf))>0) write(1,buf,n);
 close(fd); exit(0); for(;;){} }
