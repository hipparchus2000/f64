#include "user.h"
/* Minimal V6-style shell: prompt, parse words, fork+exec /bin/<cmd>,
 * wait. Builtins: exit, cd is stage D (no chdir state yet). */
static int eq(const char*a,const char*b){while(*a&&*a==*b){a++;b++;}return *a==*b;}
void _start(long argc,char**argv){(void)argc;(void)argv;
 char line[128];
 for(;;){
  puts1("# ");
  int n=0; char c;
  while(n<127){ long r=read(0,&c,1); if(r<=0){exit(0);} if(c=='\n'||c=='\r')break; line[n++]=c; }
  line[n]=0;
  char*av[16]; int ac=0; int i=0;
  while(line[i]&&ac<15){ while(line[i]==' ')i++; if(!line[i])break;
    av[ac++]=&line[i]; while(line[i]&&line[i]!=' ')i++; if(line[i])line[i++]=0; }
  av[ac]=0; if(!ac)continue;
  if(eq(av[0],"exit"))exit(0);
  char path[64]; const char*pre="/bin/"; int p=0;
  while(pre[p]){path[p]=pre[p];p++;}
  int j=0; while(av[0][j]&&p<62)path[p++]=av[0][j++]; path[p]=0;
  long pid=fork();
  if(pid==0){ exec(path,av); puts1("sh: not found\n"); exit(127); }
  if(pid<0){puts1("sh: fork failed\n");continue;}
  int st; wait(&st);
 } }
