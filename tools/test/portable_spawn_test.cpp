#include "base/shell.hpp"
#include <fcntl.h>
#include <pthread.h>
#include <sched.h>
#include <sys/wait.h>
#include <unistd.h>
#include <cstdio>
int main() {
    const int fd=open("/dev/null",O_RDONLY);
    if(fd<0)return 1;
    const int inherited=fcntl(fd,F_DUPFD,200);
    close(fd);
    if(inherited<0)return 1;
    char command[128];
    snprintf(command,sizeof(command),"test ! -e /proc/self/fd/%d",inherited);
    const int closed=run_shell(command);
    const bool parent_kept=fcntl(inherited,F_GETFD)>=0;
    close(inherited);
    const int status=run_shell("exit 23");
    if(closed!=0 || !parent_kept || !WIFEXITED(status) || WEXITSTATUS(status)!=23)return 1;
    puts("Portable spawn closes inherited descriptors and preserves exit status");
    // A caller pinned to one core (the receiver's real-time threads are): the
    // shell is on every core the process had, and the caller is left as it was.
    cpu_set_t had,one,now;
    if(sched_getaffinity(0,sizeof(had),&had))return 1;
    const int cores=CPU_COUNT(&had);
    if(cores>1) {
        CPU_ZERO(&one);
        for(int c=0;c<CPU_SETSIZE;c++) if(CPU_ISSET(c,&had)) {CPU_SET(c,&one);break;}
        if(sched_setaffinity(0,sizeof(one),&one))return 1;
        const int seen=run_shell("exit $(nproc)");
        if(sched_getaffinity(0,sizeof(now),&now) || CPU_COUNT(&now)!=1) {puts("FAIL: the caller's own cores changed");return 1;}
        sched_setaffinity(0,sizeof(had),&had);
        if(!WIFEXITED(seen) || WEXITSTATUS(seen)!=cores) {printf("FAIL: the shell saw %d of %d cores\n",WIFEXITED(seen)?WEXITSTATUS(seen):-1,cores);return 1;}
        puts("A shell spawned from a pinned thread runs on every core");
    }
    // A real-time caller, where this may be one (root with CAP_SYS_NICE): the
    // shell is at the normal policy. /proc/<pid>/sched: "policy : 0".
    sched_param rt{};rt.sched_priority=10;
    if(!pthread_setschedparam(pthread_self(),SCHED_FIFO,&rt)) {
        const int plain=run_shell("test ! -r /proc/$$/sched || grep -Eq '^policy[[:space:]]*:[[:space:]]*0$' /proc/$$/sched");
        int policy=-1;sched_param got{};
        pthread_getschedparam(pthread_self(),&policy,&got);
        sched_param normal{};pthread_setschedparam(pthread_self(),SCHED_OTHER,&normal);
        if(policy!=SCHED_FIFO) {puts("FAIL: the caller's own policy changed");return 1;}
        if(plain!=0) {puts("FAIL: the shell inherited the real-time policy");return 1;}
        puts("A shell spawned from a real-time thread runs at the normal policy");
    } else puts("(real-time policy not permitted here: that check skipped)");
}
