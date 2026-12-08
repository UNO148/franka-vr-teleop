// Diagnostic LD_PRELOAD only: observe send() and TCP_INFO, never change socket options.
#include <arpa/inet.h>
#include <linux/tcp.h>
#include <sys/socket.h>
#include <unistd.h>
#include <dlfcn.h>
#include <pthread.h>
#include <time.h>
#include <cstdio>
#include <cstring>
#include <cerrno>
#include <cstdlib>

static double now() { timespec t{}; clock_gettime(CLOCK_MONOTONIC,&t); return t.tv_sec+t.tv_nsec*1e-9; }
struct Watch { int fd; double start; unsigned long long baseline, expected; };
static void* watch(void* arg) {
  auto* w=static_cast<Watch*>(arg);
  tcp_info info{}; bool ok=false;
  do {
    socklen_t size=sizeof(info);
    if (getsockopt(w->fd,IPPROTO_TCP,TCP_INFO,&info,&size)) break;
    if (info.tcpi_bytes_acked >= w->expected && info.tcpi_notsent_bytes == 0) {ok=true;break;}
    timespec pause{0,100000}; nanosleep(&pause,nullptr);
  } while(now()-w->start<2.0);
  fprintf(stderr,"TCP_PROBE ack_observed=%d send_to_ack_observation_ms=%.6f rtt_us=%u unacked=%u total_retrans=%u newly_acked_bytes=%llu notsent_bytes=%u\n",
      ok,(now()-w->start)*1000,info.tcpi_rtt,info.tcpi_unacked,info.tcpi_total_retrans,
      static_cast<unsigned long long>(info.tcpi_bytes_acked)-w->baseline,info.tcpi_notsent_bytes);
  close(w->fd); delete w; return nullptr;
}
extern "C" ssize_t send(int fd,const void* data,size_t len,int flags) {
  using Fn=ssize_t(*)(int,const void*,size_t,int);
  static Fn original=reinterpret_cast<Fn>(dlsym(RTLD_NEXT,"send"));
  sockaddr_in peer{}; socklen_t size=sizeof(peer);
  bool trace=len==26 && static_cast<const unsigned char*>(data)[0]==3 &&
      getpeername(fd,reinterpret_cast<sockaddr*>(&peer),&size)==0 && ntohs(peer.sin_port)==1338;
  tcp_info before{}; socklen_t before_size=sizeof(before);
  if(trace && getsockopt(fd,IPPROTO_TCP,TCP_INFO,&before,&before_size)) trace=false;
  const double begin=now();
  const ssize_t result=original(fd,data,len,flags); const int saved_errno=errno;
  const double end=now();
  if(trace && result==static_cast<ssize_t>(len)) {
    fprintf(stderr,"TCP_PROBE send_syscall_ms=%.6f bytes=%zd\n",(end-begin)*1000,result);
    int copy=dup(fd);
    if(copy>=0) {
      auto* w=new Watch{copy,begin,before.tcpi_bytes_acked,before.tcpi_bytes_acked+len}; pthread_t thread;
      if(pthread_create(&thread,nullptr,watch,w)==0) pthread_detach(thread);
      else {close(copy);delete w;}
    }
  }
  errno=saved_errno; return result;
}
