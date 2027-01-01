#pragma once
#include "io/rm27/link.hpp"
#include <opencv2/core.hpp>
#include <sys/file.h>
#include <sys/socket.h>
#include <sys/un.h>
#include <sys/mman.h>
#include <poll.h>
#include <unistd.h>
#include <cstring>
#include <stdexcept>

namespace desktop {
inline std::string path(const char* name) {
  const char* dir=std::getenv("RM27_FEED_DIR");
  if(!dir) throw std::runtime_error("Start via scripts/feed-r1.sh");
  return std::string(dir)+"/"+name;
}
inline sockaddr_un address(){
  sockaddr_un a{};
  a.sun_family=AF_UNIX;
  auto s=path("bus");
  if(s.size()>=sizeof(a.sun_path)) throw std::runtime_error("Socket path too long");
  std::strcpy(a.sun_path,s.c_str());
  return a;
}
constexpr int slots=4, capacity=1440*1080*3;
struct Image {
  int rows,cols,type;
  int64_t ns;
  rm27::Feedback pose;
  unsigned epoch;
  unsigned char pixels[capacity];
};
struct Ring {
  uint64_t latest;
  unsigned epoch;
  Image frames[slots];
};
inline unsigned generation(Ring* r){return __atomic_load_n(&r->epoch,__ATOMIC_ACQUIRE);}
inline uint64_t latest(Ring* r){return __atomic_load_n(&r->latest,__ATOMIC_ACQUIRE);}

// Each process opens the tmpfs file separately. Lock only the slot being copied.
struct SlotLock {
  int fd;
  struct flock range{};
  bool held;
  SlotLock(int file,int slot,short type):fd(file) {
    range.l_type=type; range.l_whence=SEEK_SET;
    range.l_start=slot; range.l_len=1;
    held=fcntl(fd,F_SETLK,&range)==0;
  }
  ~SlotLock(){if(held){range.l_type=F_UNLCK; fcntl(fd,F_SETLK,&range);}}
};
class Reader {
  int sock=-1,fd=-1;
  Ring* ring=nullptr;
  uint64_t seq=0;
 public:
  rm27::Feedback pose{};
  unsigned frame_epoch=0;
  explicit Reader(bool imu){
    auto a=address();
    for(int i=0;i<100;++i){
      sock=socket(AF_UNIX,SOCK_SEQPACKET|SOCK_CLOEXEC,0);
      if(connect(sock,(sockaddr*)&a,sizeof a)==0) break;
      close(sock); sock=-1; usleep(30000);
    }
    char ack;
    pollfd p{sock,POLLIN,0};
    if(sock<0 || send(sock,imu?"B":"C",1,MSG_NOSIGNAL)!=1 ||
       poll(&p,1,4000)<=0 || recv(sock,&ack,1,0)!=1 || ack!='1')
      throw std::runtime_error("Shared camera unavailable");
    fd=open(path("frames").c_str(),O_RDONLY|O_CLOEXEC);
    ring=(Ring*)mmap(nullptr,sizeof(Ring),PROT_READ,MAP_SHARED,fd,0);
    if(ring==MAP_FAILED) throw std::runtime_error("Cannot map camera frames");
    seq=latest(ring);
  }
  Reader(const Reader&)=delete;
  ~Reader(){munmap(ring,sizeof(Ring));close(fd);close(sock);}
  unsigned epoch() const {return generation(ring);}
  void read(cv::Mat& out,rm27::Clock::time_point& t){
    out.release(); pose={};
    for(int i=0;i<25;i++){
      pollfd p{sock,POLLIN,0};
      if(poll(&p,1,0)>0) throw std::runtime_error("Shared acquisition stopped");
      auto n=latest(ring);
      if(n!=seq){
        int slot=n%slots;
        SlotLock lock(fd,slot,F_RDLCK);
        if(!lock.held || latest(ring)!=n) continue;
        auto& f=ring->frames[slot];
        seq=n;
        t=rm27::Clock::time_point(std::chrono::nanoseconds(f.ns));
        if(rm27::Clock::now()-t>std::chrono::milliseconds(60)) continue;
        frame_epoch=f.epoch;
        if(epoch()!=frame_epoch) continue;
        cv::Mat(f.rows,f.cols,f.type,f.pixels).copyTo(out);
        if(epoch()!=frame_epoch) { out.release(); continue; }
        pose=f.pose;
        return;
      }
      usleep(2000);
    }
    t=rm27::Clock::now();
    frame_epoch=epoch();
  }
};
}
