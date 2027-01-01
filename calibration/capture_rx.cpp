#include "capture_guard.hpp"
#include <iostream>
#include <cerrno>
#include "io/rm27/link.hpp"
#include <cstdio>

#include <fcntl.h>
#include <poll.h>
#include <sys/file.h>
#include <termios.h>
#include <unistd.h>


#include "pose_feed.hpp"
void rm27::Link::loop() {
 PoseFeed feed;
 while(!quit) {
 [&](){
 const char *port=this->port.c_str();
  int fd = open(port, O_RDONLY | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) { perror(port); return; }
  if (flock(fd, LOCK_EX | LOCK_NB)) { perror("串口占用"); return; }
  struct Guard {int fd; ~Guard(){close(fd);}} guard{fd};
  termios saved{};
  if (tcgetattr(fd, &saved)) { perror("tcgetattr"); return; }
  auto cfg = saved;
  cfmakeraw(&cfg);
  cfg.c_cflag &= ~(CSTOPB | CRTSCTS);
  cfg.c_cflag |= CLOCAL | CREAD;
  cfsetspeed(&cfg, B460800);
  if (tcsetattr(fd, TCSANOW, &cfg)) { perror("tcsetattr"); return; }

  std::cerr<<"UART connected\n";
  rm27::Parser parser;
  tcflush(fd,TCIFLUSH);
  pollfd input{fd, POLLIN, 0};

 while(!quit) {
   int nready=poll(&input,1,20);
   if(nready<0 || input.revents&(POLLHUP|POLLERR|POLLNVAL)) break;
   if(!nready) continue;
   Byte buf[1024];
   auto n=read(fd,buf,sizeof buf);
   if(n<0 && (errno==EAGAIN || errno==EINTR)) continue;
   if(n<=0) break;
   feed.publish(buf,n);
   parser.feed(buf,n,[&](Feedback f){
     if(calibration::timeline.observe(f.stamp)) {
       state.disconnect();
       std::cerr<<"Controller timestamp rollback: "<<f.stamp<<" ms\n";
     }
     if(state.receive(f,ms())) ++rx;
   });
 }
 tcsetattr(fd,TCSANOW,&saved);
 }();
 state.disconnect();
 std::this_thread::sleep_for(std::chrono::milliseconds(500));
 }
}
