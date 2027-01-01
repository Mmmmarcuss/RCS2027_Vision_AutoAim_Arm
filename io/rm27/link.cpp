#include "link.hpp"
#include <serial/serial.h>
#include <stdexcept>
#include <iostream>
#ifdef __linux__
#include <sys/socket.h>
#include <sys/un.h>
#include <unistd.h>
#include <cstdio>
#include <cstdlib>
#endif

namespace rm27 {
using namespace std::chrono_literals;
namespace {
// Best-effort desktop copy only. No listener or a full queue must never stall UART.
class TxMonitor {
#ifdef __linux__
  sockaddr_un dest{};
  int fd=-1;
 public:
  TxMonitor() {
    const char* dir=std::getenv("RM27_FEED_DIR");
    dest.sun_family=AF_UNIX;
    int len=dir ? std::snprintf(dest.sun_path,sizeof dest.sun_path,"%s/tx.sock",dir)
                : std::snprintf(dest.sun_path,sizeof dest.sun_path,"/dev/shm/rm27-%u/tx.sock",getuid());
    if(len>0 && size_t(len)<sizeof dest.sun_path)
      fd=socket(AF_UNIX,SOCK_DGRAM|SOCK_NONBLOCK|SOCK_CLOEXEC,0);
  }
  ~TxMonitor() { if(fd>=0) close(fd); }
  void publish(const Packet& p) const {
    if(fd>=0) sendto(fd,p.data(),p.size(),MSG_DONTWAIT|MSG_NOSIGNAL,
                    reinterpret_cast<const sockaddr*>(&dest),sizeof dest);
  }
#else
 public:
  void publish(const Packet&) const {}
#endif
};
}
void Link::loop() {
  TxMonitor monitor;
  uint16_t seq=0;
  while(!quit) {
    try {
      serial::Serial uart(port,460800,serial::Timeout::simpleTimeout(3),serial::eightbits,
                          serial::parity_none,serial::stopbits_one,serial::flowcontrol_none);
      if(!write_only) uart.flushInput();
      auto write_packet=[&](const Packet& packet) {
        if(uart.write(packet.data(),packet.size())!=packet.size())
          throw std::runtime_error("short UART write");
        ++tx;
        monitor.publish(packet);
      };
      Parser parser;
      std::array<Byte,512> buf{};
      auto next=Clock::now(), report=next;
      uint64_t rejected=0;
      Byte last_status=0;
      std::clog<<"RM27 UART connected: "<<port<<(write_only?" (write-only)":"")<<"\n";
      while(!quit) {
        size_t count=0;
        if(!write_only) {
          count=uart.available();
          if(count>1024) {
            // Never assign a fresh local timestamp to a long serial backlog.
            uart.flushInput();
            parser=Parser{};
            state.disconnect();
          } else if(count) {
            auto n=uart.read(buf.data(),std::min(count,buf.size()));
            parser.feed(buf.data(),n,[&](Feedback f) {
              if(state.receive(f,ms())) { ++rx; last_status=f.status; }
              else ++rejected;
            });
          }
        }
        auto now=Clock::now();
        if(now>=next) {
          auto o=state.snapshot(ms());
          write_packet(encode(seq++,o));
          next+=10ms;
          if(next<=now) next=now+10ms;
          if(now>=report) {
            std::clog<<"RM27 rx="<<received()<<" tx="<<sent()<<" crc="<<parser.bad_crc
                     <<" malformed="<<parser.malformed<<" rejected="<<rejected
                     <<" active="<<bool(last_status&8)<<" faults="<<unsigned(o.fault)<<"\n";
            report=now+5s;
          }
        }
        if(write_only || !count) std::this_thread::sleep_for(1ms);
      }
      auto idle=state.snapshot(ms());
      idle.valid=idle.advice=false;
      write_packet(encode(seq++,idle));
    } catch(const std::exception& e) {
      state.disconnect();
      std::cerr<<"RM27 serial "<<port<<": "<<e.what()<<"\n";
      for(int i=0;i<10 && !quit;i++) std::this_thread::sleep_for(100ms);
    }
  }
}
} // namespace rm27
