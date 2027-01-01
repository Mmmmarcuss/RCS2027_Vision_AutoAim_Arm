#include "link.hpp"
#include <serial/serial.h>
#include <stdexcept>
#include <iostream>

namespace rm27 {
using namespace std::chrono_literals;
void Link::loop() {
  uint16_t seq=0;
  while(!quit) {
    try {
      serial::Serial uart(port,460800,serial::Timeout::simpleTimeout(3),serial::eightbits,
                          serial::parity_none,serial::stopbits_one,serial::flowcontrol_none);
      if(!write_only) uart.flushInput();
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
          auto packet=encode(seq++,o);
          if(uart.write(packet.data(),packet.size())!=packet.size())
            throw std::runtime_error("short UART write");
          ++tx;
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
      auto stop=encode(seq++,idle);
      uart.write(stop.data(),stop.size());
    } catch(const std::exception& e) {
      state.disconnect();
      std::cerr<<"RM27 serial "<<port<<": "<<e.what()<<"\n";
      for(int i=0;i<10 && !quit;i++) std::this_thread::sleep_for(100ms);
    }
  }
}
} // namespace rm27
