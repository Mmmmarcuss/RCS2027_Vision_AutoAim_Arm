#pragma once
#include "state.hpp"
#include <atomic>
#include <chrono>
#include <string>
#include <thread>

namespace rm27 {
using Clock=std::chrono::steady_clock;
inline const auto epoch=Clock::now();
inline uint32_t ms(Clock::time_point point=Clock::now()) {
  return uint32_t(std::chrono::duration_cast<std::chrono::milliseconds>(point-epoch).count());
}

class Link {
  State& state;
  std::string port;
  bool write_only=false;
  std::atomic<bool> quit{false};
  std::atomic<uint64_t> rx{0}, tx{0};
  std::thread worker;
  void loop();
 public:
  uint64_t received() const { return rx.load(); }
  uint64_t sent() const { return tx.load(); }
  // write_only: transmit vision frames only; never read or flush the UART, so a
  // shared acquisition service (desktop_feed) can keep reading the downlink RX.
  Link(State& s,const std::string& device,bool write_only=false)
    :state(s),port(device),write_only(write_only) {
    if(!port.empty()) worker=std::thread(&Link::loop,this);
  }
  ~Link() {
    quit=true;
    if(worker.joinable()) worker.join();
  }
};
} // namespace rm27
