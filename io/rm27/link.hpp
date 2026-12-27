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
  std::atomic<bool> quit{false};
  std::atomic<uint64_t> rx{0}, tx{0};
  std::thread worker;
  void loop();
 public:
  uint64_t received() const { return rx.load(); }
  uint64_t sent() const { return tx.load(); }
  Link(State& s,const std::string& device):state(s),port(device) {
    if(!port.empty()) worker=std::thread(&Link::loop,this);
  }
  ~Link() {
    quit=true;
    if(worker.joinable()) worker.join();
  }
};
} // namespace rm27
