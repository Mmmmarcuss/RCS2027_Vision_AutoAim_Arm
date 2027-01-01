#pragma once
#include <atomic>
#include <cstdint>
#include <optional>

namespace calibration {
// The receive thread checks every valid protocol packet, including invalid IMU
// status packets sent during a restart. No camera frame is required to see it.
struct Timeline {
  std::optional<uint32_t> previous;
  std::atomic<unsigned> epoch{0};

  bool observe(uint32_t stamp) {
    const bool back=previous && uint32_t(stamp-*previous)>=0x80000000u;
    previous=stamp;
    if(back) ++epoch;
    return back;
  }
};
inline Timeline timeline;
}
