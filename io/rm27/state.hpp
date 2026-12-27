#pragma once
#include "protocol.hpp"
#include <deque>
#include <mutex>
#include <algorithm>

namespace rm27 {
struct Settings {
  uint32_t rx_ms=50, max_age_ms=80, camera_ms=150, pose_ms=20;
  bool commissioned=false, allow_advice=false;
};
struct Frame {
  Feedback pose{};
  uint32_t stamp{};
  uint64_t generation{};
};

// All local times are uint32_t monotonic milliseconds. Only differences
// within a clock domain are used, including across the 49-day rollover.
class State {
  Settings cfg;
  std::mutex mu;
  std::deque<Feedback> poses;
  uint64_t generation=1;
  uint32_t received=0, captured=0, first_rx=0;
  bool have_image=false, completed=false;
  Byte faults=0;
  Output result{};
  void revoke() {
    ++generation;
    // A mode change revokes permission but is not a processing timeout.
    result={result.stamp};
  }
  void invalidate() {
    revoke();
    poses.clear();
  }
  bool fresh(uint32_t now) const {
    return !poses.empty() && now-received<=cfg.rx_ms;
  }
 public:
  explicit State(Settings s):cfg(s) {}
  void disconnect() { std::lock_guard<std::mutex> lock(mu); invalidate(); }
  bool receive(Feedback f,uint32_t now) {
    std::lock_guard<std::mutex> lock(mu);
    if(!fresh(now)) invalidate();
    else {
      auto& old=poses.back();
      auto step=uint16_t(f.seq-old.seq);
      auto dt=f.stamp-old.stamp;
      if(!step || step>=32768) return false;
      if(!dt || dt>=0x80000000u) {
        // A new sequence with frozen/reversed IMU time must not extend authorization.
        old.seq=f.seq;
        old.status=0;
        revoke();
        return false;
      }
      if(f.mode!=old.mode || f.color!=old.color || f.pose_ok()!=old.pose_ok() ||
         f.usable()!=old.usable() || dt>cfg.rx_ms) invalidate();
    }
    if(poses.empty()) first_rx=now;
    received=now;
    poses.push_back(f);
    if(poses.size()>128) poses.pop_front();
    return true;
  }
  void capture(uint32_t t) {
    std::lock_guard<std::mutex> lock(mu);
    if(have_image && t-captured>cfg.camera_ms) revoke();
    captured=t; have_image=true;
  }
  void fault(Byte bit,bool on) {
    std::lock_guard<std::mutex> lock(mu);
    Byte next=on ? faults|bit : faults&~bit;
    if(next!=faults) { faults=next; invalidate(); }
  }
  Frame begin(uint32_t t,uint32_t now) {
    std::lock_guard<std::mutex> lock(mu);
    Frame frame{{},t,generation};
    if(!fresh(now) || !poses.back().pose_ok()) return frame;
    // Anchor the MCU time line to the most recent local receive time.
    // This is approximate and does not remove USB/serial transport latency.
    // A frame captured before the current mode/color transition cannot be reused.
    if(now-t>cfg.max_age_ms || now-t>now-first_rx) return frame;
    uint32_t best=cfg.pose_ms;
    for(auto it=poses.rbegin();it!=poses.rend();++it) {
      uint32_t sample=received-(poses.back().stamp-it->stamp);
      uint32_t d=std::min(sample-t,t-sample);
      if(d<=best && it->pose_ok()) {
        frame.pose=*it;
        best=d;
        if(!d) break;
      }
    }
    return frame;
  }
  void finish(const Frame& frame,float yaw,float pitch,bool valid,bool advice) {
    std::lock_guard<std::mutex> lock(mu);
    if(frame.generation!=generation) return;
    completed=true;
    const auto& f=frame.pose;
    result={frame.stamp,yaw,pitch,valid && f.usable(),
            advice && f.mode==2 && cfg.allow_advice,Byte(f.pose_ok()?0:Pose)};
  }
  Output snapshot(uint32_t now) {
    std::lock_guard<std::mutex> lock(mu);
    Output o=result;
    o.fault|=faults;
    if(!cfg.commissioned) o.fault|=Config;
    if(!have_image || now-captured>cfg.camera_ms) o.fault|=Camera;
    const auto* current=fresh(now) ? &poses.back() : nullptr;
    if(!current || !current->pose_ok()) o.fault|=Pose;
    if(!completed || now-o.stamp>cfg.max_age_ms) o.fault|=Timeout;
    if(o.fault || !o.valid || !current || !current->usable()) {
      o.valid=o.advice=false;
      o.yaw=o.pitch=0;
    }
    return o;
  }
};
} // namespace rm27
