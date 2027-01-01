#pragma once
#include "protocol.hpp"
#include <deque>
#include <optional>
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
  std::optional<uint32_t> last_stamp; // retain across disconnects and local faults
  uint32_t pose_received=0;
  bool waiting_for_pose=false; // A status change revoked the previous result.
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
  static void copy_status(Feedback& dst,const Feedback& src) {
    dst.mode=src.mode; dst.color=src.color; dst.speed=src.speed;
    dst.status=src.status; dst.fault=src.fault;
  }
  bool pose_fresh(uint32_t now) const {
    return fresh(now) && poses.back().pose_ok() && now-pose_received<=cfg.rx_ms;
  }
 public:
  explicit State(Settings s):cfg(s) {}
  void disconnect() { std::lock_guard<std::mutex> lock(mu); invalidate(); }
  bool receive(Feedback f,uint32_t now) {
    std::lock_guard<std::mutex> lock(mu);
    f.status &= status_mask; // Shared feedback may bypass the wire parser.
    if(!fresh(now)) invalidate();
    const uint32_t dt=f.stamp-last_stamp.value_or(f.stamp);
    const bool advanced=!last_stamp || (dt>0 && dt<0x80000000u);
    if(!poses.empty()) {
      auto& old=poses.back();
      const auto step=uint16_t(f.seq-old.seq);
      if(!step || step>=32768) return false;
      // A timestamp going backwards, or a repeat of a stale sample, cannot
      // restore imu_valid. Preserve the control feedback bit.
      if(!advanced && (dt!=0 || !pose_fresh(now) || !f.pose_ok())) f.status&=Byte(0xfe);
      const bool changed=f.mode!=old.mode || f.color!=old.color ||
                         f.usable()!=old.usable() || f.fault!=old.fault ||
                         f.pose_ok()!=old.pose_ok();
      if(!advanced) {
        // New status, same measurement. Never move the image/IMU time anchor.
        if(changed) { revoke(); waiting_for_pose=true; }
        old.seq=f.seq;
        copy_status(old,f);
        received=now;
        return true;
      }
      if(changed || waiting_for_pose || (old.pose_ok() && (!pose_fresh(now) || dt>cfg.rx_ms)))
        invalidate();
    }
    last_stamp=f.stamp;
    if(!advanced) f.status&=Byte(0xfe); // reconnect needs a new sample
    if(f.pose_ok()) pose_received=now;
    waiting_for_pose=false;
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
    if(!fresh(now)) return frame;
    const auto& current=poses.back();
    copy_status(frame.pose,current);
    frame.pose.status&=Byte(0xfe); // keep other fields when no matching pose is available
    if(!pose_fresh(now)) return frame;
    // Anchor the MCU time line to the last new IMU sample arrival.
    // This is approximate and does not remove USB/serial transport latency.
    // A frame captured before the current mode/color transition cannot be reused.
    if(now-t>cfg.max_age_ms || now-t>now-first_rx) return frame;
    uint32_t best=cfg.pose_ms;
    for(auto it=poses.rbegin();it!=poses.rend();++it) {
      uint32_t sample=pose_received-(current.stamp-it->stamp);
      uint32_t d=std::min(sample-t,t-sample);
      if(d<=best && it->pose_ok()) {
        frame.pose=*it;
        copy_status(frame.pose,current);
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
    result={frame.stamp,yaw,pitch,valid && !waiting_for_pose && f.usable(),
            advice && f.mode==2 && cfg.allow_advice,Byte(f.pose_ok()?0:Pose)};
  }
  Output snapshot(uint32_t now) {
    std::lock_guard<std::mutex> lock(mu);
    Output o=result;
    o.fault|=faults;
    if(!cfg.commissioned) o.fault|=Config;
    if(!have_image || now-captured>cfg.camera_ms) o.fault|=Camera;
    if(!pose_fresh(now)) o.fault|=Pose;
    if(!completed || now-o.stamp>cfg.max_age_ms) o.fault|=Timeout;
    if(o.fault || !o.valid || poses.empty() || !poses.back().usable()) {
      o.valid=o.advice=false;
      o.yaw=o.pitch=0;
    }
    return o;
  }
};
} // namespace rm27
