#pragma once
#include <opencv2/core.hpp>
#include <algorithm>
#include <cmath>
#include <optional>
#include "io/rm27/protocol.hpp"

namespace recenter {
using Points = std::vector<cv::Point2f>;
constexpr int corners = 88;
constexpr double tolerance = 2.0, departure = 20.0;
constexpr unsigned dwell_ms = 500;
struct Sample {
  Points points;
  rm27::Feedback pose;
  unsigned time, epoch;
  bool valid() const { return points.size() == corners && pose.pose_ok(); }
};

struct Difference {
  double rms = 0, dx = 0, dy = 0;
  double yaw = 0, pitch = 0, roll = 0;
};

inline Difference compare(const Sample& ref, const Sample& now) {
  // The detector can start from either end of the same physical board.
  const auto& a = ref.points;
  const auto& b = now.points;
  bool flip = (a.back()-a.front()).dot(b.back()-b.front()) < 0;
  Difference d;
  for (int i=0; i<corners; ++i) {
    auto v = b[flip ? corners-1-i : i] - a[i];
    d.dx += v.x;
    d.dy += v.y;
    d.rms += v.dot(v);
  }
  d.dx /= corners;
  d.dy /= corners;
  d.rms = std::sqrt(d.rms / corners);
  d.yaw = std::remainder(double(now.pose.yaw)-ref.pose.yaw, 360.);
  d.pitch = std::remainder(double(ref.pose.pitch)-now.pose.pitch, 360.); // positive up
  d.roll = std::remainder(double(now.pose.roll)-ref.pose.roll, 360.);
  return d;
}

struct Check {
  std::optional<Sample> ref;
  std::optional<Difference> diff, last;
  bool away = false, interrupted = false;
  unsigned count = 0, since = 0, previous = 0, consecutive = 0;
  uint32_t last_stamp = 0;

  bool start(const Sample& s) {
    if (!s.valid()) return false;
    *this = Check{};
    ref = s;
    previous = s.time;
    last_stamp = s.pose.stamp;
    return true;
  }

  bool update(const Sample& s) {
    diff.reset();
    if (!ref) return false;
    if (s.epoch != ref->epoch) {
      *this = Check{};
      interrupted = true;
      return false;
    }
    if (s.time-previous > 400 || !s.valid()) consecutive = 0;
    previous = s.time;
    if (!s.valid()) return false;
    diff = compare(*ref,s);
    if (diff->rms >= departure) away = true;
    if (!away || !(diff->rms < tolerance)) {
      consecutive = 0;
      return false;
    }
    if (last_stamp == s.pose.stamp) return false;
    last_stamp = s.pose.stamp;
    if (!consecutive++) since = s.time;
    if (s.time-since < dwell_ms || consecutive < 3) return false;
    last = diff;
    ++count;
    away = false;
    consecutive = 0;
    return true;
  }
};
} // namespace recenter
