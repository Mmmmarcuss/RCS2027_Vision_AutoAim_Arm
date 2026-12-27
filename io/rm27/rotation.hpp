#pragma once
#include <Eigen/Geometry>
#include "protocol.hpp"

namespace rm27 {
constexpr double deg=180.0/3.14159265358979323846;
inline Eigen::Quaterniond orientation(const Feedback& p) {
  return Eigen::AngleAxisd(p.yaw/deg,Eigen::Vector3d::UnitZ()) *
         Eigen::AngleAxisd(p.pitch/deg,Eigen::Vector3d::UnitY()) *
         Eigen::AngleAxisd(p.roll/deg,Eigen::Vector3d::UnitX());
}
}
