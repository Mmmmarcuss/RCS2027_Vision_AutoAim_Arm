#include "shooter.hpp"

#include <yaml-cpp/yaml.h>

#include "tools/math_tools.hpp"

namespace auto_aim
{
Shooter::Shooter(const std::string & config_path)
{
  auto yaml = YAML::LoadFile(config_path);
  first_tolerance_ = yaml["first_tolerance"].as<double>() / 57.3;    // degree to rad
  second_tolerance_ = yaml["second_tolerance"].as<double>() / 57.3;  // degree to rad
  judge_distance_ = yaml["judge_distance"].as<double>();
  auto_fire_ = yaml["auto_fire"].as<bool>();
  fire_hold_ms_ = yaml["fire_hold_ms"] ? yaml["fire_hold_ms"].as<double>() : 0.0;
}

bool Shooter::shoot(
  const io::Command & command, const auto_aim::Aimer & aimer,
  const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos)
{
  bool ready = false;
  if (command.control && !targets.empty() && auto_fire_) {
    auto target_x = targets.front().ekf_x()[0];
    auto target_y = targets.front().ekf_x()[2];
    auto tolerance = std::sqrt(tools::square(target_x) + tools::square(target_y)) > judge_distance_
                       ? second_tolerance_
                       : first_tolerance_;
    ready = last_command_.control &&
      std::abs(last_command_.yaw - command.yaw) < tolerance * 2 &&  //此时认为command突变不应该射击
      std::abs(gimbal_pos[0] - last_command_.yaw) < tolerance &&    //应该减去上一次command的yaw值
      aimer.debug_aim_point.valid;
    last_command_ = command;
  } else {
    last_command_ = {};  // 只清连续性，不清 advice_（交给下面的保持逻辑）
  }

  // 最小保持：置 1 后即使 ready 短暂变 false，也再保持 fire_hold_ms_ 毫秒
  auto now = std::chrono::steady_clock::now();
  if (ready) last_ready_ = now;
  if (!advice_) {
    if (ready) advice_ = true;
  } else if (!ready &&
             std::chrono::duration<double, std::milli>(now - last_ready_).count() >= fire_hold_ms_) {
    advice_ = false;
  }
  return advice_;
}

}  // namespace auto_aim
