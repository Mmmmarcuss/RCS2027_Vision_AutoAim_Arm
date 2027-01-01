#ifndef AUTO_AIM__SHOOTER_HPP
#define AUTO_AIM__SHOOTER_HPP

#include <chrono>
#include <string>

#include "io/command.hpp"
#include "tasks/auto_aim/aimer.hpp"

namespace auto_aim
{
class Shooter
{
public:
  Shooter(const std::string & config_path);
  void reset() { last_command_ = {}; advice_ = false; last_ready_ = {}; }

  bool shoot(
    const io::Command & command, const auto_aim::Aimer & aimer,
    const std::list<auto_aim::Target> & targets, const Eigen::Vector3d & gimbal_pos);

private:
  io::Command last_command_{};
  double judge_distance_;
  double first_tolerance_;
  double second_tolerance_;
  bool auto_fire_;
  double fire_hold_ms_{0.0};                          // 置 1 后最小保持时长(ms)
  bool advice_{false};                                // 带保持的开火建议
  std::chrono::steady_clock::time_point last_ready_{}; // 上次 ready 的时刻
};
}  // namespace auto_aim

#endif  // AUTO_AIM__SHOOTER_HPP
