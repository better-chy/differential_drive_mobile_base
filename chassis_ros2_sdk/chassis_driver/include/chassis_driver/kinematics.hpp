#ifndef CHASSIS_DRIVER__KINEMATICS_HPP_
#define CHASSIS_DRIVER__KINEMATICS_HPP_

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace chassis_driver
{

/// 左右轮目标转速，单位 0.1 RPM，正值表示车体前进。
struct WheelTargets
{
  int16_t left{0};
  int16_t right{0};
};

/// 车体速度，单位 m/s 与 rad/s。
struct BodyVelocity
{
  double linear{0.0};
  double angular{0.0};
};

/// 1 RPM 对应的线速度：2*pi*r/60。
inline double metresPerRpm(double wheel_radius)
{
  return 2.0 * M_PI * wheel_radius / 60.0;
}

/// 差速逆运动学：把车体速度换算成左右轮目标转速（0.1 RPM）。
/// 超出 max_rpm 时按比例同时缩放两侧，保持转弯曲率不变。
inline WheelTargets inverseKinematics(
  double linear, double angular, double wheel_radius, double track_width, double max_rpm)
{
  const double turn = angular * track_width / 2.0;
  const double scale = 600.0 / (2.0 * M_PI * wheel_radius);  // m/s -> 0.1 RPM
  const double left = (linear - turn) * scale;
  const double right = (linear + turn) * scale;
  const double limit = max_rpm * 10.0;
  const double peak = std::max(std::max(std::fabs(left), std::fabs(right)), limit);
  const double ratio = limit / peak;
  WheelTargets targets;
  targets.left = static_cast<int16_t>(std::lround(left * ratio));
  targets.right = static_cast<int16_t>(std::lround(right * ratio));
  return targets;
}

/// 差速正运动学：由左右轮平均转速（0.1 RPM）求车体速度。
inline BodyVelocity forwardKinematics(
  double left_tenths, double right_tenths, double wheel_radius, double track_width)
{
  const double metres_per_tenth = metresPerRpm(wheel_radius) / 10.0;
  const double left = left_tenths * metres_per_tenth;
  const double right = right_tenths * metres_per_tenth;
  BodyVelocity velocity;
  velocity.linear = (left + right) / 2.0;
  velocity.angular = (right - left) / track_width;
  return velocity;
}

}  // namespace chassis_driver

#endif  // CHASSIS_DRIVER__KINEMATICS_HPP_
