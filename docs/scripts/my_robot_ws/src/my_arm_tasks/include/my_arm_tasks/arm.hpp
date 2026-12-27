// The arithmetic of my_arm: where the joints must stand for the tool to be somewhere, and what that means for a servo. No ROS here.
#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <optional>

namespace my_arm
{
constexpr double kShoulder = 0.0925, kUpper = 0.120, kFore = 0.130, kTool = 0.100;  // m, as in my_arm.urdf.xacro
constexpr std::array<double, 5> kLower{-1.449, -1.620, -0.550, -1.396, -0.611}, kUpperLimit{1.518, 1.220, 1.550, 1.571, 1.571};
using Joints = std::array<double, 5>;

// --8<-- [start:reach]
/// Joints that put the tool at x, y, z [m, frame base], tilted `tilt` rad away
/// from straight up. M_PI points straight down.
inline std::optional<Joints> reach(double x, double y, double z, double tilt = M_PI)
{
  // the wrist, in the plane of the arm: r outwards, h above the shoulder
  const double r = std::hypot(x, y) - kTool * std::sin(tilt);
  const double h = z - kShoulder - kTool * std::cos(tilt);
  const double c = (r * r + h * h - kUpper * kUpper - kFore * kFore) /
    (2 * kUpper * kFore);
  if (std::abs(c) > 1.0) {return std::nullopt;}  // too far, or too close
  const double elbow = std::acos(c);
  const double shoulder = std::atan2(r, h) -
    std::atan2(kFore * std::sin(elbow), kUpper + kFore * c);
  const Joints q{std::atan2(y, x), shoulder, elbow, 0.0, tilt - shoulder - elbow};
  for (size_t i = 0; i < q.size(); ++i) {
    if (q[i] < kLower[i] || q[i] > kUpperLimit[i]) {return std::nullopt;}
  }
  return q;
}
// --8<-- [end:reach]

// --8<-- [start:servo]
/// One servo: what it is told for an angle of the URDF, and back.
struct Servo
{
  double middle;  // command at which the servo is centred
  double per_rad;  // 637 us/rad for a hobby servo (500 to 2500 us for 180 deg), 652 ticks/rad for a bus servo
  int direction;  // +1, or -1 when it turns the other way than the URDF
  double offset;  // rad, how far the joint is from 0 when the servo is centred
  double lowest, highest;  // what the servo and the frame can bear

  double command(double angle) const
  {
    return std::clamp(middle + direction * (angle - offset) * per_rad, lowest, highest);
  }
  double angle(double reading) const {return offset + direction * (reading - middle) / per_rad;}
};
// --8<-- [end:servo]
}  // namespace my_arm
