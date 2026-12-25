// Mecanum kinematics for the ESP32 (proposal, not in the original repo). Wheel order: FL, FR, RL, RR.
#pragma once
#include <cmath>

namespace amr {

struct MecanumGeometry { float r, k; };          // wheel radius [m]; k = half wheelbase + half track [m]
struct Twist2D { float vx, vy, wz; };            // body frame, x forward, y left [m/s, m/s, rad/s]

// --8<-- [start:inverse]
// Wheel rates [rad/s] for a twist, scaled as a whole so that no wheel exceeds w_max. Returns the scale used.
inline float mecanumInverse(const MecanumGeometry& g, const Twist2D& t, float w_max, float w[4]) {
  const float z = g.k * t.wz;
  const float peak = (std::fabs(t.vx) + std::fabs(t.vy) + std::fabs(z)) / g.r;
  const float s = peak > w_max ? w_max / peak : 1.0f;
  const float q = s / g.r;
  w[0] = q * (t.vx - t.vy - z);
  w[1] = q * (t.vx + t.vy + z);
  w[2] = q * (t.vx + t.vy - z);
  w[3] = q * (t.vx - t.vy + z);
  return s;
}
// --8<-- [end:inverse]

inline Twist2D mecanumForward(const MecanumGeometry& g, const float w[4]) {
  const float q = g.r / 4;
  return {q * (w[0] + w[1] + w[2] + w[3]), q * (-w[0] + w[1] + w[2] - w[3]), q / g.k * (-w[0] + w[1] - w[2] + w[3])};
}

// Zero when the four rates belong to one rigid motion [rad/s].
inline float mecanumNull(const float w[4]) { return 0.5f * (w[0] + w[1] - w[2] - w[3]); }

// Replace the rate of one wheel by the value the other three imply.
inline void mecanumRebuild(float w[4], int bad) {
  const float e = 2 * mecanumNull(w);
  w[bad] += bad < 2 ? -e : e;
}

}  // namespace amr
