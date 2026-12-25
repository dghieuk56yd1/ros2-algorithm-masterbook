// Upgrade V1 for repo A: command ramp in the 50 Hz control task. Header only, no Arduino dependency,
// so it fits lib/amr_core/src/ next to amr_open_loop.h and runs in `pio test -e native`.
#pragma once

namespace amr {

// --8<-- [start:slew]
// Moves `now` towards `goal` by at most `accel * dt`. Call it once per axis (v, w) every control period.
inline float slew(float now, float goal, float accel, float dt) {
  const float step = accel * dt;
  const float diff = goal - now;
  return diff > step ? now + step : (diff < -step ? now - step : goal);
}
// --8<-- [end:slew]

}  // namespace amr
