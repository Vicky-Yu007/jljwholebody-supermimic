#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace jljwholebody_deploy {
// Continuous slope at the knee of the curve. Reduce aggressive PD recovery
// before converting joint torques to the two physical waist motor torques.
// Neither this nor the knee spring replaces any hardware effort limit.
inline double stick_soft_effort(double demand, double onset, double span) {
  if (!std::isfinite(demand)) throw std::runtime_error("Non-finite stick effort");
  const double excess=std::abs(demand)-onset;
  if (excess<=0.) return demand;
  return std::copysign(onset+span*std::tanh(excess/span),demand);
}
// Direct-drive waist yaw is independent of the two parallel waist motors.
// Preserve low-load stiffness. Bend high demands smoothly before the logical
// joint clamp, keeping 5% headroom. Do not change the hardware limits.
inline double stick_waist_yaw_effort(double demand, double limit) {
  if (!std::isfinite(limit) || limit <= 0.)
    throw std::runtime_error("Invalid waist yaw limit");
  return stick_soft_effort(demand, .75*limit, .20*limit);
}
inline double stick_knee_effort(double demand) {
  return stick_soft_effort(demand,90.,22.);
}
inline void stick_waist_effort(double &pitch, double &roll) {
  const double magnitude=std::hypot(pitch,roll);
  if (magnitude<=24.) return;
  const double scale=stick_soft_effort(magnitude,24.,7.)/magnitude;
  pitch*=scale;
  roll*=scale;
}
}
