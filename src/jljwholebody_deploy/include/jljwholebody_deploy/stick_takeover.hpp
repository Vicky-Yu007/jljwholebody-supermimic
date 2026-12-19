#pragma once
#include <algorithm>
#include <cmath>
namespace jljwholebody_deploy {
inline double stick_stand_offset(double elapsed, double trim) {
  const double u = std::clamp(elapsed / 0.2, 0.0, 1.0);
  return trim*u*u*(3.0-2.0*u);
}
// Retain the full handoff window and the original ankle pulse clock.
// Front-load feedback authority while keeping zero endpoint slopes.
inline double stick_takeover_weight(double elapsed, double duration) {
  if (duration <= 0.) return 1.;
  const double remaining = 1. - std::clamp(elapsed / duration, 0., 1.);
  const double u = 1. - remaining * remaining * remaining;
  return u * u * (3. - 2. * u);
}

// Unload a small part of the negative stance trim when the body pitches
// forward. No extra ankle bias at either end of the fixed transition.
class StickStandDamping {
  double filtered_ = 0.;
  double previous_ = -1.;
  static double ramp(double x) {
    x = std::clamp(x, 0., 1.);
    return x * x * (3. - 2. * x);
  }
public:
  void reset() { filtered_ = 0.; previous_ = -1.; }
  double step(double age, double trim, double pitch_rate, bool fresh) {
    if (age < previous_ || age == 0.) reset();
    const double dt = previous_ < 0. ? .002 : std::clamp(age - previous_, 0., .01);
    previous_ = age;
    const double rate = fresh && std::isfinite(pitch_rate) ? pitch_rate : 0.;
    filtered_ += dt / (.08 + dt) * (rate - filtered_);
    const double base = stick_stand_offset(age, trim);
    if (trim >= 0. || age >= 4.5) return base;
    const double window = ramp((age - .25) / .15) * (1. - ramp(age - 3.5));
    return std::min(0., base + window * std::clamp(.09 * filtered_, 0., .012));
  }
};
// Transient ankle pitch offset in policy coordinates. Zero value and slope at both ends.
inline double stick_takeover_offset(double elapsed, double duration, double peak) {
  if (elapsed <= 0 || elapsed >= duration) return 0;
  const double t = elapsed / duration;
  const double a = 4.0*t*(1.0-t);
  return peak*a*a;
}
}
