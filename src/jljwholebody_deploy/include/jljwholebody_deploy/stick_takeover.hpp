#pragma once
#include <algorithm>
#include <cmath>
#include <stdexcept>
namespace jljwholebody_deploy {
// Only the fixed -> stick path uses this correction. Capture measured JOINT
// effort in the logical hardware coordinates, after parallel reconstruction.
// At entry q_ref=q_meas, so PD otherwise drops the entire static load.
// Retain damping and the existing joint/motor clamps; never integrate effort.
inline double stick_support_offset(double effort, double velocity, double kp,
                                   double kd, double limit) {
  if (!std::isfinite(effort) || !std::isfinite(velocity) ||
      !std::isfinite(kp) || !std::isfinite(kd) || !std::isfinite(limit) ||
      kp <= 0. || kd < 0. || limit <= 0.)
    throw std::runtime_error("Invalid stick handoff state");
  const double bound = std::min(.14, .5 * limit / kp);
  return std::clamp((effort + kd * velocity) / kp, -bound, bound);
}
inline double stick_support_weight(double elapsed) {
  const double t = std::clamp(elapsed / .16, 0., 1.);
  return 1. - t*t*(3. - 2.*t);
}

// A medium load can be lost after the first sample, even when the entire
// position offset fits. Cross-fade measured load into pitch PD for 60 ms.
// Keep at least 25% PD at moderate load; preserve the existing heavy-load
// compensation for the residual beyond the capped position offset. No
// additive torque, no change to eligibility, limits or the feedback timeout.
struct StickAnkleTransfer {
  double held=0., fraction=0., fade_start=0.;
  static StickAnkleTransfer capture(double effort, double velocity, double kp,
                                     double kd, double limit) {
    const double offset=stick_support_offset(effort,velocity,kp,kd,limit);
    const double predicted=kp*offset-kd*velocity;
    const double held=std::clamp(effort,-.75*limit,.75*limit);
    if (predicted*held<=0.) return {};
    const double deficit=std::abs(held)-std::abs(predicted);
    const double f=std::clamp(deficit/(.1*limit),0.,1.);
    // Leave ordinary quiet standing loads (up to 20% of the joint cap)
    // on the existing PD path. Fade in from 8 to 12 Nm on a 40 Nm ankle.
    const double load=std::clamp((std::abs(held)-.20*limit)/(.10*limit),0.,1.);
    const double moderate=.75*load*load*(3.-2.*load);
    return {held, std::max(moderate, f*f*(3.-2.*f))};
  }
  // Roll unloads faster than pitch. Keep at least 35% of live PD throughout.
  // At a 40 Nm limit, loads <= 5 Nm are untouched. The blend reaches its
  // maximum at 10 Nm and the remembered contribution uses at most 14 Nm.
  static StickAnkleTransfer capture_roll(double effort, double velocity, double kp,
                                         double kd, double limit) {
    const double offset=stick_support_offset(effort,velocity,kp,kd,limit);
    const double predicted=kp*offset-kd*velocity;
    if (predicted*effort<=0.) return {};
    const double a=std::clamp((std::abs(effort)/limit-.125)/.125,0.,1.);
    return {std::clamp(effort,-.35*limit,.35*limit), .65*a*a*(3.-2.*a), .010};
  }
  double apply(double pd, double elapsed) const {
    if (!std::isfinite(pd) || !std::isfinite(elapsed) || elapsed<0.)
      throw std::runtime_error("Invalid ankle handoff");
    if (elapsed>=.060 || fraction==0.) return pd;
    const double u=std::max(0.,elapsed-fade_start)/(.060-fade_start);
    const double w=(1.-u*u*(3.-2.*u))*fraction;
    return (1.-w)*pd+w*held;
  }
};

// Both axes are logical joint torques, before the parallel motor mapping.
struct StickAnklePair {
  StickAnkleTransfer pitch, roll;
  void apply(double &pitch_nm, double &roll_nm, double elapsed) const {
    pitch_nm=pitch.apply(pitch_nm,elapsed);
    roll_nm=roll.apply(roll_nm,elapsed);
  }
};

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
