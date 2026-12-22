#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>

namespace jljwholebody_deploy {

// Protective stop, never a policy or an enable command. The control loop owns
// this object. A trip inhibits TX; only the immediately following complete,
// newly received snapshot can establish a guarded impedance stop.
class StickStandStop {
public:
  struct Axis {
    double age_ms, q, v, effort, kp, kd, lower, upper, limit;
    bool support;  // leg or waist, including both motors in each parallel pair
    bool ankle = false;
  };
  using Pose = std::array<double,29>;
  struct Fixed { Pose position{}, pitch_slope{}; };
  using Batch = std::array<Axis,29>;
  enum class Action { Passive, Inhibit, Hold };

  // A fixed target is supplied only for a quiet, verified fixed -> stick entry.
  // Never use the late sample to construct an impedance target.
  Action trip(double now_ms, const Batch &batch, bool eligible, const Fixed *fixed = nullptr) {
    reset();
    if (!eligible || !std::isfinite(now_ms)) return Action::Passive;
    unsigned late = 0, support = 0;
    for (const auto &x : batch) {
      if (!valid(x) || std::abs(x.v) > (fixed ? entry_speed(x) : .20)) return Action::Passive;
      if (x.support) ++support;
      if (x.age_ms > 10.) {
        if (x.support || x.age_ms > 12.) return Action::Passive;
        ++late;
      }
    }
    if (late != 1 || support != 15) return Action::Passive;
    if (fixed) {
      fixed_ = *fixed;
      early_ = braking_ = true;
    }
    trip_ms_ = now_ms;
    return action_ = Action::Inhibit;
  }

  Action step(double now_ms, const Batch &batch, bool healthy, bool quiet_imu = true, double pitch_rate = 0.) {
    if (!healthy || !std::isfinite(now_ms) || action_ == Action::Passive) return reset();
    const bool first = action_ == Action::Inhibit;
    const double elapsed = now_ms - trip_ms_;
    if (first && !(elapsed > 0. && elapsed <= 4.)) return reset();
    if (first) {
      start_ms_ = last_ms_ = quiet_since_ms_ = now_ms;
      filtered_rate_ = 0.;
    }
    const double dt = now_ms - start_ms_;
    if (dt < 0.) return reset();
    const double u = std::min(1., dt / 100.);
    const double blend = u*u*(3.-2.*u);
    bool quiet = quiet_imu && dt >= 100.;
    // A small, non-integrating pitch damper around the latched fixed pose.
    // No trim during the return ramp, and none on an ordinary standing stop.
    if (early_ && dt >= 100.) {
      if (!std::isfinite(pitch_rate) || now_ms < last_ms_) return reset();
      const double delta = now_ms-last_ms_;
      filtered_rate_ += delta/(50.+delta)*(pitch_rate-filtered_rate_);
    }
    last_ms_ = now_ms;
    for (std::size_t i = 0; i < batch.size(); ++i) {
      const auto &x = batch[i];
      if (!valid(x) || x.age_ms > 10.) return reset();
      if (first) {
        // All 29 kernel receive stamps must postdate the aborted cycle.
        if (x.age_ms >= elapsed || std::abs(x.v) > (braking_ ? entry_speed(x) : .20)) return reset();
        // Capture the equilibrium once, with no ongoing feed-forward.
        // During the early brake, the initial stiffness is one quarter of fixed.
        const double offset = x.support ? x.effort / x.kp : 0.;
        if (std::abs(offset) > .10 || std::abs(x.effort) > .5*x.limit) return reset();
        reference_[i] = x.q + offset;
        if (braking_ && x.support) {
          if (!(fixed_.position[i] >= x.lower && fixed_.position[i] <= x.upper) ||
              std::abs(fixed_.position[i]-reference_[i]) > (x.ankle ? .40 : .10)) return reset();
          start_[i] = reference_[i];
        }
      }
      kp_[i] = x.kp;
      kd_[i] = x.kd;
      if (braking_) {
        if (std::abs(x.v) > (x.ankle ? 7. : 2.)) return reset();
        quiet = quiet && std::abs(x.v) <= .20;
      }
      if (early_ && x.support) {
        // Return only support motors to the last fixed equilibrium over 100 ms.
        // Keep the arms at the fresh stop pose. Zero desired velocity and feedforward.
        const double trim = std::clamp(.04*filtered_rate_*fixed_.pitch_slope[i],-.01,.01);
        reference_[i] = start_[i] + blend*(fixed_.position[i]-start_[i]) + trim;
        kp_[i] = x.kp*(.25 + .75*blend);
        kd_[i] = 4. - blend;
      }
      const double estimated = kp_[i]*(reference_[i]-x.q)-kd_[i]*x.v;
      if (!(reference_[i] >= x.lower && reference_[i] <= x.upper &&
            std::abs(estimated) < x.limit)) return reset();
    }
    if (braking_) {
      if (!quiet) quiet_since_ms_ = now_ms;
      if (quiet && now_ms-quiet_since_ms_ >= 20.) braking_ = false;
      else if (dt >= 500.) return reset();
    }
    return action_ = Action::Hold;
  }

  bool waiting() const { return action_ == Action::Inhibit; }
  bool braking() const { return braking_ && !waiting(); }
  double kp(std::size_t axis) const { return kp_.at(axis); }
  double kd(std::size_t axis) const { return kd_.at(axis); }
  double position(std::size_t axis) const { return reference_.at(axis); }

private:
  static double entry_speed(const Axis &x) { return x.ankle ? 4. : 1.; }
  static bool valid(const Axis &x) {
    return std::isfinite(x.age_ms) && x.age_ms >= 0. && std::isfinite(x.q) &&
      std::isfinite(x.v) && std::isfinite(x.effort) && std::isfinite(x.limit) &&
      x.limit > 0. && std::abs(x.effort) < x.limit &&
      x.kp > 0. && x.kp <= 500. && x.kd >= 0. && x.kd <= 5. &&
      std::isfinite(x.lower) && std::isfinite(x.upper) &&
      x.q >= x.lower && x.q <= x.upper;
  }
  Action reset() { early_ = braking_ = false; return action_ = Action::Passive; }
  Action action_ = Action::Passive;
  double trip_ms_ = 0.;
  bool early_ = false, braking_ = false;
  double start_ms_ = 0., quiet_since_ms_ = 0.;
  double last_ms_ = 0., filtered_rate_ = 0.;
  Fixed fixed_{};
  Pose reference_{}, start_{}, kp_{}, kd_{};
};
}  // namespace jljwholebody_deploy
