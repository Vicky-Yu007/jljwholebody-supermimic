#pragma once

#include <array>
#include <cmath>
#include <cstddef>

namespace jljwholebody_deploy {

// Protective stop, never a policy or an enable command. The control loop owns
// this object. A trip inhibits TX; only the immediately following complete,
// newly received snapshot can establish a stationary impedance reference.
class StickStandStop {
public:
  struct Axis {
    double age_ms, q, v, effort, kp, kd, lower, upper, limit;
    bool support;  // leg or waist, including both motors in each parallel pair
  };
  using Batch = std::array<Axis,29>;
  enum class Action { Passive, Inhibit, Hold };

  Action trip(double now_ms, const Batch &batch, bool eligible) {
    reset();
    if (!eligible || !std::isfinite(now_ms)) return Action::Passive;
    unsigned late = 0, support = 0;
    for (const auto &x : batch) {
      if (!valid(x) || std::abs(x.v) > .20) return Action::Passive;
      if (x.support) ++support;
      if (x.age_ms > 10.) {
        if (x.support || x.age_ms > 12.) return Action::Passive;
        ++late;
      }
    }
    if (late != 1 || support != 15) return Action::Passive;
    trip_ms_ = now_ms;
    return action_ = Action::Inhibit;
  }

  Action step(double now_ms, const Batch &batch, bool healthy) {
    if (!healthy || !std::isfinite(now_ms) || action_ == Action::Passive) return reset();
    const bool first = action_ == Action::Inhibit;
    const double elapsed = now_ms - trip_ms_;
    if (first && !(elapsed > 0. && elapsed <= 4.)) return reset();
    for (std::size_t i = 0; i < batch.size(); ++i) {
      const auto &x = batch[i];
      if (!valid(x) || x.age_ms > 10.) return reset();
      if (first) {
        // All 29 kernel receive stamps must postdate the aborted cycle.
        if (x.age_ms >= elapsed || std::abs(x.v) > .20) return reset();
        // Reproduce the static load at zero speed using the normal fixed
        // gains. No ongoing feed-forward and no repeated re-anchoring.
        const double offset = x.support ? x.effort / x.kp : 0.;
        if (std::abs(offset) > .10 || std::abs(x.effort) > .5*x.limit) return reset();
        reference_[i] = x.q + offset;
      }
      const double estimated = x.kp*(reference_[i]-x.q)-x.kd*x.v;
      if (!(reference_[i] >= x.lower && reference_[i] <= x.upper &&
            std::abs(estimated) < x.limit)) return reset();
    }
    return action_ = Action::Hold;
  }

  bool waiting() const { return action_ == Action::Inhibit; }
  double position(std::size_t axis) const { return reference_.at(axis); }

private:
  static bool valid(const Axis &x) {
    return std::isfinite(x.age_ms) && x.age_ms >= 0. && std::isfinite(x.q) &&
      std::isfinite(x.v) && std::isfinite(x.effort) && std::isfinite(x.limit) &&
      x.limit > 0. && std::abs(x.effort) < x.limit &&
      x.kp > 0. && x.kp <= 500. && x.kd >= 0. && x.kd <= 5. &&
      std::isfinite(x.lower) && std::isfinite(x.upper) &&
      x.q >= x.lower && x.q <= x.upper;
  }
  Action reset() { return action_ = Action::Passive; }
  Action action_ = Action::Passive;
  double trip_ms_ = 0.;
  std::array<double,29> reference_{};
};
}  // namespace jljwholebody_deploy
