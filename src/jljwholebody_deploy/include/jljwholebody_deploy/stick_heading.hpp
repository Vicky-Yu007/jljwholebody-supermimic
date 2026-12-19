#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>
#include <string_view>

namespace jljwholebody_deploy {
// For the 50 Hz stick_22000 reference only. Use yaw relative to takeover,
// never simulated base position, world XY, or an assumed compass north.
class StickHeading {
  double initial_ = 0., turn_ = 0.;
  bool anchored_ = false;
  unsigned stride_ = 0, transfer_ = 0;
  std::array<double, 12> stance_{};

  static double ramp(double u) {
    u = std::clamp(u, 0., 1.);
    return u * u * (3. - 2. * u);
  }
public:
  template<class Policy>
  void update(double *target, const double *position, const Policy &policy,
              double yaw, std::string_view phase, int frame, double lag,
              bool anchor) {
    if (!std::isfinite(yaw)) throw std::runtime_error("Invalid stick heading");
    if (!anchored_) { initial_ = yaw; anchored_ = true; }
    const double relative = std::remainder(yaw - initial_, 6.283185307179586);
    double desired = 0.;
    if (phase == "walk" || phase == "stop_queued") {
      stride_ = std::min(55U, stride_ + 1);
      // The clip repeats every 123 frames. Reverse the differential hip
      // rotation on the other support leg. Fade in after initial loading.
      const double gain = (1. - .2 * lag) * ramp((double(stride_) - 30.) / 25.);
      const double angle = (frame - 410) * (6.283185307179586 / 123.) + 2.;
      desired = gain * std::clamp(.4 * relative, -.04, .04) * std::cos(angle);
    } else {
      stride_ = 0;
    }
    turn_ += std::clamp(.28 * (desired - turn_), -.008, .008);
    if (std::abs(turn_) < 1e-8) turn_ = 0.;
    if (turn_ != 0.) {
      for (unsigned i : {2U, 8U}) {
        const auto &joint = policy.policy_joint(i);
        auto &v = target[joint.hardware_index];
        v = std::clamp(v + joint.direction * (i == 2 ? turn_ : -turn_), joint.lower, joint.upper);
      }
    }
    // The stopped pose can have staggered feet. Retain part of the measured
    // stance during the 100-frame restart, fading to zero before the walk.
    if (!anchor || phase != "restart_transfer") { transfer_ = 0; return; }
    ++transfer_;
    // Retain about a third of the leg pose; stronger holds can drive
    // an unwanted backward step before the second push takes effect.
    const double mix = .34 * ramp(transfer_ / 12.) * (1. - ramp((double(transfer_) - 40.) / 60.));
    for (unsigned i = 0; i < stance_.size(); ++i) {
      const auto &joint = policy.policy_joint(i);
      const auto j = joint.hardware_index;
      if (transfer_ == 1) {
        if (!std::isfinite(position[j])) throw std::runtime_error("Invalid stop position");
        stance_[i] = position[j];
      }
      const double delta = std::clamp(mix * (stance_[i] - target[j]), -.15, .15);
      target[j] = std::clamp(target[j] + delta, joint.lower, joint.upper);
    }
  }
};
}  // namespace jljwholebody_deploy
