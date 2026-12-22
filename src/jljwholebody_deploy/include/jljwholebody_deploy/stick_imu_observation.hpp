#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace jljwholebody_deploy {
// The filtered sample remains authoritative for the entry/stop gate and
// safety checks. Only the stick policy may recover a bounded portion of
// the filter lag from the same validated, mount-corrected IMU sample.
struct StickImuObservation {
  std::array<float, 3> omega;
  std::array<float, 3> gravity;
  double yaw;

  void align(const StickImuObservation &sample, double motor_ms, bool moving=true) {
    if (!std::isfinite(motor_ms) || motor_ms < 0. || motor_ms > 10.)
      throw std::runtime_error("Invalid feedback interval for stick observation");
    const double gain = std::clamp((motor_ms - 6.) / 2., 0., 1.);
    if (gain == 0.) return;
    auto mix = [gain](auto &base, const auto &raw, double limit) {
      const double delta = std::hypot(double(raw[0])-base[0], double(raw[1])-base[1],
                                      double(raw[2])-base[2]);
      if (!std::isfinite(delta)) throw std::runtime_error("Invalid IMU difference");
      const double weight = gain * (delta > limit ? limit/delta : 1.);
      for (int i=0; i<3; ++i)
        base[i] = float(base[i] + weight * (double(raw[i])-base[i]));
    };
    // Lower gyro correction while taking over a static pose with fresher legs.
    const double limit = moving ? .25 : .12 + .13 * std::clamp((motor_ms-8.)/2.,0.,1.);
    mix(omega, sample.omega, limit);
    mix(gravity, sample.gravity, .025);
    const double norm = std::hypot(double(gravity[0]),double(gravity[1]),double(gravity[2]));
    if (!(norm > .99 && norm < 1.01)) throw std::runtime_error("Invalid stick gravity");
    if (std::abs(norm-1.) > 1.e-6)
      for (auto &v:gravity) v=float(v/norm);
    const double turn = std::remainder(sample.yaw-yaw, 6.283185307179586);
    if (!std::isfinite(turn)) throw std::runtime_error("Invalid stick yaw");
    yaw += gain * std::clamp(turn, -.025, .025);
  }
};
} // namespace jljwholebody_deploy
