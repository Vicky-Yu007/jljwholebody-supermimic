#pragma once
#include <array>
#include <cmath>
#include <cstdint>

namespace jljwholebody_deploy {

// Profile-specific correction for the recorded DM-IMU-L1 Euler stream.
// The attitude's XY signs disagree with BOTH specific force and body rates.
// With R=Rz(yaw) Ry(pitch) Rx(roll), F R F (F=diag(-1,-1,1)) reverses
// roll and pitch, preserving yaw, quaternion sign equivalence and norm.
// This changes the Euler convention only. Apply the mounting transform
// separately, and never infer mounting or auto-switch convention at runtime.
inline std::array<double,4> stick_dm_l1_xyzw(double x, double y, double z, double w) {
  return {-x, -y, z, w};
}

// Entry check only. For a body-fixed gyro, g_body = R^T g_world implies
// dg_body/dt = g_body x omega_body. Compare 20 ms integrals on the same
// message clock. A constant sensor mounting rotation cannot fix a mismatch
// between *two* different coordinate conventions in one Imu message.
class StickImuCheck {
public:
  enum class Result { Insufficient, Conflict, Consistent };
  using Gravity = std::array<float, 3>;
  using Gyro = std::array<double, 3>;

  void reset() { *this = {}; }

  Result sample(std::int64_t ns, const Gravity &g, const Gyro &w) {
    if (ns <= 0 || !finite(g) || !finite(w)) {
      reset();
      return Result::Insufficient;
    }
    const Rate rate{g[1]*w[2]-g[2]*w[1], g[2]*w[0]-g[0]*w[2]};
    if (!last_ || ns <= last_ || ns-last_ > 10000000) {
      reset();
      start_=last_=ns;
      base_=g;
      last_rate_=rate;
      return Result::Insufficient;
    }
    for (unsigned i=0;i<2;++i)
      predicted_[i] += .5e-9 * (ns-last_) * (rate[i]+last_rate_[i]);
    last_=ns;
    last_rate_=rate;
    if (ns-start_ < 20000000) return result_;
    const double dt=(ns-start_)*1.e-9;
    for (unsigned i=0;i<2;++i) {
      const double p=predicted_[i]/dt, a=(g[i]-base_[i])/dt;
      ring_[cursor_][i]={a*a,p*p,a*p};
    }
    cursor_=(cursor_+1)%ring_.size();
    if (count_<ring_.size()) ++count_;
    start_=ns;
    base_=g;
    predicted_={};
    if (count_ != ring_.size()) return Result::Insufficient;
    result_=Result::Consistent;
    for (unsigned i=0;i<2;++i) {
      double measured=0., expected=0., dot=0.;
      for (const auto &block:ring_) {
        measured+=block[i].aa;
        expected+=block[i].pp;
        dot+=block[i].ap;
      }
      // A motionless signal cannot establish its sign. Never auto-flip
      // axes or silently approve a missing axis.
      // Use the ratio of matched power to total power. This also rejects
      // a gyro with the right sign but an implausible scale. A quiet simulated
      // fixed pose still has measurable sub-milliradian/s roll corrections.
      constexpr double floor = 2.e-4;
      if (measured<count_*floor*floor || expected<count_*floor*floor)
        result_=Result::Insufficient;
      else if (!(2.*dot>.8*(measured+expected))) {
        result_=Result::Conflict;
        break;
      }
    }
    return result_;
  }
private:
  template<class T> static bool finite(const T &v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
  }
  using Rate = std::array<double,2>;
  struct Products { double aa, pp, ap; };
  std::array<std::array<Products,2>,50> ring_{};
  unsigned cursor_=0, count_=0;
  std::int64_t start_=0, last_=0;
  Gravity base_{};
  Rate last_rate_{}, predicted_{};
  Result result_=Result::Insufficient;
};
}
