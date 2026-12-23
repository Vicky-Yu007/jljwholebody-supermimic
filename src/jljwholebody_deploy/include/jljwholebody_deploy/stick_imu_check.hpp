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
    observe(ns,g,rate);
    for (unsigned i=0;i<2;++i)
      predicted_[i] += .5e-9 * (ns-last_) * (rate[i]+last_rate_[i]);
    last_=ns;
    last_rate_=rate;
    if (ns-start_ < 20000000) return result_;
    const double dt=(ns-start_)*1.e-9;
    for (unsigned i=0;i<2;++i) {
      const double p=predicted_[i]/dt, a=(g[i]-base_[i])/dt;
      ring_[cursor_][i]={a,p};
    }
    cursor_=(cursor_+1)%ring_.size();
    if (count_<ring_.size()) ++count_;
    start_=ns;
    base_=g;
    predicted_={};
    if (count_ != ring_.size()) return Result::Insufficient;
    result_=Result::Consistent;
    bool strong=true;
    for (unsigned i=0;i<2;++i) {
      Moments direct{}, last_200ms{};
      for (unsigned j=0;j<count_;++j) {
        const auto &block=ring_[(cursor_+j)%count_][i];
        direct.add(block.a,block.p);
        if (j>=count_-10) last_200ms.add(block.a,block.p);
      }
      // A quiet axis may use recent two-axis evidence only while new
      // 20 ms increments and high-rate measurements still agree.
      if (!direct.has_motion()) {
        strong=false;
        if (!confirmed_ns_ || ns-confirmed_ns_>3500000000LL || !native_ok_ ||
            !direct.matches(1.e-4, .90) || !last_200ms.matches(5.e-5,.85) ||
            2.*direct.ap<=.9*(direct.aa+direct.pp))
          result_=Result::Insufficient;
        continue;
      }
      // Strong recent reversal overrides even an earlier, larger motion.
      if (-2.*last_200ms.ap>.8*(last_200ms.aa+last_200ms.pp))
        { confirmed_ns_=0; return result_=Result::Conflict; }
      if (2.*direct.ap>.8*(direct.aa+direct.pp)) continue;
      // Even when DC drift dominates, the 20 ms changes must still covary.
      if (!(recent_ && ns-evidence_ns_<=3500000000LL &&
            direct.ap>direct.a*direct.p/direct.n))
        { confirmed_ns_=0; return result_=Result::Conflict; }
    }
    if (result_==Result::Consistent && strong) confirmed_ns_=ns;
    if (result_==Result::Conflict) confirmed_ns_=0;
    return result_;
  }
private:
  static constexpr double floor = 2.e-4;
  template<class T> static bool finite(const T &v) {
    return std::isfinite(v[0]) && std::isfinite(v[1]) && std::isfinite(v[2]);
  }
  using Rate = std::array<double,2>;
  // A quiet stand can have a nearly constant gyro offset larger than the
  // residual roll motion. Keep the direct 20 ms test above as the primary
  // path. The alternate evidence must agree at BOTH time scales on BOTH axes:
  //   * a continuous second of overlapping 60 ms integrals during recent motion
  //   * the latest second AND latest 200 ms of native sample increments.
  // The former rejects correlated high-frequency sensor noise. The latter
  // prevents reusing old evidence after a convention/scale change or a freeze.
  // Only the score is centered. No gyro/attitude/control values are changed.
  struct Moments {
    double n=0, a=0, p=0, aa=0, pp=0, ap=0;
    void add(double x,double y,double weight=1.) {
      n+=weight; a+=weight*x; p+=weight*y;
      aa+=weight*x*x; pp+=weight*y*y; ap+=weight*x*y;
    }
    void merge(const Moments &m) {
      n+=m.n; a+=m.a; p+=m.p; aa+=m.aa; pp+=m.pp; ap+=m.ap;
    }
    bool has_motion() const {
      return n>0. && aa>=n*floor*floor && pp>=n*floor*floor;
    }
    bool matches(double minimum=floor, double score=.8) const {
      // Do not explain away an arbitrary mismatch as a DC sensor bias.
      if (!(n>0. && std::abs(a-p)<=.01*n)) return false;
      double x=aa-a*a/n, y=pp-p*p/n, z=ap-a*p/n;
      return x>=n*minimum*minimum && y>=n*minimum*minimum && 2.*z>score*(x+y);
    }
  };
  using Pair=std::array<Moments,2>;
  struct Block {
    Pair native{};
    Rate measured{}, integrated{};
    double dt=0.;
  };
  // 100 consecutive 10 ms scores, each formed from the preceding 6 blocks.
  std::array<Block,105> history_{};
  Block partial_{};
  Gravity previous_{};
  std::int64_t block_start_=0, evidence_ns_=0;
  unsigned index_=0, size_=0;
  bool recent_=false, native_ok_=false;
  std::int64_t confirmed_ns_=0;

  void observe(std::int64_t ns,const Gravity &g,const Rate &rate) {
    if (!block_start_) {
      block_start_=last_;
      previous_=base_;
    }
    const double dt=(ns-last_)*1.e-9;
    for (unsigned i=0;i<2;++i) {
      // Compare the gravity increment to the rate from the same report,
      // averaging the end-sample and trapezoidal estimates to account for
      // within-sample integration. Time weighting handles nonuniform stamps.
      const double mean=.5*(rate[i]+last_rate_[i]);
      const double dg=double(g[i])-previous_[i];
      partial_.native[i].add(dg/dt,.5*(rate[i]+mean),dt);
      partial_.integrated[i]+=dt*mean;
      partial_.measured[i]+=dg;
    }
    previous_=g;
    if (ns-block_start_<10000000) return;
    partial_.dt=(ns-block_start_)*1.e-9;
    block_start_=ns;
    history_[index_]=partial_;
    index_=(index_+1)%history_.size();
    partial_={};
    if (size_<history_.size()) ++size_;
    if (size_<history_.size()) return;

    Pair motion{}, current{}, latest{};
    Rate measured{},integrated{};
    double duration=0.;
    for (unsigned j=0;j<history_.size();++j) {
      const auto &block=history_[(index_+j)%history_.size()];
      const auto &old=history_[(index_+j+history_.size()-6)%history_.size()];
      duration+=block.dt-(j<6 ? 0. : old.dt);
      for (unsigned i=0;i<2;++i) {
        measured[i]+=block.measured[i]-(j<6 ? 0. : old.measured[i]);
        integrated[i]+=block.integrated[i]-(j<6 ? 0. : old.integrated[i]);
        if (j<5) continue;
        motion[i].add(measured[i]/duration,integrated[i]/duration);
        current[i].merge(block.native[i]);
        if (j>=history_.size()-20) latest[i].merge(block.native[i]);
      }
    }
    auto both=[](const Pair &v) {return v[0].matches() && v[1].matches();};
    if (both(motion)) evidence_ns_=ns;
    native_ok_=both(current) && both(latest);
    recent_=evidence_ns_ && both(current) && both(latest);
  }
  struct Products { double a, p; };
  std::array<std::array<Products,2>,50> ring_{};
  unsigned cursor_=0, count_=0;
  std::int64_t start_=0, last_=0;
  Gravity base_{};
  Rate last_rate_{}, predicted_{};
  Result result_=Result::Insufficient;
};
}
