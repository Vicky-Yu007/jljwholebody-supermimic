#pragma once
#include <algorithm>
#include <array>
#include <cmath>

namespace jljwholebody_deploy {

// Level floor, settled double support only. Both legs must agree before
// estimating a small pitch offset. Never replace the safety IMU or learn
// a new offset while walking or stopping.
class StickAttitude {
  using V = std::array<double, 3>;
  static constexpr double degree = 0.017453292519943295;
  static V rotate(V v, V a, double t) {
    const double s=std::sin(t), c=std::cos(t);
    const double d=(1-c)*(a[0]*v[0]+a[1]*v[1]+a[2]*v[2]);
    return {c*v[0]+s*(a[1]*v[2]-a[2]*v[1])+d*a[0],
            c*v[1]+s*(a[2]*v[0]-a[0]*v[2])+d*a[1],
            c*v[2]+s*(a[0]*v[1]-a[1]*v[0])+d*a[2]};
  }
  // A00 leg axes in the zero pose, from sole normal to pelvis coordinates.
  static V leg(const double *q, double side) {
    constexpr double k=0.7071067811865475244;
    auto v=rotate({0,0,-1},{1,0,0},q[5]);
    v=rotate(v,{0,1,0},q[4]-side*q[3]);
    v=rotate(v,{0,0,1},-q[2]);
    v=rotate(v,{1,0,0},q[1]);
    return rotate(v,{0,side*k,-k},q[0]);
  }
  double sum_=0, squared_=0, bias_=0, blend_=1;
  unsigned count_=0, ramp_=0;
  bool frozen_=false;

public:
  double applied() const { return bias_*ramp_*blend_/100.; }

  template<class Policy>
  void update(bool stationary, bool ready, bool stopping, const double *position,
              std::array<float,3> &g, const Policy &policy) {
    if (!frozen_ && !stationary) {
      count_=0; sum_=squared_=0;
    }
    if (!frozen_ && stationary) {
      double q[12];
      for (unsigned i=0;i<12;++i) {
        const auto &j=policy.policy_joint(i);
        q[i]=j.direction*(position[j.hardware_index]-j.offset_rad);
      }
      const auto a=leg(q,-1.), b=leg(q+6,1.);
      const double cosine=a[0]*b[0]+a[1]*b[1]+a[2]*b[2];
      const double delta=std::atan2(double(g[0]),-double(g[2]))-
                         std::atan2(a[0]+b[0],-a[2]-b[2]);
      if (cosine>=std::cos(1.5*degree) && std::abs(delta)<2.5*degree) {
        ++count_; sum_+=delta; squared_+=delta*delta;
      } else {
        count_=0; sum_=squared_=0;
      }
      if (ready && count_>=25) {
        const double mean=sum_/count_;
        if (squared_/count_-mean*mean < .01*degree*degree && std::abs(mean)>.3*degree)
          bias_=std::clamp(.90*mean,-2*degree,2*degree);
        frozen_=true;
      }
    }
    if (!frozen_ || bias_==0.) return;
    // Restore the measured pitch smoothly for the raw-IMU stop and restart guard.
    blend_+=std::clamp((stopping?0.:1.)-blend_,-.02,.02);
    const double c=std::cos(applied()), s=std::sin(applied());
    const double x=g[0], z=g[2];
    g[0]=c*x+s*z; g[2]=c*z-s*x;
    if (ramp_<100) ++ramp_;
  }
};
}
