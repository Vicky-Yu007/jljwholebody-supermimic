#include "jljwholebody_deploy/stick_takeover.hpp"
#include "jljwholebody_deploy/stick_imu_check.hpp"
// Input and output are wxyz to match MuJoCo. No automatic sign detection.
extern "C" void dm_l1_wxyz(const double *raw, double *aligned) {
  const auto q = jljwholebody_deploy::stick_dm_l1_xyzw(raw[1], raw[2], raw[3], raw[0]);
  aligned[0]=q[3]; aligned[1]=q[0]; aligned[2]=q[1]; aligned[3]=q[2];
}
extern "C" double offset(double elapsed,double duration,double peak) {
  return jljwholebody_deploy::stick_takeover_offset(elapsed,duration,peak);
}
extern "C" double stand_offset(double elapsed, double trim) {
  return jljwholebody_deploy::stick_stand_offset(elapsed,trim);
}

extern "C" double weight(double elapsed, double duration) {
  return jljwholebody_deploy::stick_takeover_weight(elapsed, duration);
}
extern "C" double damped_stand(double age, double trim, double pitch_rate, bool fresh) {
  static thread_local jljwholebody_deploy::StickStandDamping damping;
  return damping.step(age, trim, pitch_rate, fresh);
}

extern "C" int support_snapshot(const double *effort, const double *velocity,
    const double *kp, const double *kd, const double *limits, double *out) {
  try {
    for (int i=0;i<29;++i)
      out[i]=i<15 ? jljwholebody_deploy::stick_support_offset(
        effort[i],velocity[i],kp[i],kd[i],limits[i]) : 0.;
    return 0;
  } catch (...) { return -1; }
}
extern "C" double support_weight(double t) {
  return jljwholebody_deploy::stick_support_weight(t);
}
