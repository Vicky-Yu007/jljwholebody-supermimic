#include "jljwholebody_deploy/stick_takeover.hpp"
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
