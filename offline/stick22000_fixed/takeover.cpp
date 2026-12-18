#include "jljwholebody_deploy/stick_takeover.hpp"
extern "C" double offset(double elapsed,double duration,double peak) {
  return jljwholebody_deploy::stick_takeover_offset(elapsed,duration,peak);
}
extern "C" double stand_offset(double elapsed, double trim) {
  return jljwholebody_deploy::stick_stand_offset(elapsed,trim);
}
