#pragma once
#include <algorithm>
namespace jljwholebody_deploy {
// Transient ankle pitch offset in policy coordinates. Zero value and slope at both ends.
inline double stick_takeover_offset(double elapsed, double duration, double peak) {
  if (elapsed <= 0 || elapsed >= duration) return 0;
  const double t = elapsed / duration;
  const double a = 4.0*t*(1.0-t);
  return peak*a*a;
}
}
