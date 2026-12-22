#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "stick_inertia.hpp"

namespace jljwholebody_deploy {
class StickFeedback {
public:
  using Ticks = std::array<unsigned,29>;
  using Vector = std::array<double,29>;
  void reset() { *this = StickFeedback{}; }
  void correct(double *q, double *v, unsigned ticks, double roll_kd) {
    Ticks ages;
    ages.fill(ticks);
    correct(q, v, ages, roll_kd);
  }
  // Observer age is local to each measurement. The separate watchdog
  // still checks every motor, including the arms, before calling us.
  void correct(double *q, double *v, const Ticks &ages, double roll_kd) {
    if (!std::isfinite(roll_kd) || !(roll_kd > 0) ||
        *std::max_element(ages.begin(), ages.end()) > 5)
      throw std::runtime_error("Invalid stick feedback age or gain");
    for (unsigned j=0; j<29; ++j) {
      const unsigned ticks=ages[j];
      if (ticks < 2) continue;
      const auto &old = history_[(cursor_ + 6 - ticks) % 6];
      // At five ticks (10 ms), retain 1.5 ms of position prediction for
      // parallel joints instead of dropping from 2 ms to 0.5 ms. Rely
      // slightly less on the effort model for delayed ankle velocities.
      const bool ankle = j == 4 || j == 5 || j == 10 || j == 11;
      const bool waist = j == 13 || j == 14;
      const double gain = ticks == 5 && ankle ? .60 : .65;
      const double fraction = ticks < 5 ? .25 : (waist || ankle ? .15 : .05);
      v[j] += gain * (history_[cursor_][j] - old[j]);
      q[j] += fraction * .002 * ticks * v[j];
      if (ticks > 3 && waist) v[j] *= 1.0 - .175 * (ticks - 3);
    }
    if (roll_kd > 2.) {
      for (auto j : {5,11}) {
        filtered_[j] += (2. / roll_kd) * (v[j] - filtered_[j]);
        v[j] = filtered_[j];
      }
    }
  }
  void record(const double *effort) {
    const auto next = (cursor_+1)%6;
    for (unsigned i=0; i<29; ++i) {
      double decay=0, force=0;
      for (unsigned j=0; j<29; ++j) {
        decay += stick_decay[i][j] * history_[cursor_][j];
        force += ((double(i==j)-stick_decay[i][j])/.8) * effort[j];
      }
      history_[next][i]=decay+force;
    }
    cursor_=next;
  }
private:
  std::array<Vector,6> history_{};
  Vector filtered_{};
  unsigned cursor_=0;
};
}
