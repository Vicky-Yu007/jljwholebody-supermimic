#pragma once
#include <array>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include "stick_inertia.hpp"

namespace jljwholebody_deploy {
class StickFeedback {
public:
  using Vector = std::array<double,29>;
  void reset() { *this = StickFeedback{}; }
  void correct(double *q, double *v, unsigned ticks, double roll_kd) {
    if (ticks > 5 || !(roll_kd > 0)) throw std::runtime_error("Invalid stick feedback age or gain");
    if (ticks >= 2) {
      const auto &old = history_[(cursor_ + 6 - ticks) % 6];
      for (unsigned j=0; j<29; ++j) {
        v[j] += 0.65 * (history_[cursor_][j] - old[j]);
        q[j] += (ticks <= 4 ? .25 : .05) * .002 * ticks * v[j];
      }
    }
    // Reduce delayed waist derivative feedback as the sample age approaches 10 ms.
    // Applies only to the PD path, never to policy input or arming checks.
    if (ticks > 3) {
      const double scale = 1.0 - .175 * (ticks - 3);
      for (auto j : {13,14}) v[j] *= scale;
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
