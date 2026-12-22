#pragma once
#include <algorithm>
#include <array>
#include <cmath>
#include <stdexcept>

namespace jljwholebody_deploy {

// Estimate *effective* lag not covered by the host receive clock. MIT feedback
// is measured effort, not an acknowledgement or a motor timestamp. Use only
// bilateral, time-varying evidence. Never change a MotorState or its watchdog.
class StickDelay {
public:
  using Vector = std::array<double,29>;
  using Ticks = std::array<unsigned,29>;
  void reset() { *this = {}; }
  double extra_ms() const { return extra_; }

  // Called on the control thread only, after the entire batch was transmitted.
  void sent(double ms, const Vector &effort) {
    if (!std::isfinite(ms)) throw std::runtime_error("Invalid stick command time");
    if (count_ && (ms<=past(0).ms || ms-past(0).ms>4.)) reset();
    Command &c=commands_[next_];
    c.ms=ms;
    for (unsigned i=0;i<axes_.size();++i) {
      double x=effort[axes_[i]];
      if (!std::isfinite(x)) throw std::runtime_error("Invalid stick command effort");
      c.u[i]=x;
    }
    next_=(next_+1)%commands_.size();
    if (count_<commands_.size()) ++count_;
  }

  // Inputs are in policy order. Each parallel pair already shares its oldest age.
  // The caller has independently checked all 29 receive times, without rounding.
  Ticks observe(double now_ms,const Vector &rx_ms,const Vector &effort) {
    if (!std::isfinite(now_ms)) throw std::runtime_error("Invalid stick clock");
    for (unsigned j=0;j<29;++j) {
      if (!std::isfinite(rx_ms[j]) || rx_ms[j]<0. || rx_ms[j]>10. ||
          !std::isfinite(effort[j])) throw std::runtime_error("Invalid stick feedback");
    }
    if (count_ && (now_ms<=past(0).ms || now_ms-past(0).ms>4.)) reset();
    if (count_>=7) update(now_ms,rx_ms,effort);
    Ticks ticks{};
    for (unsigned j=0;j<29;++j)
      ticks[j]=static_cast<unsigned>(std::lround(prediction_ms(rx_ms[j],j)*.5));
    return ticks;
  }
  double prediction_ms(double age_ms,unsigned j=0) const {
    // Only the leg buses provide evidence. Never extrapolate the arms.
    return std::min(10.,age_ms+(j<12 ? extra_ : 0.));
  }

private:
  static constexpr std::array<unsigned,8> axes_{{0,1,2,3,6,7,8,9}};
  struct Command { double ms{}; std::array<double,8> u{}; };
  struct Errors { std::array<double,9> cost{}; unsigned count{}; };
  std::array<Command,13> commands_{};
  std::array<std::array<Errors,8>,16> window_{};
  std::array<double,8> last_rx_{};
  unsigned count_{}, next_{}, row_{}, idle_{};
  double extra_{};
  const Command &past(unsigned offset) const {
    return commands_[(next_+commands_.size()-1-offset)%commands_.size()];
  }
  void update(double now,const Vector &age,const Vector &y) {
    auto &row=window_[row_]; row={}; row_=(row_+1)%window_.size();
    std::array<unsigned,8> votes{};
    unsigned right=0,left=0;
    for (unsigned i=0;i<axes_.size();++i) {
      const auto j=axes_[i];
      const double rx=now-age[j];
      // Ignore duplicate observations, clipping and startup with incomplete history.
      if (rx<=last_rx_[i]+.001 || rx-10.<past(count_-1).ms || std::abs(y[j])>=119.) continue;
      last_rx_[i]=rx;
      auto &sample=row[i];
      // The previous batch drives the next 2 ms physics/control interval.
      // Interpolate actual command times rather than counting received frames.
      unsigned k=1;
      for (unsigned d=0;d<=8;++d) {
        const double t=rx-2.-d;
        while (k+1<count_ && past(k).ms>t) ++k;
        const auto &b=past(k-1), &a=past(k);
        const double f=std::clamp((t-a.ms)/(b.ms-a.ms),0.,1.);
        const double error=y[j]-(a.u[i]+f*(b.u[i]-a.u[i]));
        sample.cost[d]=error*error;
      }
      sample.count=1;
      Errors total;
      for (const auto &r:window_) {
        total.count+=r[i].count;
        for (unsigned d=0;d<=8;++d) total.cost[d]+=r[i].cost[d];
      }
      const auto &cost=total.cost;
      const unsigned best=std::min_element(cost.begin(),cost.end())-cost.begin();
      const double other = best<3 ? cost[8] : cost[0];
      if (total.count<5 || other<.015*total.count ||
          cost[best]>.16*other || cost[best]>.25*total.count) continue;
      votes[right+left]=best<3 ? 0 : best;
      if (j<6) ++right; else ++left;
    }
    const unsigned n=right+left;
    if (right && left && n>=3) {
      std::sort(votes.begin(),votes.end());
      if (votes[n-1]-votes[0]<=2) {
        const double target=votes[(n-1)/2];
        extra_+=std::clamp(target-extra_,-.5,.5);
        idle_=0;
        return;
      }
    }
    // Hold through quiet gaps for up to half a second. On an ambiguous
    // trace fade back to measured host age, never acquire from silence.
    if (idle_<250) ++idle_;
    else extra_=std::max(0.,extra_-.0625);
  }
};
} // namespace jljwholebody_deploy
