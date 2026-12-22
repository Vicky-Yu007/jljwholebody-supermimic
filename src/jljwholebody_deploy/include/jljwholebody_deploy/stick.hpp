#pragma once
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <array>
#include <string_view>
#include <cmath>
#include <stdexcept>
#include <vector>
#include "stick_attitude.hpp"
#include "stick_heading.hpp"
#include "stick_imu_observation.hpp"

namespace jljwholebody_deploy {
class Stick {
  struct Stop { int join, begin, end, restart; bool single_support; };
  std::vector<Stop> stops_;
  int tick_=0, quiet_=0, frame_=0, chosen_=-1, cut_=0, cursor_=0;
  bool held_=false, armed_=false;
  enum State { Standing, Walking, Braking, Stopped, Transfer } state_=Standing;
  std::array<double,8> anchor_{}, correction_{};
  unsigned fade_=30;
  unsigned idle_ticks_=0;
  StickAttitude attitude_;
  StickHeading heading_;
  bool started_=false;
  double lead_=0.;
  double stop_roll_=0.;
  bool stop_roll_valid_=false;
  double gyro_mix_=1.;
  double initial_pitch_mix_=0.;
public:
  const char *gate="settling";
  const char *phase="standing";
  explicit Stick(const YAML::Node &p) {
    int n=p["frame_count"].as<int>();
    if (p["schema_version"].as<int>()!=2 || p["fps"].as<int>()!=50 ||
        p["controller"].as<std::string>()!="stick_v1" || n<800 || n>100000)
      throw std::runtime_error("Invalid stick profile");
    int next=p["walk_frames"].as<int>();
    if(next<780 || next>n) throw std::runtime_error("Short walking clip");
    for(auto s:p["stops"]) {
      const auto name = s["name"].as<std::string>();
      Stop a{s["join"].as<int>(),s["begin"].as<int>(),s["end"].as<int>(),s["restart"].as<int>(),
             name == "stop_left_support" || name == "stop_right_support"};
      if(a.join<400 || a.join>550 || a.begin!=next || a.end<a.begin ||
         a.end>=n || a.restart!=a.end+1 || a.restart>n-100)
        throw std::runtime_error("Invalid stop range");
      stops_.push_back(a);
      next=a.restart+100;
    }
    if(stops_.size()!=6 || next!=n) throw std::runtime_error("Incomplete stick goals");
  }
  void reset() {
    stop_roll_=0.; stop_roll_valid_=false; gyro_mix_=1.; initial_pitch_mix_=0.;
    tick_=quiet_=frame_=cursor_=0; idle_ticks_=0; fade_=30; gate="settling";
    attitude_={}; heading_={}; started_=false; lead_=0.;
    chosen_=-1; held_=armed_=false; state_=Standing; phase="standing";
  }
  // Pass copies into ONNX only. Raw gravity and velocities have already
  // gone through step(), and the motor PD loop gets its own feedback.
  template<class Policy>
  void prepare_observation(double *q, const double *v, const std::array<float,3> &omega,
      std::array<float,3> &g, double feedback_ms, const Policy &policy) {
    const bool steady=!started_ && state_==Standing && tick_>=200 && quiet_>0;
    attitude_.update(steady, armed_, state_==Braking || state_==Stopped, q, g, policy);
    if (state_==Walking) started_=true;
    if (!started_) return;
    const double lag=std::clamp((feedback_ms-6.)/4.,0.,1.);
    lead_+=std::clamp(lag-lead_,-.1,.1);
    if (!lead_) return;
    for (int i=0;i<12;++i) {
      const auto &joint=policy.policy_joint(i);
      const auto j=joint.hardware_index;
      q[j]=std::clamp(q[j]+std::clamp(.015*lead_*v[j],-.10,.10),joint.lower,joint.upper);
    }
    const auto raw=g;
    for (int i=0; i<3; ++i) {
      const int j=(i+1)%3, k=(i+2)%3;
      g[i]-=.04*lead_*(omega[j]*raw[k]-omega[k]*raw[j]);
    }
    const double norm=std::hypot(g[0],g[1],g[2]);
    if (!std::isfinite(norm) || norm<.5) throw std::runtime_error("Invalid gravity");
    for (auto &x:g) x/=norm;
  }
  double pitch_bias_rad() const { return attitude_.applied(); }
  // Anchor lateral hips to the settled measured stance. For hip pitch and
  // knees keep part of the settled PD target (including load support).
  // Leave ankles free. Fade out before the first swing without changing
  // the arming measurements or the ONNX action history.
  template<class Policy>
  void compensate_idle(double *target, const double *position, const Policy &policy) {
    constexpr std::array<unsigned,8> legs{1,2,7,8,0,3,6,9};
    const std::string_view status(phase);
    // Stop clips end in different load-bearing poses. Holding the initial
    // standing reference there can re-excite sway during a long pause.
    const bool idle=status=="standing" || status=="ready";
    if (!idle) idle_ticks_=0;
    const bool capture=idle && idle_ticks_==250 && armed_;
    if (idle && (idle_ticks_!=250 || capture))
      idle_ticks_=std::min(idle_ticks_+1,301U);
    const bool hold=idle_ticks_>250;
    if (!hold && fade_>=30) return;

    if (hold) fade_=0;
    else ++fade_;
    const double u=fade_/30.;
    for (std::size_t i=0;i<legs.size();++i) {
      const auto &joint=policy.policy_joint(legs[i]);
      const auto j=joint.hardware_index;
      if (!std::isfinite(target[j]) || !std::isfinite(position[j]))
        throw std::runtime_error("Invalid idle posture");
      const bool lateral=i<4;
      if (capture) anchor_[i]=lateral ? position[j] : target[j];
      if (hold) {
        const double mix=lateral ? .95*std::min(1.,(idle_ticks_-251)/25.) :
                                   .65*(idle_ticks_-251)/50.;
        const double bound=lateral ? .12 : .08;
        correction_[i]=std::clamp(mix*(anchor_[i]-target[j]),-bound,bound);
      }
      target[j]=std::clamp(target[j]+(1-u*u*(3-2*u))*correction_[i],joint.lower,joint.upper);
    }
  }
  template<class Policy>
  void compensate_heading(double *target, const double *position, const Policy &policy,
                          double yaw, int frame) {
    // Do not pin the legs to the asymmetric stance of a single-support stop.
    const bool anchor = chosen_ >= 0 && !stops_[chosen_].single_support;
    heading_.update(target, position, policy, yaw, phase, frame, lead_, anchor);
  }
  // The 20 Hz gyro is less noisy during the pre-walk hold. Fade out
  // the extra gyro term over 1 s after the initial 2 s, then fade it
  // back over 10 policy ticks on the first accepted start.
  void align_imu(StickImuObservation &obs, const StickImuObservation &sample, double age_ms) {
    // Latch the entry angle only. A later sway must not turn this on
    // in a level start. Keep the original hold up to 3 degrees and
    // blend continuously to the full lead at 4 degrees.
    if (tick_==1) {
      constexpr double degree = 0.017453292519943295;
      const double entry = std::atan2(std::abs(double(obs.gravity[0])), -double(obs.gravity[2]));
      initial_pitch_mix_ = std::clamp(entry/degree - 3., 0., 1.);
    }
    const auto filtered=obs.omega;
    obs.align(sample,age_ms,started_ || state_==Walking);
    // During the initial hold, bridge the reduced gyro correction with
    // bounded pitch prediction. Taper it out as full gyro recovery takes
    // over. Use the filtered rate to avoid amplifying measurement noise.
    if (initial_pitch_mix_>0. && !started_ && state_==Standing && tick_<100 &&
        age_ms>6. && age_ms<10.) {
      const double lag_mix = 1. - std::abs(age_ms-8.)/2.;
      const double fade = std::min(1., (100-tick_)/30.);
      const double pitch = std::clamp(.030*filtered[1],-.015,.015)*lag_mix*fade*initial_pitch_mix_;
      const double x = obs.gravity[0], z = obs.gravity[2];
      const double c = std::cos(pitch), s = std::sin(pitch);
      obs.gravity[0] = float(c*x - s*z);
      obs.gravity[2] = float(s*x + c*z);
    }
    if (started_ || state_==Walking) gyro_mix_=std::min(1.,gyro_mix_+.1);
    else if (tick_>100) gyro_mix_=std::max(0.,gyro_mix_-.02);
    if (gyro_mix_<1.) {
      for (int i=0; i<3; ++i)
        obs.omega[i]=float(filtered[i]+gyro_mix_*(obs.omega[i]-filtered[i]));
    }
  }
  // Only for the paired 20 Hz IMU path. Compensate a small part of
  // the extra delay above 8 ms, after braking has completed. Never
  // modify measured velocities, the ready gate or the ONNX history.
  template<class Policy>
  void compensate_stop(double *target, const Policy &policy, double age_ms) {
    const std::string_view status(phase);
    if (status!="stopped" && status!="ready_stopped") {
      stop_roll_valid_=false;
      return;
    }
    const auto &joint=policy.policy_joint(13);  // waist roll in policy order
    auto &roll=target[joint.hardware_index];
    if (!std::isfinite(roll) || !std::isfinite(age_ms) || age_ms<0. || age_ms>10.)
      throw std::runtime_error("Invalid stop target or feedback age");
    if (stop_roll_valid_ && age_ms>8.) {
      const double lead=(age_ms-8.)/10.;
      const double change=std::clamp(lead*(roll-stop_roll_),-.012,.012);
      roll=std::clamp(roll+change,joint.lower,joint.upper);
    }
    stop_roll_valid_=true;
    stop_roll_=roll;
  }
  static float max_speed(const double *velocity, std::size_t count) {
    if (count != 29) throw std::runtime_error("Expected 29 joint speeds");
    double peak = 0;
    for (std::size_t i=0;i<count;++i) {
      if (!std::isfinite(velocity[i])) throw std::runtime_error("Invalid joint speed");
      peak = std::max(peak, std::abs(velocity[i]));
    }
    return static_cast<float>(peak);
  }
  int step(float axis, float gravity_z, float angular_speed, float joint_speed) {
    if(!std::isfinite(axis) || !std::isfinite(gravity_z) || !std::isfinite(angular_speed) || !std::isfinite(joint_speed))
      throw std::runtime_error("Invalid stick or IMU input");
    // Require a stable neutral interval and a new forward edge after takeover.
    gate="none";
    if(state_==Standing || state_==Stopped) {
      const bool tilted=gravity_z > -0.9961947f;
      if(tilted || angular_speed>.25f || joint_speed>.20f) {
        gate=tilted ? "tilt" : angular_speed>.25f ? "gyro" : "joint_speed";
        armed_=false; quiet_=0;
      }
      else if(std::abs(axis)<.15f) {quiet_=std::min(25,quiet_+1);}
      else if(!armed_) quiet_=0;
      if(tick_>=249 && quiet_>=25 && std::abs(axis)<.15f) armed_=true;
      if (!armed_ && std::string_view(gate)=="none")
        gate=std::abs(axis)<.15f ? "settling" : "neutral_required";
    }
    ++tick_;
    held_ = armed_ && axis >= (held_ ? .15f : .35f);
    if(state_==Standing) {
      phase=armed_?"ready":"standing";
      if(!held_) return 0;
      state_=Walking; frame_=195;
    }
    if(state_==Stopped) {
      phase=armed_?"ready_stopped":"stopped";
      if(!held_) return stops_[chosen_].end;
      state_=Transfer; cursor_=0;
    }
    if(state_==Transfer) {
      phase="restart_transfer";
      if(cursor_<100) return stops_[chosen_].restart+cursor_++;
      chosen_=-1;
      if(!held_) {state_=Standing; armed_=false; quiet_=0; phase="standing"; return 0;}
      state_=Walking; frame_=195;
    }
    if(state_==Walking) {
      // The first 0.8 s is the preparatory part of this specific walk clip.
      if (!held_ && frame_ <= 235) {
        state_=Standing; frame_=quiet_=0; chosen_=-1; armed_=false;
        phase="cancel_start";
        return 0;
      }
      if(held_) {chosen_=-1; if(frame_>=727) frame_-=246;}
      else if(chosen_<0) {
        int best=1000;
        for(int i=0;i<static_cast<int>(stops_.size());++i) {
          int wait=stops_[i].join-frame_;
          if(wait<0) wait=(wait%123+123)%123;
          if(wait<best) {best=wait; chosen_=i; cut_=frame_+wait;}
        }
      }
      if(chosen_<0 || frame_<cut_) {
        phase=chosen_<0?"walk":"stop_queued"; return frame_++;
      }
      state_=Braking; cursor_=stops_[chosen_].begin;
    }
    phase="braking";
    if(cursor_==stops_[chosen_].end) {
      state_=Stopped; held_=armed_=false; quiet_=0;
    }
    return cursor_++;
  }
};
}
