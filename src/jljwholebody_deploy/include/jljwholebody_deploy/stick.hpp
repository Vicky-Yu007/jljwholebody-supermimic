#pragma once
#include <yaml-cpp/yaml.h>
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <vector>

namespace jljwholebody_deploy {
class Stick {
  struct Stop { int join, begin, end, restart; };
  std::vector<Stop> stops_;
  int tick_=0, quiet_=0, frame_=0, chosen_=-1, cut_=0, cursor_=0;
  bool held_=false, armed_=false;
  enum State { Standing, Walking, Braking, Stopped, Transfer } state_=Standing;
public:
  const char *phase="standing";
  explicit Stick(const YAML::Node &p) {
    int n=p["frame_count"].as<int>();
    if (p["schema_version"].as<int>()!=2 || p["fps"].as<int>()!=50 ||
        p["controller"].as<std::string>()!="stick_v1" || n<800 || n>100000)
      throw std::runtime_error("Invalid stick profile");
    int next=p["walk_frames"].as<int>();
    if(next<780 || next>n) throw std::runtime_error("Short walking clip");
    for(auto s:p["stops"]) {
      Stop a{s["join"].as<int>(),s["begin"].as<int>(),s["end"].as<int>(),s["restart"].as<int>()};
      if(a.join<400 || a.join>550 || a.begin!=next || a.end<a.begin ||
         a.end>=n || a.restart!=a.end+1 || a.restart>n-100)
        throw std::runtime_error("Invalid stop range");
      stops_.push_back(a);
      next=a.restart+100;
    }
    if(stops_.size()!=6 || next!=n) throw std::runtime_error("Incomplete stick goals");
  }
  void reset() {
    tick_=quiet_=frame_=cursor_=0;
    chosen_=-1; held_=armed_=false; state_=Standing; phase="standing";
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
    if(state_==Standing || state_==Stopped) {
      if(gravity_z > -0.9961947f || angular_speed>.25f || joint_speed>.20f) {armed_=false; quiet_=0;}
      else if(std::abs(axis)<.15f) {quiet_=std::min(25,quiet_+1);}
      else if(!armed_) quiet_=0;
      if(tick_>=249 && quiet_>=25 && std::abs(axis)<.15f) armed_=true;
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
