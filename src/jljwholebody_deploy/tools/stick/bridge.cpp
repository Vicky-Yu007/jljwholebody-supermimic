#include "jljwholebody_deploy/stick_imu_observation.hpp"
#include "jljwholebody_deploy/stick.hpp"
#include "jljwholebody_deploy/supermimic_policy.hpp"
#include <cstdio>
using namespace jljwholebody_deploy;
struct Engine {
  Stick stick;
  SuperMimicPolicy policy;
  Engine(const char *dir, const YAML::Node &p, const std::vector<std::string> &names)
  : stick(p), policy(dir,names,1) {}
};
extern "C" Engine *stick_open(const char *dir) {
  try {
    auto p=YAML::LoadFile(std::string(dir)+"/profile.yaml");
    std::vector<std::string> names;
    for(auto j:p["joints"]) names.push_back(j["name"].as<std::string>());
    return new Engine(dir,p,names);
  } catch(const std::exception &e) { std::fprintf(stderr,"%s\n",e.what()); return nullptr; }
}
extern "C" const char *stick_step_imu(Engine *e,const double *s,float axis,double *out,
                                           double feedback_ms,double yaw,const double *imu) {
  try {
    int f=e->stick.step(axis,s[63],std::hypot(s[58],s[59],s[60]), Stick::max_speed(s+29,29));
    std::vector<double> q(s,s+29);
    std::array<float,3> w{float(s[58]),float(s[59]),float(s[60])};
    std::array<float,3> g{float(s[61]),float(s[62]),float(s[63])};
    if (imu) {
      StickImuObservation filtered{w,g,yaw};
      e->stick.align_imu(filtered, {{float(imu[0]),float(imu[1]),float(imu[2])},
                      {float(imu[3]),float(imu[4]),float(imu[5])},imu[6]},feedback_ms);
      w=filtered.omega; g=filtered.gravity; yaw=filtered.yaw;
    }
    e->stick.prepare_observation(q.data(),s+29,w,g,feedback_ms,e->policy);
    const auto &y=e->policy.step(q,{s+29,s+58},w,g,f);
    std::copy(y.begin(),y.end(),out);
    e->stick.compensate_idle(out,s,e->policy);
    e->stick.compensate_heading(out,s,e->policy,yaw,f);
    if (imu) e->stick.compensate_stop(out,e->policy,feedback_ms);
    out[29]=f;
    return e->stick.phase;
  } catch(const std::exception &ex) { std::fprintf(stderr,"%s\n",ex.what()); return nullptr; }
}
extern "C" const char *stick_step_heading(Engine *e,const double *s,float axis,double *out,
                                           double feedback_ms,double yaw) {
  return stick_step_imu(e,s,axis,out,feedback_ms,yaw,nullptr);
}
// Preserve the ABI of legacy replays without orientation telemetry.
extern "C" const char *stick_step_timed(Engine *e,const double *s,float axis,double *out,double feedback_ms) {
  return stick_step_heading(e,s,axis,out,feedback_ms,0.);
}
extern "C" void stick_close(Engine *e) {delete e;}
extern "C" const char *stick_step(Engine *e,const double *s,float axis,double *out) {
  return stick_step_timed(e,s,axis,out,0.);
}
