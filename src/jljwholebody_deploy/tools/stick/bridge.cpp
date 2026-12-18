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
extern "C" const char *stick_step(Engine *e,const double *s,float axis,double *out) {
  try {
    int f=e->stick.step(axis,s[63],std::hypot(s[58],s[59],s[60]), Stick::max_speed(s+29,29));
    const auto &y=e->policy.step({s,s+29},{s+29,s+58},
      {float(s[58]),float(s[59]),float(s[60])},{float(s[61]),float(s[62]),float(s[63])},f);
    std::copy(y.begin(),y.end(),out);
    out[29]=f;
    return e->stick.phase;
  } catch(const std::exception &ex) { std::fprintf(stderr,"%s\n",ex.what()); return nullptr; }
}
extern "C" void stick_close(Engine *e) {delete e;}
