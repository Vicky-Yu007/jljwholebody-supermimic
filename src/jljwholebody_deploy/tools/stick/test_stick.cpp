#include "jljwholebody_deploy/stick.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <string>
using jljwholebody_deploy::Stick;
int main(int argc,char **argv) {
  assert(argc==2);
  auto p=YAML::LoadFile(argv[1]);
  Stick s(p);
  auto tick=[&](float axis){return s.step(axis,-1,0,0);};
  for(int i=0;i<500;++i) assert(tick(1)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-.98,0,0)==0);
  assert(tick(1)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-1,.3,0)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-1,0,.21)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(tick(.34)==0 && tick(.36)==195 && tick(.2)==196);
  bool caught=false;
  try {tick(std::numeric_limits<float>::quiet_NaN());}
  catch(const std::runtime_error &) {caught=true;}
  assert(caught);
  int longest=0, steady=0;
  for(int n=1;n<=1100;++n) {
    s.reset();
    for(int i=0;i<250;++i) assert(tick(0)==0);
    for(int i=0;i<n;++i) {int f=tick(1); assert(f>=195 && f<727);}
    if(n<=40) {
      assert(tick(0)==0 && std::string(s.phase)=="cancel_start");
      assert(tick(1)==0);
      continue;
    }
    int k=0;
    while(true) {
      int f=tick(0);
      assert(f>=0 && f<p["frame_count"].as<int>());
      if(std::string(s.phase)=="braking") break;
      assert(++k<250);
    }
    longest=std::max(longest,k);
    if(n>=228) steady=std::max(steady,k);
    for(int i=0;i<200;++i) assert(tick(1)>=1157);
    assert(std::string(s.phase)=="stopped");
    for(int i=0;i<25;++i) tick(0);
    for(int i=0;i<100;++i) {tick(1); assert(std::string(s.phase)=="restart_transfer");}
    assert(tick(1)==195);
  }
  std::cout<<"PASS 1100 releases. Max wait for braking: "<<longest*.02
    <<" s; after frame 423: "<<steady*.02<<" s\n";
}
