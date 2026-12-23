#include "jljwholebody_deploy/stick_stand_stop.hpp"
#include "jljwholebody_deploy/stick_imu_observation.hpp"
#include "jljwholebody_deploy/stick.hpp"
#include "jljwholebody_deploy/stick_feedback.hpp"
#include "jljwholebody_deploy/stick_delay.hpp"
#include "jljwholebody_deploy/stick_compliance.hpp"
#include "jljwholebody_deploy/stick_takeover.hpp"
#include "jljwholebody_deploy/stick_imu_check.hpp"
#include <cassert>
#include <iostream>
#include <limits>
#include <string>
using jljwholebody_deploy::Stick;

// Deliberately reverse the index map to catch policy/hardware order mistakes.
struct Bounds {
  struct Joint {
    std::size_t hardware_index;
    double lower=-1, upper=1, direction=1, offset_rad=0;
  };
  Joint policy_joint(std::size_t i) const { return {28-i}; }
};

static void check_imu_alignment() {
  using Check = jljwholebody_deploy::StickImuCheck;
  using Result = Check::Result;
  auto run=[](double sx, double sy, double amplitude) {
    Check check;
    auto result=Result::Insufficient;
    for (int i=0;i<=1200;++i) {
      const double t=.001*i;
      const double x=amplitude*std::sin(7*t), y=amplitude*std::cos(5*t);
      const double z=-std::sqrt(1.-x*x-y*y);
      Check::Gravity g{float(x),float(y),float(z)};
      Check::Gyro w{sy*(-5.*amplitude*std::sin(5*t))/z,
                    -sx*(7.*amplitude*std::cos(7*t))/z,0.};
      result=check.sample(1000000000LL+i*1000000LL,g,w);
      if (i<1000) assert(result==Result::Insufficient);
    }
    assert(check.sample(2250000000LL,{0.f,0.f,-1.f},{0.,0.,0.})==Result::Insufficient);
    return result;
  };
  assert(run(1.,1.,.01)==Result::Consistent);
  assert(run(1.,1.,.00015)==Result::Consistent);
  assert(run(1.,1.,0.)==Result::Insufficient);
  assert(run(-1.,1.,.01)==Result::Conflict);
  assert(run(1.,-1.,.01)==Result::Conflict);
  assert(run(1.,5.,.01)==Result::Conflict);
  assert(run(0.,1.,.01)==Result::Insufficient);

  // Weak, coherent motion with a gyro offset larger than the roll signal.
  // The high-frequency tail has exactly zero integral over each 60 ms:
  // its native-sample correlation alone cannot renew old motion evidence.
  auto biased=[](double sx, double sy, int motion_end, int end, bool gap=false) {
    Check check;
    auto result=Result::Insufficient;
    for (int i=0;i<=end;++i) {
      const double t=.002*i;
      const bool quiet=i>=motion_end;
      const double k=quiet ? 6.283185307179586/.06 : 6.283185307179586;
      const double a=quiet ? 1.e-5 : 2.e-4;
      const double x=a*std::sin(k*t), y=a*std::sin(2.*k*t);
      const double z=-std::sqrt(1.-x*x-y*y);
      Check::Gravity g{float(x),float(y),float(z)};
      Check::Gyro w{sy*2.*k*a*std::cos(2.*k*t)/z-.004,
                    -sx*k*a*std::cos(k*t)/z+.004,0.};
      const auto stamp=1000000000LL+i*2000000LL+(gap && i>=end-10 ? 12000000LL : 0LL);
      result=check.sample(stamp,g,w);
    }
    return result;
  };
  assert(biased(1.,1.,1000,900)==Result::Consistent);
  assert(biased(1.,1.,1000,900,true)==Result::Insufficient);
  assert(biased(-1.,1.,1000,900)!=Result::Consistent);
  assert(biased(1.,-1.,1000,900)!=Result::Consistent);
  assert(biased(1.,5.,1000,900)!=Result::Consistent);
  assert(biased(1.,1.,0,2500)!=Result::Consistent);
  assert(biased(1.,1.,1000,4000)!=Result::Consistent);
  // Quiet roll after verified motion. The 50 Hz ripple cancels over
  // 20 ms, so only the smaller 5 Hz component remains in that window.
  auto quiet_roll=[](bool warm, int end, int sign, bool gap) {
    Check check;
    auto result=Result::Insufficient;
    const double k=2.*std::acos(-1.)*5.;
    for (int i=0;i<=end;++i) {
      const double t=.001*i;
      const double a=warm && i<1500 ? .0001 : .000007;
      const double x=.001*std::sin(k*t);
      const double y=a*std::sin(k*t)+.000001*std::sin(10*k*t);
      const double z=-std::sqrt(1.-x*x-y*y);
      const double dy=k*(a*std::cos(k*t)+.00001*std::cos(10*k*t));
      const auto ns=1000000000LL+i*1000000LL+(gap && i>=end-10 ? 15000000LL : 0LL);
      result=check.sample(ns,{float(x),float(y),float(z)},
                          {(i>=1500 ? sign : 1)*dy/z,-.001*k*std::cos(k*t)/z,0.});
    }
    return result;
  };
  assert(quiet_roll(true,3000,1,false)==Result::Consistent);
  assert(quiet_roll(false,3000,1,false)!=Result::Consistent);
  assert(quiet_roll(true,3000,-1,false)!=Result::Consistent);
  assert(quiet_roll(true,3000,0,false)!=Result::Consistent);
  assert(quiet_roll(true,3000,1,true)!=Result::Consistent);
  assert(quiet_roll(true,6500,1,false)!=Result::Consistent);
}

static void check_paired_imu() {
  using Obs = jljwholebody_deploy::StickImuObservation;
  const Obs filtered{{0.f,0.f,0.f},{0.f,0.f,-1.f},3.14};
  const Obs sample{{3.f,4.f,0.f},{0.f,.6f,-.8f},-3.14};
  auto obs=filtered;
  obs.align(sample,6.);
  assert(obs.gravity==filtered.gravity && obs.omega==filtered.omega && obs.yaw==filtered.yaw);
  obs.align(sample,10.);
  assert(std::hypot(obs.omega[0],obs.omega[1])>0. &&
         std::hypot(obs.omega[0],obs.omega[1])<.25001);
  assert(obs.gravity[1]>0.f && obs.gravity[1]<.026f);
  assert(std::abs(std::hypot(obs.gravity[1],obs.gravity[2])-1.)<1.e-6);
  assert(obs.yaw>3.14 && obs.yaw<3.144);
  auto smooth=filtered;
  smooth.align(sample,7.);
  assert(std::abs(smooth.omega[0]-.5*obs.omega[0])<1.e-6);
  for (double bad : {-1.,10.1,std::numeric_limits<double>::quiet_NaN()}) {
    try { obs.align(sample,bad); assert(false); } catch (const std::runtime_error &) {}
  }
  auto invalid=sample;
  invalid.omega[2]=std::numeric_limits<float>::infinity();
  try { obs.align(invalid,10.); assert(false); } catch (const std::runtime_error &) {}
}

static void check_takeover() {
  check_paired_imu();
  check_imu_alignment();
  using namespace jljwholebody_deploy;
  assert(stick_takeover_weight(0.,1.)==0. && stick_takeover_weight(1.,1.)==1.);
  assert(stick_takeover_weight(.25,1.)>.5);
  double last=0.;
  StickStandDamping damping;
  for (int i=0;i<=2500;++i) {
    const double t=i*.002, w=stick_takeover_weight(t,1.);
    assert(last<=w && w<=1.);
    last=w;
    const double basic=stick_stand_offset(t,-.04);
    const double damped=damping.step(t,-.04,.8,true);
    assert(damped>=basic && damped<=0. && damped-basic<=.0120001);
    if (t<=.25 || t>=4.5) assert(damped==basic);
    if (i==500) assert(damped>basic+.011);
  }
  damping.reset();
  assert(damping.step(1.,-.04,1.,false)==-.04);
  assert(damping.step(1.1,-.04,std::numeric_limits<double>::quiet_NaN(),true)==-.04);
  assert(damping.step(1.2,0.,1.,true)==0.);
  assert(damping.step(.4,-.04,0.,true)==-.04);
  assert(stick_takeover_offset(.5,1.,-.04)==-.04);
  assert(std::abs(120.*stick_support_offset(12.96,.02,120.,2.5,40.) - 2.5*.02 - 12.96)<1e-10);
  assert(std::abs(stick_support_offset(-100.,0.,120.,2.5,40.) + .14)<1e-12);
  for (double sign : {-1.,1.}) {
    auto transfer=StickAnkleTransfer::capture(sign*26.,0.,120.,2.5,40.);
    assert(std::abs(transfer.apply(sign*16.8,0.)-sign*26.)<1e-9);
    assert(transfer.apply(sign*16.8,.060)==sign*16.8);
    assert(std::abs(transfer.apply(-sign*10.,.030)-sign*8.)<1.e-9);
    auto regular=StickAnkleTransfer::capture(sign*12.,0.,120.,2.5,40.);
    auto light=StickAnkleTransfer::capture(sign*8.,0.,120.,2.5,40.);
    auto medium=StickAnkleTransfer::capture(sign*10.,0.,120.,2.5,40.);
    assert(std::abs(medium.fraction-.375)<1.e-12);
    assert(std::abs(regular.fraction-.75)<1.e-12);
    assert(std::abs(regular.apply(-sign*4.,.020)-sign*(12.*5./9.-4.*4./9.))<1.e-9);
    assert(regular.apply(-sign*4.,.060)==-sign*4.);
    auto extreme=StickAnkleTransfer::capture(sign*100.,0.,120.,2.5,40.);
    const auto roll=StickAnkleTransfer::capture_roll(sign*12.,0.,120.,1.25,40.);
    const auto quiet=StickAnkleTransfer::capture_roll(sign*5.,0.,120.,1.25,40.);
    const auto partial=StickAnkleTransfer::capture_roll(sign*7.5,0.,120.,1.25,40.);
    const auto capped=StickAnkleTransfer::capture_roll(sign*40.,0.,120.,1.25,40.);
    const auto opposite=StickAnkleTransfer::capture_roll(sign*12.,sign*20.,120.,1.25,40.);
    assert(quiet.fraction==0. && opposite.fraction==0.);
    assert(std::abs(partial.fraction-.325)<1e-12 && capped.held==sign*14.);
    assert(std::abs(roll.apply(0.,.010)-sign*7.8)<1e-10);
    assert(std::abs(roll.apply(0.,.035)-sign*3.9)<1e-10);
    assert(roll.apply(-sign*9.,.060)==-sign*9.);
    jljwholebody_deploy::StickAnklePair pair{regular,roll};
    double p=0.,r=0.;
    pair.apply(p,r,0.);
    assert(std::abs(p-sign*9.)<1e-10 && std::abs(r-sign*7.8)<1e-10);
    pair={}; pair.apply(p,r,0.);
    assert(std::abs(p-sign*9.)<1e-10 && std::abs(r-sign*7.8)<1e-10);
    for (int i=0;i<=100;++i) {
      const double t=i*.001;
      assert(light.apply(2.,t)==2.);
      // For a constant request, decay smoothly and finish exactly at PD.
      const double mixed=sign*regular.apply(-sign*4.,t);
      assert(mixed>=-4. && mixed<=8.);
      if (i) assert(mixed<=sign*regular.apply(-sign*4.,(i-1)*.001)+1e-12);
      const double out=extreme.apply(sign*16.8,t);
      assert(sign*out>=16.8 && sign*out<=30.);
      if (i) assert(sign*out<=sign*extreme.apply(sign*16.8,(i-1)*.001));
      for (const double pd : {-40.,-20.,0.,20.,40.}) {
        assert(quiet.apply(pd,t)==pd);
        const double blended=capped.apply(pd,t);
        assert(std::abs(blended-pd)<=.65*std::abs(sign*14.-pd)+1.e-10);
        if (i) assert(std::abs(blended-pd)<=
                      std::abs(capped.apply(pd,(i-1)*.001)-pd)+1.e-10);
        const double a=transfer.apply(pd,t);
        assert(a>=std::min(pd,sign*26.)-1.e-10 && a<=std::max(pd,sign*26.)+1.e-10);
      }
    }
  }
  assert(stick_support_weight(0.)==1. && stick_support_weight(.16)==0.);
  for (unsigned i=1; i<=500; ++i)
    assert(stick_support_weight(i*.002)<=stick_support_weight((i-1)*.002));
  bool bad=false;
  try { (void)stick_support_offset(NAN,0.,120.,2.5,40.); }
  catch (const std::runtime_error &) { bad=true; }
  assert(bad);
  bad=false;
  try { (void)StickAnkleTransfer::capture_roll(NAN,0.,120.,1.25,40.); }
  catch (const std::runtime_error &) { bad=true; }
  assert(bad);
}

static void check_heading() {
  using jljwholebody_deploy::StickHeading;
  struct Map : Bounds {
    Joint policy_joint(std::size_t i) const { return {28-i, -1, 1, i==2 ? -1. : 1.}; }
  } map;
  constexpr double pi=3.141592653589793;
  StickHeading a, b;
  std::array<double,29> q{}, v{}, other{};
  auto update=[&](double angle, const char *phase, int frame) {
    v.fill(0.); other.fill(0.);
    a.update(v.data(),q.data(),map,std::remainder(pi-.01+angle,2*pi),phase,frame,0.,true);
    b.update(other.data(),q.data(),map,angle,phase,frame,0.,true);
    for (unsigned j=0;j<v.size();++j) assert(std::abs(v[j]-other[j])<1e-12);
  };
  update(0.,"standing",0);
  update(.2,"ready",0);
  assert(v==q);
  double last=0., peak=0.;
  for (int t=0;t<750;++t) {
    update(.2,"walk",195+t%492);
    for (int j=0;j<29;++j) if(j!=26 && j!=20) assert(v[j]==0.);
    assert(v[26]==v[20] && std::abs(v[26])<=.04 && std::abs(v[26]-last)<=.008001);
    if (t<30) assert(v[26]==0.);
    peak=std::max(peak,std::abs(v[26]));
    last=v[26];
  }
  assert(peak>.02);
  for (int t=0;t<100;++t) update(.3,"braking",0);
  assert(v==q);
  q.fill(.5);
  for (int t=0;t<100;++t) {
    update(.3,"restart_transfer",900+t);
    if (t==0) q.fill(-.5);  // the anchor is captured once
    for(int j=0;j<29;++j) {
      assert(v[j]>=0. && v[j]<=.15);
      if (j<17 || t==99) assert(v[j]==0.);
    }
    if (t==20) assert(v[28]>0.);
  }
  const auto restart = [&](bool anchor, double lag) {
    StickHeading controller;
    q.fill(.1);
    for (int t=0; t<20; ++t) {
      v.fill(0.);
      controller.update(v.data(),q.data(),map,0.,"restart_transfer",900+t,lag,anchor);
    }
    return v[28];
  };
  assert(restart(false,0.)==0.);
  assert(std::abs(restart(true,0.)-.034)<1e-9);
  assert(std::abs(restart(true,1.)-.034)<1e-9);
  bool caught=false;
  try { update(std::numeric_limits<double>::infinity(),"walk",350); }
  catch(const std::runtime_error &) { caught=true; }
  assert(caught);
}

static void check_attitude(const YAML::Node &p) {
  constexpr double deg=0.017453292519943295;
  Stick s(p);
  Bounds bounds;
  std::array<double,29> q{},v{};
  auto observe=[&](double degrees, float axis=0, float speed=0) {
    const double a=degrees*deg;
    std::array<float,3> g{float(std::sin(a)),0,float(-std::cos(a))};
    // As in deployment, the arming guard sees the raw measurement.
    s.step(axis,g[2],speed,0);
    s.prepare_observation(q.data(),v.data(),{0,0,0},g,0,bounds);
    assert(std::abs(std::hypot(g[0],g[2])-1)<1e-6);
    return std::atan2(g[0],-g[2])/deg;
  };
  for (const double bias : {-2.4,-2.,2.,2.4}) {
    s.reset();
    assert(s.pitch_bias_rad()==0);
    for (int i=0;i<249;++i) assert(std::abs(observe(bias)-bias)<1e-5);
    const double first=observe(bias);
    assert(std::abs(first-bias)<.05);
    for (int i=0;i<150;++i) observe(bias);
    assert(std::abs(s.pitch_bias_rad())<=2*deg+1e-9);
    assert(std::abs(observe(bias))<.6);
    // The corrected estimate could fall inside 5 degrees. Raw tilt must veto.
    observe(std::copysign(5.5,bias),1);
    assert(std::string(s.gate)=="tilt" && std::string(s.phase)=="standing");
    for (int i=0;i<24;++i) observe(bias);
    observe(bias,1);
    assert(std::string(s.gate)=="neutral_required");
    for (int i=0;i<25;++i) observe(bias);
    observe(bias,1);
    assert(std::string(s.phase)=="walk");
  }
  // Out-of-band, noisy, moving or inconsistent feet must not calibrate.
  for (int test=0;test<5;++test) {
    s.reset();
    q[bounds.policy_joint(4).hardware_index]=test==4 ? 3*deg : 0;
    for (int i=0;i<450;++i) {
      const double bias=test==0 ? 3. : test==1 ? .1 : test==2 ? (i%2 ? 1. : 2.) : 1.;
      observe(bias,0,test==3 ? .3f : 0.f);
      assert(s.pitch_bias_rad()==0);
    }
  }
}

// The estimator affects the PD copy only. Exercise both members of each
// parallel pair and distinguish the oldest admissible sample from a timeout.
static void check_delayed_pairs() {
  using Observer = jljwholebody_deploy::StickFeedback;
  Observer observer;
  Observer::Vector q{}, v{};
  v.fill(1.);
  observer.correct(q.data(),v.data(),4,1.25);
  for (unsigned i : {4U,5U,10U,11U,13U,14U})
    assert(std::abs(q[i]-.002)<1.e-12);

  q.fill(0.); v.fill(1.);
  Observer::Ticks age{};
  for (unsigned i : {4U,5U,10U,11U,13U,14U,17U}) age[i]=5;
  observer.correct(q.data(),v.data(),age,1.25);
  for (unsigned i : {4U,5U,10U,11U})
    assert(std::abs(q[i]-.0015)<1.e-12);
  for (unsigned i : {13U,14U}) {
    assert(std::abs(q[i]-.0015)<1.e-12);
    assert(std::abs(v[i]-.65)<1.e-12);
  }
  assert(q[12]==0. && q[16]==0. && q[17]==.0005);
  Observer::Vector effort{};
  effort[4]=3.; effort[10]=-2.;
  observer.record(effort.data());
  q.fill(0.); v.fill(0.);
  observer.correct(q.data(),v.data(),age,1.25);
  for (unsigned i : {4U,10U}) {
    double predicted=0.;
    for (unsigned j : {4U,10U})
      predicted+=((double(i==j)-jljwholebody_deploy::stick_decay[i][j])/.8)*effort[j];
    assert(std::abs(v[i]-.60*predicted)<1.e-12);
  }
  observer.reset();
  q.fill(0.); v.fill(0.);
  observer.correct(q.data(),v.data(),age,1.25);
  for (const double x:v) assert(x==0.);
  age[17]=6;
  bool rejected=false;
  try {observer.correct(q.data(),v.data(),age,1.25);}
  catch (const std::runtime_error &) {rejected=true;}
  assert(rejected);
}

static void check_effort() {
  using jljwholebody_deploy::stick_waist_yaw_effort;
  double prev=0.;
  for (int i=0; i<1000; ++i) {
    const double raw=i*.1;
    const double out=stick_waist_yaw_effort(raw,40.);
    assert(out>=prev && out<=38. && out==-stick_waist_yaw_effort(-raw,40.));
    assert(raw<=30. ? out==raw : out<raw);
    prev=out;
  }
  using jljwholebody_deploy::stick_knee_effort;
  using jljwholebody_deploy::stick_waist_effort;
  double last=0;
  for (int i=0;i<=200;++i) {
    const double t=stick_knee_effort(i);
    assert(t>=last && t<=112 && t==-stick_knee_effort(-i));
    assert(i<=90 ? t==i : t<i);
    last=t;
  }
  double pitch=12,roll=-16;
  stick_waist_effort(pitch,roll);
  assert(pitch==12 && roll==-16);
  pitch=30; roll=-40;
  stick_waist_effort(pitch,roll);
  const double norm=std::hypot(pitch,roll);
  assert(norm>24 && norm<=31 && pitch>0 && std::abs(4*pitch+3*roll)<1e-10);
  for (const auto bad : {std::numeric_limits<double>::quiet_NaN(),
                          std::numeric_limits<double>::infinity()}) {
    bool knee=false,waist=false;
    try {stick_knee_effort(bad);} catch (const std::runtime_error &) {knee=true;}
    pitch=bad;
    try {stick_waist_effort(pitch,roll);} catch (const std::runtime_error &) {waist=true;}
    assert(knee && waist);
  }
}

static void check_delay() {
  using Delay=jljwholebody_deploy::StickDelay;
  Delay d;
  Delay::Vector age{}, measured{}, sent{};
  const auto signal=[](double n,unsigned j) {
    return 3.*std::sin(.41*n+.24*j)+std::cos(.9*n+.07*j);
  };
  // Different measurement noise on independent axes. One leg alone cannot
  // advance both legs. Arms, stale or otherwise, never become timing inputs.
  for (int side : {0,1,2}) {
    d.reset();
    for (int n=0;n<140;++n) {
      for (unsigned j=0;j<29;++j) {
        sent[j]=signal(n,j);
        measured[j]=(side==0 || (side==1 && j>=6)) ? 0. :
          signal(n-5,j)+.04*std::cos(j+.8*n);
      }
      const auto ticks=d.observe(1000.+2.*n,age,measured);
      assert(ticks[17]==0 && ticks[14]==0);
      if (side<2) assert(d.extra_ms()==0.);
      d.sent(1000.+2.*n,sent);
    }
  }
  assert(d.extra_ms()>=7. && d.extra_ms()<=8.);
  age[17]=10.001;
  bool rejected=false;
  try { d.observe(1280.,age,measured); } catch(const std::runtime_error &) {rejected=true;}
  assert(rejected);
  age[17]=10.;
  assert(d.observe(1280.,age,measured)[17]==5);
  d.reset();
  assert(d.extra_ms()==0.);
}

static void check_stand_stop() {
  using Stop=jljwholebody_deploy::StickStandStop;
  using Action=Stop::Action;
  Stop stop;
  Stop::Batch x{};
  auto fresh=[&]() {
    for (size_t i=0;i<x.size();++i)
      x[i]={1.,0.,0.,0.,400.,2.,-1.,1.,40.,i<15};
  };
  auto trip=[&]() {
    fresh();
    x[19].age_ms=10.44;
    assert(stop.trip(100.,x,true)==Action::Inhibit);
  };
  trip();
  // The missing arm alone replied. All other packets predate the trip.
  for (auto &m:x) m.age_ms+=2.;
  x[19].age_ms=.25;
  assert(stop.step(102.,x,true)==Action::Passive);
  fresh();
  assert(stop.step(104.,x,true)==Action::Passive);
  trip(); assert(stop.step(102.,x,true)==Action::Passive);  // persistent loss
  trip(); fresh(); assert(stop.step(105.,x,true)==Action::Passive);
  trip(); fresh(); assert(stop.step(102.,x,false)==Action::Passive);
  trip(); fresh(); x[6].effort=28.;
  assert(stop.step(102.,x,true)==Action::Passive);
  trip(); fresh(); x[6].q=.99; x[6].effort=12.;
  assert(stop.step(102.,x,true)==Action::Passive);
  trip(); fresh(); x[6].effort=-12.;
  assert(stop.step(102.,x,true)==Action::Hold);
  assert(std::abs(stop.position(6)+.03)<1.e-9);
  x[6].q=.01;
  assert(stop.step(104.,x,true)==Action::Hold);
  assert(std::abs(stop.position(6)+.03)<1.e-9);
  x[6].age_ms=10.01;
  assert(stop.step(106.,x,true)==Action::Passive);
  for (size_t i=0;i<29;++i) {
    fresh(); x[i].age_ms=11.;
    assert(stop.trip(100.,x,false)==Action::Passive);
    if (i<15) assert(stop.trip(100.,x,true)==Action::Passive);
    x[(i+1)%29].age_ms=11.;
    assert(stop.trip(100.,x,true)==Action::Passive);
    fresh(); x[i].age_ms=13.;
    assert(stop.trip(100.,x,true)==Action::Passive);
  }
}

int main(int argc,char **argv) {
  check_stand_stop();
  check_delay();
  assert(argc==2);
  auto p=YAML::LoadFile(argv[1]);
  check_takeover();
  check_heading();
  check_attitude(p);
  {
    using Obs = jljwholebody_deploy::StickImuObservation;
    Stick handoff(p);
    // With no raw/filtered difference the only change is the bounded
    // pitch lead. The tilt gate and the original sample stay untouched.
    auto pitch = [&](double age, float rate, double deg=4.5) {
      const double initial=deg*.017453292519943295;
      const Obs raw{{0.f,rate,0.f},{float(std::sin(initial)),0.f,-float(std::cos(initial))},0.};
      auto obs=raw;
      handoff.align_imu(obs,raw,age);
      assert(obs.omega==raw.omega && obs.yaw==raw.yaw);
      assert(std::abs(std::hypot(obs.gravity[0],obs.gravity[2])-1.)<1.e-6);
      return std::atan2(obs.gravity[0],-obs.gravity[2])-initial;
    };
    handoff.step(0,-1,0,0);
    assert(std::abs(pitch(6.,1.f))<1.e-6 && std::abs(pitch(10.,1.f))<1.e-6);
    assert(std::abs(pitch(8.,.2f)-.006)<1.e-6);
    assert(std::abs(pitch(7.,1.f)-.0075)<1.e-6);
    assert(std::abs(pitch(9.,-1.f)+.0075)<1.e-6);
    assert(std::abs(pitch(8.,2.f)-.015)<1.e-6);
    for(int i=1;i<85;++i) handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,1.f)-.0075)<1.e-6);
    for(int i=85;i<100;++i) handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,1.f))<1.e-6);
    handoff.reset();
    handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,1.f,2.5))<1.e-6);
    handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,1.f,4.5))<1.e-6);
    handoff.reset();
    handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,1.f,-3.5)-.0075)<1.e-6);
    handoff.reset();
    handoff.step(0,-1,0,0);
    assert(std::abs(pitch(8.,-1.f)+.015)<1.e-6);
  }
  {
    using Obs = jljwholebody_deploy::StickImuObservation;
    const Obs raw{{.1f,0.f,0.f},{0.f,0.f,-1.f},0.};
    const Obs low{{0.f,0.f,0.f},{0.f,0.f,-1.f},0.};
    Stick test(p);
    for (int i=1;i<=260;++i) {
      test.step(0,-1,0,0);
      Obs obs=low;
      test.align_imu(obs,raw,10.);
      if (i<=100) assert(obs.omega==raw.omega);
      if (i>=151) assert(obs.omega==low.omega);
    }
    test.step(1,-1,0,0);
    Obs obs=low;
    test.align_imu(obs,raw,10.);
    assert(std::abs(obs.omega[0]-.01f)<1.e-6);
    Bounds b;
    std::array<double,29> out{};
    test.phase="stopped";
    test.compensate_stop(out.data(),b,10.);
    test.phase="ready_stopped";
    out[15]=.02;
    test.compensate_stop(out.data(),b,10.);
    assert(std::abs(out[15]-.024)<1.e-9);
    out[15]=.4;
    test.compensate_stop(out.data(),b,10.);
    assert(std::abs(out[15]-.412)<1.e-9);
    test.phase="restart_transfer";
    test.compensate_stop(out.data(),b,10.);
    test.phase="stopped";
    out[15]=.2;
    test.compensate_stop(out.data(),b,10.);
    assert(out[15]==.2);
    out[15]=.1;
    test.compensate_stop(out.data(),b,8.);
    assert(out[15]==.1);
    test.reset();
    obs=low;
    test.align_imu(obs,raw,10.);
    assert(obs.omega==raw.omega);
  }
  check_effort();
  check_delayed_pairs();
  std::cout<<"PASS stationary bias, raw tilt veto, reset and effort shaping\n";
  Stick s(p);
  auto tick=[&](float axis){return s.step(axis,-1,0,0);};
  Bounds bounds;
  std::array<double,29> y{},pose{};
  pose[26]=.99;
  for(int i=0;i<276;++i) {
    tick(0);
    y.fill(.1);
    s.compensate_idle(y.data(),pose.data(),bounds);
    if(i<=250) assert(y[27]==.1);
  }
  assert(std::abs(y[27]-.005)<1e-10 && y[0]==.1);
  assert(std::abs(y[26]-.22)<1e-10);
  for (int i=1;i<=30;++i) {
    assert(tick(1)==194+i);
    y.fill(.1);
    s.compensate_idle(y.data(),pose.data(),bounds);
    assert(y[27]>.005 && y[27]<=.1);
  }
  assert(y[27]==.1);
  // The final pose of the stop clip must remain free to balance during a long pause.
  for(int i=0;i<300;++i) tick(1);
  pose[27]=-.02;
  for(int i=0;i<600;++i) {
    tick(0);
    y.fill(.1);
    s.compensate_idle(y.data(),pose.data(),bounds);
  }
  assert(std::string(s.phase)=="ready_stopped" && y[27]==.1);
  for(int i=0;i<30;++i) {
    tick(1);
    assert(std::string(s.phase)=="restart_transfer");
    y.fill(.1);
    s.compensate_idle(y.data(),pose.data(),bounds);
    assert(y[27]==.1);
  }
  assert(y[27]==.1);
  s.reset();
  tick(0);
  y.fill(.3);
  s.compensate_idle(y.data(),pose.data(),bounds);
  assert(y[27]==.3);
  s.reset();
  jljwholebody_deploy::StickFeedback feedback;
  std::array<double,29> q{},v{};
  v.fill(1.);
  feedback.correct(q.data(),v.data(),5,1.25);
  assert(v[12]==1. && v[15]==1. && v[13]==.65 && v[14]==.65);
  bool stale=false;
  try {feedback.correct(q.data(),v.data(),6,1.25);}
  catch(const std::runtime_error &) {stale=true;}
  assert(stale);
  // Same history: each component must equal the uniform-age reference for
  // that joint, and no other component can move from shoulder age alone.
  using Feedback = jljwholebody_deploy::StickFeedback;
  Feedback::Ticks ages{};
  Feedback::Vector effort{};
  for (unsigned j=0; j<29; ++j) effort[j]=.25*j-3.;
  for (int i=0;i<8;++i) feedback.record(effort.data());
  for (unsigned k=0;k<6;++k) {
    Feedback ref=feedback, mixed=feedback;
    Feedback::Vector qr{},vr{},qm{},vm{};
    vr.fill(1.); vm=vr;
    ages.fill(0);
    ages[17]=k;
    ref.correct(qr.data(),vr.data(),k,1.25);
    mixed.correct(qm.data(),vm.data(),ages,1.25);
    for (unsigned j=0;j<29;++j) {
      assert(qm[j]==(j==17 ? qr[j] : 0.));
      assert(vm[j]==(j==17 ? vr[j] : 1.));
    }
  }
  ages[17]=6;
  stale=false;
  try {feedback.correct(q.data(),v.data(),ages,1.25);}
  catch(const std::runtime_error &) {stale=true;}
  assert(stale);
  for(int i=0;i<500;++i) assert(tick(1)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-.98,0,0)==0);
  assert(std::string(s.gate)=="tilt");
  assert(tick(1)==0);
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-1,.3,0)==0);
  assert(std::string(s.gate)=="gyro");
  for(int i=0;i<25;++i) tick(0);
  assert(s.step(1,-1,0,.21)==0);
  assert(std::string(s.gate)=="joint_speed");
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
