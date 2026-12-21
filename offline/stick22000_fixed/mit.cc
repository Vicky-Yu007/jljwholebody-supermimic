#include <array>
#include "jljwholebody_deploy/stick_feedback.hpp"
#include "jljwholebody_deploy/stick_takeover.hpp"
#include "jljwholebody_deploy/stick_compliance.hpp"
#include "jljwholebody_hardware/parallel_kinematics.hpp"
#include <algorithm>
#include <cstdio>
#include <cmath>
using namespace jljwholebody_hardware;
#include "jljwholebody_hardware/dm_motor_protocol.hpp"
ParallelKinematics k[3];
double quant(double value,float lim){
 using namespace jljwholebody_hardware::dm_motor::protocol;
 return uint_to_float(float_to_uint(value,-lim,lim,12),-lim,lim,12);
}
std::string err;
extern "C" int setup(){
 const char* paths[]={"config/parallel/right_ankle.yaml","config/parallel/left_ankle.yaml","config/waist/waist.yaml"};
 for(int i=0;i<3;i++)if(!k[i].load_from_yaml(paths[i],err)){fprintf(stderr,"%s\n",err.c_str());return -1;}
 return 0;
}
// Reconstruct the parallel joint state before applying the same PD observer
// as the deployment node. Keep the uncorrected state for policy feedback.
static thread_local jljwholebody_deploy::StickFeedback observer;
using Transfer = jljwholebody_deploy::StickAnkleTransfer;
static thread_local std::array<jljwholebody_deploy::StickAnklePair,2> transfer{};
static thread_local unsigned long cycles=0;
// Offline only. Measure the motor-side rate before optional 12-bit encoding.
static thread_local bool encode_ankle_velocity=false;
static thread_local double motor_speed_peak=0.;
static thread_local unsigned speed_over_range=0;
extern "C" void set_ankle_velocity_encoding(int enabled) { encode_ankle_velocity=enabled!=0; }
extern "C" double ankle_motor_speed_peak() { return motor_speed_peak; }
extern "C" unsigned ankle_speed_over_range() { return speed_over_range; }
extern "C" void reset_observer() {
 observer.reset(); transfer={}; cycles=0; motor_speed_peak=0.; speed_over_range=0;
}
extern "C" int capture_fixed(const double* load, const double* v, const double* kp,
                              const double* kd, const double* cap) {
 try {
   for (int i=0;i<2;++i) {
     const int j=4+6*i;
     transfer[i].pitch=Transfer::capture(load[j],v[j],kp[j],kd[j],cap[j]);
     transfer[i].roll=Transfer::capture_roll(load[j+1],v[j+1],kp[j+1],kd[j+1],cap[j+1]);
   }
 } catch (...) { transfer={}; return 1; }
 return 0;
}
extern "C" int step(double* q,double* v,double* ref,double* kp,double* kd,double* cap,double* tau,double* stats,double* commanded,unsigned age){
 if(age>5 || !(kd[5]>0))return 80;
 double measured_q[29],measured_v[29];
 std::copy_n(q,29,measured_q);
 std::copy_n(v,29,measured_v);
 struct Pair {double x,y,u,w,pt,rt;};
 Pair pair[3];
 for(int i=0;i<3;i++){
 auto& a=k[i]; int j=i==0?4:i==1?10:14, l=i==2?13:j+1;
 double p=q[j],r=q[l],b,c,z,h,px,rx;
 auto &[x,y,u,w,pt,rt]=pair[i];
 auto pl=a.pitch_limits(),rl=a.roll_limits();
 pt=std::clamp(ref[j],pl.min,pl.max);rt=std::clamp(ref[l],rl.min,rl.max);
 if(!a.inverse(pt,rt,x,y,err))return 10+i;
 if(!a.inverse(p,r,x,y,err))return 20+i;
 if(!a.joint_to_motor_velocities(p,r,x,y,v[j],v[l],u,w,err))return 30+i;
 if(i<2) {
   motor_speed_peak=std::max({motor_speed_peak,std::abs(u),std::abs(w)});
   speed_over_range+=unsigned(std::abs(u)>10.)+unsigned(std::abs(w)>10.);
   if(encode_ankle_velocity) {u=quant(u,10.f); w=quant(w,10.f);}
 }
 if(!a.forward(x,y,px,rx,err,stats[7+j],stats[7+l]))return 40+i;
 if(!a.motor_to_joint_dynamics(px,rx,x,y,u,w,0,0,z,h,b,c,err))return 50+i;
 measured_q[j]=stats[7+j]=px; measured_q[l]=stats[7+l]=rx;
 measured_v[j]=stats[36+j]=z; measured_v[l]=stats[36+l]=h;
 stats[65+j]=std::max(stats[65+j],fabs(p-px));stats[65+l]=std::max(stats[65+l],fabs(r-rx));
 }
 observer.correct(measured_q,measured_v,age,kd[5]);
 auto effort=[&](int j,double target) {
   double demand=kp[j]*(target-measured_q[j])-kd[j]*measured_v[j];
   if(j==12)demand=jljwholebody_deploy::stick_waist_yaw_effort(demand,cap[j]);
   if(j==3 || j==9)demand=jljwholebody_deploy::stick_knee_effort(demand);
   return std::clamp(demand,-cap[j],cap[j]);
 };
 for(int j=0;j<29;++j)tau[j]=commanded[j]=effort(j,ref[j]);
 for(int i=0;i<3;i++){
 auto& a=k[i]; int j=i==0?4:i==1?10:14, l=i==2?13:j+1;
 auto &[x,y,u,w,pt,rt]=pair[i];
 double p=q[j],r=q[l],px=stats[7+j],rx=stats[7+l],b,c,z,h;
 double tp=effort(j,pt),tr=effort(l,rt);
 if(i<2)transfer[i].apply(tp,tr,cycles*.002);
 if(i==2)jljwholebody_deploy::stick_waist_effort(tp,tr);
 commanded[j]=tp;commanded[l]=tr;
 if(!a.joint_to_motor_efforts(px,rx,x,y,tp,tr,b,c,err))return 60+i;
 double lim=i==2?30:40;
 stats[i]=std::max({stats[i],fabs(b),fabs(c)});
 stats[3]+=int(fabs(b)>=lim)+int(fabs(c)>=lim);
 stats[4]+=int(pt!=ref[j])+int(rt!=ref[l]);
 stats[5]=std::max({stats[5],fabs(p-px),fabs(r-rx)});
 if(i<2)stats[6]+=int(fabs(tp)>=39.999)+int(fabs(tr)>=39.999);
 if(!a.motor_to_joint_dynamics(p,r,x,y,u,w,quant(b,lim),quant(c,lim),z,h,tau[j],tau[l],err))return 70+i;
 }
 for(int j=0;j<29;j++){
 if(j==4||j==5||j==10||j==11||j==13||j==14)continue;
 int a=(j-15)%7;
 tau[j]=quant(tau[j],j<15?120:a<2?30:a<4?28:10);
 }
 ++cycles;
 observer.record(commanded);
 return 0;
}
static thread_local double waist_peak=0;
extern "C" double fixed_waist_peak(){double x=waist_peak;waist_peak=0;return x;}
extern "C" int fixed_pd(double*q,double*v,double*ref,double*kp,double*kd,double*cap,double*tau){
 for(int i=0;i<29;i++)tau[i]=std::clamp(kp[i]*(ref[i]-q[i])-kd[i]*v[i],-cap[i],cap[i]);
 for(int i=0;i<3;i++){
 int j=i==0?4:i==1?10:14,l=i==2?13:j+1;
 auto &a=k[i];double x,y,X,Y,u,w,z,h;
 if(!a.inverse(ref[j],ref[l],X,Y,err)||!a.inverse(q[j],q[l],x,y,err)||
 !a.joint_to_motor_velocities(q[j],q[l],x,y,v[j],v[l],u,w,err))return 1;
 if(i==2)waist_peak=std::max({waist_peak,std::abs(kp[j]*(X-x)-kd[j]*u),std::abs(kp[l]*(Y-y)-kd[l]*w)});
 double b=std::clamp(kp[j]*(X-x)-kd[j]*u,-cap[j],cap[j]);
 double c=std::clamp(kp[l]*(Y-y)-kd[l]*w,-cap[l],cap[l]);
 if(!a.motor_to_joint_dynamics(q[j],q[l],x,y,u,w,b,c,z,h,tau[j],tau[l],err))return 2;
 }return 0;
}
