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
extern "C" int step(double* q,double* v,double* ref,double* kp,double* kd,double* cap,double* tau,double* stats,double* commanded,double* dq,double* dv){
 for(int i=0;i<29;i++)tau[i]=std::clamp(kp[i]*(ref[i]-q[i]-dq[i])-kd[i]*(v[i]+dv[i]),-cap[i],cap[i]);
 std::copy(tau,tau+29,commanded);
 for(int i=0;i<3;i++){
 auto& a=k[i]; int j=i==0?4:i==1?10:14, l=i==2?13:j+1;
 double p=q[j],r=q[l],x,y,u,w,b,c,z,h,px,rx;
 auto pl=a.pitch_limits(),rl=a.roll_limits();
 double pt=std::clamp(ref[j],pl.min,pl.max),rt=std::clamp(ref[l],rl.min,rl.max);
 if(!a.inverse(pt,rt,x,y,err))return 10+i;
 if(!a.inverse(p,r,x,y,err))return 20+i;
 if(!a.joint_to_motor_velocities(p,r,x,y,v[j],v[l],u,w,err))return 30+i;
 if(!a.forward(x,y,px,rx,err,stats[7+j],stats[7+l]))return 40+i;
 if(!a.motor_to_joint_dynamics(px,rx,x,y,u,w,0,0,z,h,b,c,err))return 50+i;
 stats[7+j]=px;stats[7+l]=rx;stats[36+j]=z;stats[36+l]=h;
 stats[65+j]=std::max(stats[65+j],fabs(p-px));stats[65+l]=std::max(stats[65+l],fabs(r-rx));
 double tp=std::clamp(kp[j]*(pt-px-dq[j])-kd[j]*(z+dv[j]),-cap[j],cap[j]);
 double tr=std::clamp(kp[l]*(rt-rx-dq[l])-kd[l]*(h+dv[l]),-cap[l],cap[l]);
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
