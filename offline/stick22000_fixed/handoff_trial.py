import sys
from candidate import *
cap=cap.astype(float)
import os
import yaml
motors={v['name']:v for v in yaml.safe_load(open('src/jljwholebody_deploy/config/motors_22000.yaml'))['motors']}
for i,j in enumerate(joints):
 if i in (4,5,10,11,13,14):continue
 motor=motors['waistyaw' if i==12 else j['name']]
 cap[i]=min(cap[i],motor['max_output_torque'],{'8009P':30,'4340':28,'4340P':28,'4310':10,'10010':120}[motor['model']])
 lo[i]=max(lo[i],motor.get('lower_position_limit',lo[i]));hi[i]=min(hi[i],motor.get('upper_position_limit',hi[i]))
for i in ('left','right'):
 for n in (1,2):assert motors[f'{i}_ankle_parallel_{n}']['max_output_torque']==40
for n in (1,2):assert motors[f'waist_motor{n}']['max_output_torque']==54
assert [joints[i]['name'] for i in (4,5,10,11,14,13)]==['right_ankle_pitch','right_ankle_roll','left_ankle_pitch','left_ankle_roll','waist_pitch','waist_roll']
lib=ct.CDLL('./mit.so')
assert lib.setup()==0
vec=np.ctypeslib.ndpointer(np.float64,ndim=1,flags='C_CONTIGUOUS')
lib.step.argtypes=[vec]*9+[ct.c_uint]
lib.reset_observer.restype=None
direct=[j for j in range(29) if j not in (4,5,10,11,13,14)]
offset=ct.CDLL("./takeover.so").offset
offset.argtypes=[ct.c_double]*3
offset.restype=ct.c_double
weight=ct.CDLL("./takeover.so").weight
weight.argtypes=[ct.c_double]*2
weight.restype=ct.c_double
_takeover=ct.CDLL("./takeover.so")
_quat=np.ctypeslib.ndpointer(np.float64,ndim=1,shape=(4,),flags='C_CONTIGUOUS')
_takeover.dm_l1_wxyz.argtypes=[_quat,_quat]
_takeover.dm_l1_wxyz.restype=None

def dm_l1_decode(raw):
 out=np.empty(4)
 _takeover.dm_l1_wxyz(np.ascontiguousarray(raw,dtype=float),out)
 return out

def sensor_rotation(world_q, rotation):
 # Sensor emulator emits Euler signs observed in three logs. True tilt
 # is measured separately before we decode the synthetic sensor packet.
 raw=world_q.copy()
 raw[1:3]*=-1.
 decoded=dm_l1_decode(raw)
 if not np.array_equal(decoded,world_q): raise RuntimeError('IMU convention mismatch')
 mj.mju_quat2Mat(rotation,decoded)

_support_vector=np.ctypeslib.ndpointer(np.float64,ndim=1,shape=(29,),flags='C_CONTIGUOUS')
_takeover.support_snapshot.argtypes=[_support_vector]*6
_takeover.support_snapshot.restype=ct.c_int
support_weight=_takeover.support_weight
support_weight.argtypes=[ct.c_double]
support_weight.restype=ct.c_double
lib.capture_fixed.argtypes=[_support_vector]*5
lib.capture_fixed.restype=ct.c_int
def capture_fixed(effort,velocity,stiffness,damping):
 args=[np.ascontiguousarray(x,dtype=np.float64) for x in (effort,velocity,stiffness,damping,limits)]
 if lib.capture_fixed(*args): raise ValueError("Bad ankle handoff snapshot")

def support_snapshot(effort, velocity, stiffness, damping):
 out=np.zeros(29)
 args=[np.ascontiguousarray(x,dtype=np.float64) for x in (effort,velocity,stiffness,damping,limits)]
 if _takeover.support_snapshot(*args,out): raise ValueError("Bad fixed support snapshot")
 return out

class FilteredImu:
 """500 Hz approximation of the deployment filter, before the policy delay."""
 def __init__(self,d,seed):
  from handoff import cfg
  settings=cfg['imu_filter']
  if not settings['enabled'] or settings['cutoff_hz']!=20.:
   raise RuntimeError('This regression expects the 20 Hz deployment filter')
  self.alpha=1.-math.exp(-2.*math.pi*settings['cutoff_hz']*.002)
  self.rng=np.random.default_rng(seed) if seed is not None else None
  self.q=None
  self.update(d)

 def update(self,d):
  q=d.qpos[3:7].copy()
  w=d.qvel[3:6].copy()
  if self.rng is not None:
   # Shared measurement noise, applied once before filtering. Approximate
   # high-frequency residuals, not a full model of the sensor.
   mj.mju_quatIntegrate(q,self.rng.normal(0.,math.radians(.001),3),1.)
   w+=self.rng.normal(0.,(.012,.016,.012),3)
  self.sample=(q,w)
  if self.q is None:
   self.q,self.w=q.copy(),w.copy()
   return
  dot=float(self.q @ q)
  if dot<0.: q=-q
  angle=math.acos(min(1.,abs(dot)))
  a=self.alpha
  if angle<1e-7:
   self.q+=a*(q-self.q)
  else:
   self.q=(self.q*math.sin((1.-a)*angle)+q*math.sin(a*angle))/math.sin(angle)
  self.q/=np.linalg.norm(self.q)
  self.w+=a*(w-self.w)

 def inputs(self,paired):
  def pack(q,w):
   r=np.empty(9)
   sensor_rotation(q,r)
   return np.concatenate([w,-r[6:9],[math.atan2(r[3],r[0])]])
  filtered=pack(self.q,self.w)
  return np.concatenate([filtered,pack(*self.sample)]) if paired else filtered

def trial(args, viewer=None, initial=None, peak=0., duration=1., screen=False, release_test=None):
 name,roll,pitch,feedback,lag,onset=args
 for j in range(15,29):
  kp[j]=joints[j]['kp']*arm;kd[j]=joints[j]['kd']*arm
 kd[[5,11]]=roll;kd[[4,10]]=pitch
 scenario=next((a for a in SCENARIOS if a[0]==name),None)
 a,b,rate,side=next((x[1:] for x in CASES if x[0]==name),(0,0,0,0))
 sd=td=imu=enc=gyro=0
 if scenario:_,a,b,sd,td,imu,enc,gyro=scenario
 long_run=hasattr(release_test,"setting")
 if long_run:
  sd,td,imu=release_test.setting
 pattern=Perturb().pattern
 d=mj.MjData(m);d.qpos[:]=q;d.qpos[:7]=pitched_root_pose(m,q,a,b)[0];d.qvel[4]=rate;mj.mj_forward(m,d)
 if initial is not None:d=initial
 origin=d.qpos.copy()
 # The simulator's fixed PD has already converted motor torque back to
 # logical effort. Undo actuator ordering before capturing the held load.
 support=support_snapshot(d.ctrl[np.argsort(ids)],d.qvel[6:],kp,kd) if initial is not None else np.zeros(29)
 assert 0<=feedback<=5 and m.opt.timestep==.002
 lib.reset_observer()
 if initial is not None: capture_fixed(d.ctrl[np.argsort(ids)],d.qvel[6:],kp,kd)
 e=Native(Path.cwd(),1);e.reset();e.feedback_ms=2*feedback
 commanded=np.zeros(29);requested=np.zeros(29)
 stat=np.zeros(94);tau=np.zeros(29);r=np.empty(9);states=[];targets=[];buf=[];direct_hits=0;speed=[];tilt=[];x=[];error=0;drift=0;phase=''
 ticks=getattr(release_test,"ticks",1850)
 imu_path=getattr(release_test,'imu_path','original')
 stream=FilteredImu(d,release_test.noise_seed) if imu_path!='original' else None
 for t in range((100 if screen else ticks) if viewer is None else 10**9):
  if t==550:d.qvel[1]+=side
  mj.mju_quat2Mat(r,d.qpos[3:7]);tilt.append(math.degrees(math.acos(np.clip(r[8],-1,1))))
  if stream is None:
   sensor_rotation(d.qpos[3:7],r)
   obs=np.concatenate([d.qpos[7:],d.qvel[6:],d.qvel[3:6],-r[6:9],[math.atan2(r[3],r[0])]])
  else:
   obs=np.concatenate([d.qpos[7:],d.qvel[6:],stream.inputs(imu_path=='paired')])
  if t:
   if feedback:obs[:29],obs[29:58]=buf[max(0,len(buf)-feedback)]
   for j in (4,5,10,11,13,14):obs[j]=stat[7+j];obs[j+29]=stat[36+j]
  if viewer is not None:
   states.clear(); targets.clear(); buf.clear(); speed.clear(); x.clear(); tilt[:]=tilt[-1:]
  states.append(obs)
  if t>=onset and lag:sd=max(0,-lag);td=max(0,lag)
  state=states[max(0,len(states)-1-sd)].copy()
  angle=math.radians(imu);c,s=math.cos(angle),math.sin(angle)
  state[61],state[63]=state[61]*c-state[63]*s,state[61]*s+state[63]*c
  if imu_path=='paired':
   state[68],state[70]=state[68]*c-state[70]*s,state[68]*s+state[70]*c
   state[66]+=gyro
  state[59]+=gyro;state[:29]+=pattern*math.radians(enc)
  axis = (250<=t<850 or 1150<=t<1550) if viewer is None else viewer.axis
  if release_test is not None:
   axis=release_test.input_at(t,d)
  y,p,frames=e.infer(state[None],axis);phase=p[0]
  if release_test is not None:
   release_test.observe(t,phase,d,frames[0])
   if long_run and t==ticks-1:break
  if viewer is not None and viewer.draw(d,t,phase):break
  targets.append(y[0]);target=targets[max(0,len(targets)-1-td)]
  for sub in range(10):
   elapsed=(10*t+sub)*.002
   val=origin[7:]+weight(elapsed,duration)*(target-origin[7:]) if elapsed<duration else target
   if elapsed<duration:
    val+=support_weight(elapsed)*support
    val[[4,10]]+=offset(elapsed,duration,peak)
   buf.append((d.qpos[7:].copy(),d.qvel[6:].copy()))
   pos,vel=buf[max(0,len(buf)-1-feedback)]
   requested=np.maximum(requested,abs(kp*(np.clip(val,lo,hi)-pos)-kd*vel))
   error=lib.step(pos,vel,np.clip(val,lo,hi),kp,kd,cap,tau,stat,commanded,feedback)
   if error or not np.isfinite(tau).all():error=error or 99;break
   direct_hits+=np.count_nonzero(abs(tau[direct])>=cap[direct]-.031)
   d.ctrl[:]=tau[ids];mj.mj_step(m,d)
   if stream is not None:stream.update(d)
   if d.qpos[2]<.4 or not np.isfinite(d.qpos).all():error=98;break
  if error or tilt[-1]>50:break
  x.append(d.qpos[0]);speed.append(np.linalg.norm(d.qvel[:2]))
  if t<100:drift=max(drift,np.linalg.norm(d.qpos[:2]-origin[:2]))
 e.close()
 if long_run:
  release_test.finish(error,stat,direct_hits)
  return
 metrics=[len(x)*.02,max(tilt[:100]),drift*100,error]
 if screen:return metrics
 if viewer is not None:return
 dx=lambda i,j:x[j]-x[i] if len(x)>j else float('nan')
 ok=len(x)==1850 and dx(249,549)>.3 and dx(549,849)>.5 and dx(1149,1549)>.3 and max(speed[1125:1150]+speed[-25:])<.03 and max(speed[225:250])<.05 and max(tilt[225:250])<5
 row=[name,roll,pitch,feedback*2,sd*20,td*20,onset/50,len(x)/50,'pass' if ok else 'fail',error,phase,max(tilt),drift*100,dx(249,849),dx(1149,1549),*stat[:7],*stat[[69,70,75,76,78,79]],direct_hits,max(requested[1],requested[7]),max(requested[3],requested[9])]
 return metrics+[round(float(z),5) if isinstance(z,(float,np.floating)) else z for z in row]
for j in (4,10):m.jnt_range[j+1]=[-.5,.3]
m.jnt_range[14]=[-.2,.2];m.jnt_range[15]=[-.5,.5]
# Offline only. Never write the motor driver YAML or a hardware command.
profile=json.loads(Path(__file__).with_name('training_limits.json').read_text())
assert profile['simulation_only'] is True
limits=np.array([profile['logical_joint_nm'][j['name']] for j in joints],float)
assert np.array_equal(limits,[j['effort_limit'] for j in joints])
deployed=cap.copy()

arm=1
kd[12:15] = 5.0
if __name__=='__main__':
 tests=[(a[0],1.25,2.5,0,0,0) for a in CASES+SCENARIOS]+[('fixed',1.25,2.5,f,0,0) for f in range(1,6)]+[('fixed',1.25,2.5,0,l,500) for l in [-3,3]]+[('fixed',2.5,2.5,0,0,0)]
 with mp.get_context("fork").Pool(3) as pool:
  w=csv.writer(sys.stdout)
  w.writerow(next(csv.reader(open("protocol.csv")))+["hip_roll_request_abs_nm","knee_request_abs_nm"])
  for row in pool.imap(trial,tests):w.writerow(row);sys.stdout.flush()
