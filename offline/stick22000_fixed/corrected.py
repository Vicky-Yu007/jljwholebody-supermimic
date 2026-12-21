from acceptance import *
base=Path('src/jljwholebody_deploy/config')
cfg=yaml.safe_load((base/'deploy.stick_22000.yaml').read_text())['deployment']
if cfg['imu_mount']['orientation_convention'] != 'dm_l1_euler_xy_reversed':
 raise ValueError('Expected the recorded DM-L1 sensor profile')
f=cfg['modes']['fixed']
active=base/cfg['policy']['profile_path']
prof=yaml.safe_load((active.parent/yaml.safe_load(active.read_text())['active_profile']).read_text())['policy_profile']
assert prof['joint_names']==[j['name'] for j in joints]
target=np.array(prof['default_joint_positions'],float)
mot={x['name']:x for x in yaml.safe_load((base / cfg['motor_config_path']).read_text())['motors']}
names=list(prof['joint_names'])
names[4:6]=['right_ankle_parallel_1','right_ankle_parallel_2']
names[10:15]=['left_ankle_parallel_1','left_ankle_parallel_2','waistyaw','waist_motor2','waist_motor1']
def gain(n,k):return f['motor_gains'][n][k] if n in f['motor_gains'] else mot[n]['default_'+k]
K,D=[np.array([gain(n,k) for n in names],float) for k in ('kp','kd')]
L=np.array([min(mot[n]['max_output_torque'],{'8009P':30,'4340':28,'4340P':28,'4310':10,'10010':120}[mot[n]['model']]) for n in names],float)
lib.fixed_pd.argtypes=[vec]*7
stand_offset=ct.CDLL('./takeover.so').stand_offset
stand_offset.argtypes=[ct.c_double,ct.c_double]
stand_offset.restype=ct.c_double
damped_stand=ct.CDLL('./takeover.so').damped_stand
damped_stand.argtypes=[ct.c_double]*3+[ct.c_bool]
damped_stand.restype=ct.c_double
def warm(d,seconds=5,viewer=None,rate_source=None):
 start=d.qpos[7:].copy();tau=np.zeros(29);r=np.empty(9)
 for i in range(round(seconds/.002)):
  if viewer is not None and i%10==0 and viewer.draw(d,i//10,"fixed"):return i*.002,999
  u=min(1.,i*.002/f['transition_duration_s'])
  ref=start+u*u*(3-2*u)*(target-start)
  rate,fresh=rate_source(i,d) if rate_source else (d.qvel[4],True)
  ref[[4,10]]+=damped_stand(i*.002,bias,rate,fresh)
  if lib.fixed_pd(d.qpos[7:],d.qvel[6:],ref,K,D,L,tau):return i*.002,999
  d.ctrl[:]=tau[ids];mj.mj_step(m,d);mj.mju_quat2Mat(r,d.qpos[3:7])
  tilt=math.degrees(math.acos(np.clip(r[8],-1,1)))
  if tilt>=cfg['loop']['max_tilt_deg'] or d.qpos[2]<.4 or not np.isfinite(d.qpos).all():return (i+1)*.002,tilt
 return seconds,tilt
if __name__=='__main__':
 print('pose diff',max(abs(target-q[7:])),K,D,L)
 for t in [1,2,5]:
  d=mj.MjData(m);d.qpos[:]=q;mj.mj_forward(m,d);print(t,warm(d,t),d.qpos[:3])
