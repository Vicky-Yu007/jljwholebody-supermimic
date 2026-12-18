from unchanged_fixed import *
corrected.bias=cfg['danc']['stick_stand_pitch_rad']
assert cfg['danc']['takeover_duration_s']==1 and cfg['danc']['stick_pitch_peak_rad']==corrected.bias==-.04
assert f['transition_duration_s']==5 and not f['hold_current_pose_on_entry']
from handoff_trial import trial
def run(inputs, short=False):
 args,peak,duration,mode=inputs
 name=args[0]
 a,b,rate,_=next((x[1:] for x in CASES if x[0]==name),(0,0,0,0))
 for x in SCENARIOS:
  if x[0]==name:a,b=x[1:3]
 d=mj.MjData(m);d.qpos[:]=q;d.qpos[:7]=pitched_root_pose(m,q,a,b)[0];d.qvel[4]=rate;mj.mj_forward(m,d)
 t,angle=warm(d) if mode=='fixed' else (0,math.hypot(a,b))
 if mode=='settled':
  # Supplemental test only. Retain the physical state from five seconds of fixed.
  d=mj.MjData(m);d.qpos[:]=q;d.qpos[:7]=pitched_root_pose(m,q,-1,0)[0];mj.mj_forward(m,d)
  t,angle=warm(d)
  if t==5 and angle<5 and np.linalg.norm(d.qvel[:3])<.03:
   if a or b:d.qpos[:7]=pitched_root_pose(m,d.qpos.copy(),a,b)[0]
   d.qvel[4]+=rate;mj.mj_forward(m,d)
  else:return [mode,*args,peak,duration,t,angle,'fixed_fail']
 lib.fixed_waist_peak.restype=ct.c_double;fixed_peak=lib.fixed_waist_peak()
 prefix=[mode,*args,peak,duration,t,angle]
 if mode=='fixed' and (t<5 or angle>=50):return prefix+['fixed_fail']
 row=trial(args,initial=d,peak=peak,duration=duration,screen=short or mode=='screen')
 return prefix+(['screen'] if short or mode=='screen' else [row[12]])+row+[fixed_peak]
if __name__=='__main__':
 mode=sys.argv[1]
 assert mode in ('screen','fixed','direct','settled')
 cases=[(a,p,s,mode) for a in tests[:13] for p in (0,-.02,.02,-.04,.04) for s in (1,2,3)] if mode=='screen' else [(a,float(sys.argv[2]),float(sys.argv[3]),mode) for a in tests]
 with mp.get_context('fork').Pool(5) as pool:
  writer=csv.writer(sys.stdout)
  writer.writerow('mode case roll_kd pitch_kd pd_ticks lag_ticks onset peak duration fixed_s fixed_exit_deg result completed_s tilt2_deg drift2_cm error'.split()+(["fixed_waist_nm"] if mode=='screen' else ['audit_'+c for c in next(csv.reader(open('protocol.csv')))]+['hip_request','knee_request','fixed_waist_nm']))
  for row in pool.imap(run,cases):writer.writerow(row);sys.stdout.flush()
