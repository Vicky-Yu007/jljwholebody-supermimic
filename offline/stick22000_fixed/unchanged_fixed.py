import corrected; corrected.bias=0.0
corrected.L[:12]=[120,120,120,120,40,40]*2
from corrected import *
tests=[(a[0],1.25,2.5,0,0,0) for a in CASES+SCENARIOS]+[('fixed',1.25,2.5,f,0,0) for f in range(1,6)]+[('fixed',1.25,2.5,0,l,500) for l in [-3,3]]+[('fixed',2.5,2.5,0,0,0)]
def test(args):
 name=args[0]
 a,b,rate,_=next((x[1:] for x in CASES if x[0]==name),(0,0,0,0))
 for x in SCENARIOS:
  if x[0]==name:a,b=x[1:3]
 d=mj.MjData(m);d.qpos[:]=q;d.qpos[:7]=pitched_root_pose(m,q,a,b)[0];d.qvel[4]=rate;mj.mj_forward(m,d)
 t,tilt=warm(d)
 if t<5 or tilt>=50:return [*args,t,tilt,'fixed_fail']
 return [*args,t,tilt,*trial(args,initial=d)[8:]]
if __name__=='__main__':
 with mp.get_context('fork').Pool(2) as pool:
  for row in pool.imap(test,tests):csv.writer(sys.stdout).writerow(row)
