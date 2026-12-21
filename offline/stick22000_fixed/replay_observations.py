"""Teacher-forced command reconstruction from the two recorded transitions.
Uses recorded states, NOT the output state of a counterfactual simulation.
No ROS replay, CAN operations, device access or commands are performed.
"""
import argparse
from pathlib import Path
import csv
import math

import numpy as np
from check_recording import table
from handoff_trial import Native, joints, weight, offset


def filtered_imu(rows):
    # The live node filters at 20 Hz using callback intervals. The only
    # corresponding continuous clock in this export is the bag receipt clock.
    t = np.array([float(v['dt_s']) for v in rows])
    q = np.array([[float(v[k]) for k in ('qw','qx','qy','qz')] for v in rows])
    w = np.array([[float(v[k]) for k in ('wx','wy','wz')] for v in rows])
    if not (np.isfinite(q).all() and np.isfinite(w).all() and np.all(np.diff(t) > 0)):
        raise ValueError('nonfinite samples or nonmonotonic time')
    for k,dt in enumerate(np.diff(t),1):
        if dt > .01:
            raise ValueError('gap in IMU window')
        a = 1. - math.exp(-40.*math.pi*dt)
        w[k] = (1.-a)*w[k-1]+a*w[k]
        dot = np.dot(q[k-1],q[k])
        if dot < 0:
            q[k] *= -1
        angle = math.acos(min(1.,abs(dot)))
        if angle < 1.e-7:
            q[k] = (1.-a)*q[k-1]+a*q[k]
        else:
            q[k] = (math.sin((1.-a)*angle)*q[k-1] + math.sin(a*angle)*q[k])/math.sin(angle)
        q[k] /= np.linalg.norm(q[k])
    a,x,y,z = q.T
    g = np.column_stack((2*(a*y-z*x), -2*(a*x+y*z), 2*(x*x+y*y)-1))
    yaw = np.arctan2(2*(a*z+x*y),1.-2*(y*y+z*z))
    return t, np.column_stack((w,g,yaw))


def reconstruct(root, n, out):
    folder = root/f'switch_{n:02}'
    joint = table(folder/'joints.csv')
    if len(joint)%29 or any(row['joint']!=joints[i%29]['name'] for i,row in enumerate(joint)):
        raise ValueError('incomplete joint data')
    jt = np.array([float(row['dt_s']) for row in joint[::29]])
    q,v = [np.array([float(row[k]) for row in joint]).reshape(-1,29)
           for k in ('position_rad','velocity_rad_s')]
    if not (np.isfinite(q).all() and np.isfinite(v).all() and np.all(np.diff(jt)>0)):
        raise ValueError('malformed joint states')
    it,imu = filtered_imu(table(folder/'imu.csv'))
    joy = [float(r['axis1_raw']) for r in table(folder/'joy.csv') if 0 <= float(r['dt_s']) < 2]
    if not joy or not np.all(np.abs(joy)<.15):
        raise ValueError('joystick not centered')
    t0 = next(int(r['bag_ns']) for r in table(folder/'events.csv')
              if r['topic']=='/deploy/mode' and r['message']=='danc')
    end = next((int(r['bag_ns'])-t0)*1.e-9 for r in table(root/'all_events.csv')
               if r['topic']=='/deploy/mode' and int(r['bag_ns'])>t0 and r['message']=='passive')
    initial = q[np.searchsorted(jt,0.,side='right')-1]
    # The bag contains neither policy phase timestamps nor raw per-motor times.
    # Sweep the unknown phase over one policy period. Use the latest past sample.
    for model in ['original', 'orientation_xy_hypothesis', 'gyro_xy_hypothesis']:
        first = []
        for phase in (0.,.004,.008,.012,.016):
            engine = Native(Path.cwd(),1)
            engine.reset()
            first_hit = None
            try:
                for t in np.arange(phase,min(2.,end),.02):
                    i = np.searchsorted(jt,t,side='right')-1
                    j = np.searchsorted(it,t,side='right')-1
                    if i<0 or j<0 or t-jt[i]>.015 or t-it[j]>.01:
                        raise ValueError('stale recorded input')
                    state = np.r_[q[i], v[i], imu[j]]
                    if model=='orientation_xy_hypothesis':
                        state[61:63] *= -1
                    if model=='gyro_xy_hypothesis':
                        state[58:60] *= -1
                    targets, _, frame = engine.infer(state[None],0.)
                    if frame[0]!=0:
                        raise RuntimeError('unexpected reference advancement')
                    ref = initial + weight(float(t),1.) * (targets[0]-initial)
                    ref[[4,10]] += offset(float(t),1.,-.04)
                    # The event log records these two specific lower bounds.
                    idx, bound = (13,-.2) if n==1 else (4,-.5)
                    if first_hit is None and ref[idx]<bound:
                        first_hit = round(float(t),3)
                    out.writerow([n,model,phase,round(float(t),3),ref[13],ref[4],q[i,13],q[i,4]])
            finally:
                engine.close()
            first.append(first_hit)
        print(n, 'switch_to_passive_s',round(end,3),model, 'first_target_crossings_s', first,flush=True)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('windows',type=Path)
    p.add_argument('output',type=Path)
    args=p.parse_args()
    with args.output.open('x',newline='') as f:
        out=csv.writer(f)
        out.writerow(('switch','variant','phase_s','time_s','waist_roll_target','right_ankle_target','waist_roll_measured','right_ankle_measured'))
        for n in [1,2]:
            reconstruct(args.windows,n,out)
