"""Three real switch snapshots × three feedback ages, then 62 s in MuJoCo.
No ROS or CAN. Only start values use field data. Distance is along the
initial heading, which is not the simulation world's +X in these recordings.
"""
import argparse
import csv
import math
import multiprocessing as mp
from pathlib import Path
import sys

import numpy as np

from check_recording import phases
from incident_replay import configure_ankle_encoding, initial, recorded_pose
from handoff_trial import ids, trial
from stand30 import Commands
from handoff import cfg


def simulate(job):
    index, window, ms, encoded = job
    configure_ankle_encoding(encoded)
    obs, imu = recorded_pose(window)
    data = initial(obs, imu, 'dm_l1', np.ones(29))
    w,x,y,z = data.qpos[3:7]
    yaw = math.atan2(2*(w*z+x*y), 1.-2*(y*y+z*z))
    # Seed the support snapshot. trial replaces ctrl before the first mj_step.
    data.ctrl[:] = obs[ids,2]
    commands = Commands((0,0,0))
    trial(('fixed',1.25,2.5,ms//2,0,0), initial=data,
          peak=cfg['danc']['stick_pitch_peak_rad'], duration=cfg['danc']['takeover_duration_s'],
          release_test=commands)
    # Only convert the logged positions for reporting. Do not rotate the plant.
    c,s = math.cos(yaw), math.sin(yaw)
    for state in commands.rows:
        a,b = state[:2]
        state[:2] = [a*c+b*s, -a*s+b*c]
    row = dict(switch=index, motor_ms=ms)
    commands.metrics(row)
    ok = (row['completed_s']==62 and row['error']==0 and row['max_tilt_deg']<50
          and row['min_height_m']>=.4 and row['phase_before_push']=='ready'
          and row['last_stand_speed_m_s']<.03 and row['waist_nm']<30
          and row['motor_cap_samples']==row['direct_hits']==0
          and row['peak_tilt2_deg']<10 and row['drift2_cm']<10)
    for i, key in enumerate(('phase_before_restart','last_phase'), 1):
        ok = ok and (row[key]=='ready_stopped' and row[f'dx{i}_m']>.3
                     and 0<=row[f'stop{i}_s']<6 and row[f'speed{i}_m_s']<.03)
    row['result'] = 'pass' if ok else 'fail'
    return row


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows',type=Path)
    parser.add_argument('independent',type=Path)
    parser.add_argument('--encoded-velocity', action='store_true',
                        help='Model the 12-bit ±10 rad/s ankle motor feedback')
    args=parser.parse_args()
    folders=[args.windows/'switch_01',args.windows/'switch_02',args.independent/'switch_01']
    if any(phases(p,True)!={'consistent':21} for p in folders):
        raise SystemExit('Incomplete IMU check')
    jobs=[(i,p,ms,args.encoded_velocity) for i,p in enumerate(folders,1) for ms in (0,4,10)]
    with mp.get_context('fork').Pool(2) as pool:
        rows=list(pool.imap(simulate,jobs))
    writer=csv.DictWriter(sys.stdout,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
    writer.writeheader()
    writer.writerows(rows)
    if len(rows)!=9 or any(r['result']!='pass' for r in rows):
        raise SystemExit('Recorded-start stand/walk/restart failed')
