"""Offline closed-loop test seeded from three real fixed→SuperMimic poses.

The three originals and the combined-disturbance suite use identical criteria.
Only the initial joint/IMU states come from recordings. The plant is simulated.
"""
import argparse
import csv
import math
import multiprocessing as mp
import os
from pathlib import Path
import sys

import numpy as np

from check_recording import phases
from incident_replay import configure_ankle_encoding, initial, lib, recorded_pose
from handoff_trial import ids, trial
from stand30 import Commands
from handoff import cfg


class IncidentCommands(Commands):
    """Observe true waist rates at policy frequency, independently of the gate."""
    def __init__(self, setting):
        super().__init__(setting)
        self.waist_roll = []

    def observe(self, t, phase, data, frame):
        super().observe(t, phase, data, frame)
        self.waist_roll.append(abs(float(data.qvel[6 + 13])))

    def metrics(self, row):
        super().metrics(row)
        phases = np.asarray(self.phases)
        for i, (start, release, end) in enumerate(((1500, 2100, 2400), (2400, 2800, 3100)), 1):
            push = phases[start:release]
            row[f'walk{i}_frames'] = int(np.sum(push == 'walk'))
            if i == 2:
                row['transfer_frames'] = int(np.sum(push == 'restart_transfer'))
            if len(phases) <= end:
                continue
            gaps = np.flatnonzero(phases[release:end] != 'ready_stopped')
            row[f'ready{i}_tail_s'] = (end - release - (gaps[-1] + 1 if len(gaps) else 0)) / 50
            row[f'waist_roll{i}_last1s_rad_s'] = max(self.waist_roll[end-50:end])


def failures(r):
    reasons = []
    if r['completed_s'] != 62 or r['error'] != 0:
        reasons.append('early_exit')
    if not (r['max_tilt_deg'] < 50 and r['min_height_m'] >= .4):
        reasons.append('tilt_or_height')
    if not (r['peak_tilt2_deg'] < 10 and r['drift2_cm'] < 10):
        reasons.append('takeover')
    if not (r.get('phase_before_push') == 'ready' and r.get('last_stand_speed_m_s', math.inf) < .03):
        reasons.append('stand')
    if not (r['waist_nm'] < 30 and r['motor_cap_samples'] == r['direct_hits'] == 0):
        reasons.append('motor_limit')
    for i, phase in enumerate(('phase_before_restart', 'last_phase'), 1):
        if f'dx{i}_m' not in r:
            reasons.append(f'incomplete_{i}')
            continue
        if not r[f'walk{i}_frames'] or (i == 2 and not r['transfer_frames']):
            reasons.append(f'walk_phase_{i}')
        if not r[f'dx{i}_m'] > .3:
            reasons.append(f'progress_{i}')
        if not (r[phase] == 'ready_stopped' and 0 <= r[f'stop{i}_s'] < 6 and r[f'speed{i}_m_s'] < .03):
            reasons.append(f'stop_{i}')
    return reasons


def simulate(job):
    index, window, ms, encoded, bias, imu_path, seed = job
    configure_ankle_encoding(encoded)
    obs, imu = recorded_pose(window)
    data = initial(obs, imu, 'dm_l1', np.ones(29))
    w,x,y,z = data.qpos[3:7]
    yaw = math.atan2(2*(w*z+x*y), 1.-2*(y*y+z*z))
    # Seed the support snapshot. trial replaces ctrl before the first mj_step.
    data.ctrl[:] = obs[ids,2]
    lag = 0 if bias is None else 1  # One 20 ms policy tick in each direction.
    commands = IncidentCommands((lag, lag, bias or 0))
    commands.imu_path = imu_path
    commands.noise_seed = None if seed is None else seed + index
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
    reasons = failures(row)
    row['result'] = 'fail' if reasons else 'pass'
    if bias is not None:
        row.update(imu_deg=bias, sensor_ms=20, target_ms=20, encoded=encoded,
                   imu_path=imu_path, noise_seed=commands.noise_seed,
                   ankle_peak_motor_rad_s=lib.ankle_motor_speed_peak(),
                   ankle_motor_outside_encoding=lib.ankle_speed_over_range(),
                   reasons='|'.join(reasons))
    return row


if __name__=='__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows',type=Path)
    parser.add_argument('independent',type=Path)
    modes=parser.add_mutually_exclusive_group()
    modes.add_argument('--encoded-velocity', action='store_true',
                       help='Model the 12-bit ±10 rad/s ankle motor feedback')
    modes.add_argument('--combined', action='store_true',
                       help='Test both feedback encodings at 8/10 ms with 20 ms input and target delays and ±2° pitch bias')
    parser.add_argument('--imu-path', choices=['original', 'filtered', 'paired'], default='original',
                        help='Original input, 20 Hz filter, or 20 Hz gate with bounded observation correction')
    parser.add_argument('--noise-seed', type=int, help='Add shared measurement noise before filtering')
    parser.add_argument('--workers', type=int, default=4)
    args=parser.parse_args()
    if args.workers<1 or (args.noise_seed is not None and
                          (args.noise_seed<0 or args.imu_path=='original')):
        parser.error('Check worker count, noise seed and IMU path')
    folders=[args.windows/'switch_01',args.windows/'switch_02',args.independent/'switch_01']
    if os.environ.get('STAND_TRACE_DIR'):
        parser.error('Unset STAND_TRACE_DIR. It is for the standard stand30 suite only.')
    if len({(q.tobytes(), imu.tobytes()) for q, imu in map(recorded_pose, folders)}) != 3:
        raise SystemExit('Three distinct recorded starting states required')
    if any(phases(p,True)!={'consistent':21} for p in folders):
        raise SystemExit('Incomplete IMU check')
    if args.combined:
        jobs=[(i,p,ms,encoded,bias) for i,p in enumerate(folders,1)
              for ms in (10,8) for encoded in (True,False) for bias in (-2,2)]
    else:
        jobs=[(i,p,ms,args.encoded_velocity,None) for i,p in enumerate(folders,1) for ms in (0,4,10)]
    jobs=[(*job, args.imu_path, args.noise_seed) for job in jobs]
    with mp.get_context('fork').Pool(min(len(jobs), args.workers)) as pool:
        rows = []
        for row in pool.imap(simulate, jobs):
            rows.append(row)
            print(f"{len(rows)}/{len(jobs)} switch={row['switch']} motor_ms={row['motor_ms']} "
                  f"{row['result']} {row.get('reasons', '')}", file=sys.stderr, flush=True)
    writer=csv.DictWriter(sys.stdout,fieldnames=list(dict.fromkeys(k for row in rows for k in row)))
    writer.writeheader()
    writer.writerows(rows)
    if len(rows)!=len(jobs) or any(r['result']!='pass' for r in rows):
        raise SystemExit('Recorded-start stand/walk/restart failed')
