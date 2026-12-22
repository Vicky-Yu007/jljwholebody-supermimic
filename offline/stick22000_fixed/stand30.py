"""Continuous fixed → 30 s idle → 12 s push → 6 s idle → 8 s push → 6 s idle.

Run from a built fixedcheck directory. Delays start at takeover. No state is
reset between pushes. Use --long-pause to wait 30 s after the first release. Optionally set STAND_TRACE_DIR for 50 Hz state traces.
"""
import argparse
import csv
from functools import partial
import ctypes
import multiprocessing as mp
import os
from pathlib import Path
import sys

import numpy as np

from handoff import cfg, lib, m, mj, pitched_root_pose, q, tests, trial, warm
from report_stand30 import CASES, PAUSE_CASES, KEY, FIELDS, PHASES, FLAGS, DIAGNOSTICS, evaluate


class Commands:
    def __init__(self, setting, long_pause=False):
        self.restart = 3600 if long_pause else 2400
        self.ticks = self.restart + 701  # include the last observation
        self.setting = setting
        self.rows = []
        self.phases = []
        self.last_stand_joint_speed = 0.

    def input_at(self, t, data):
        return 1500 <= t < 2100 or self.restart <= t < self.restart + 400

    def observe(self, t, phase, data, frame):
        self.rows.append(np.concatenate((data.qpos, data.qvel[:3])))
        self.phases.append(phase)
        if 1450 <= t <= 1500:
            # True joint speeds at 50 Hz. Not the filtered input to the ready gate.
            self.last_stand_joint_speed = max(self.last_stand_joint_speed, np.abs(data.qvel[6:]).max())

    def finish(self, error, stat, direct_hits):
        self.error = error
        self.stat = stat.copy()
        self.direct_hits = direct_hits

    def metrics(self, row):
        z = np.asarray(self.rows)
        p = np.asarray(self.phases)
        if os.environ.get('STAND_TRACE_DIR'):
            name = '_'.join(str(row[k]) for k in KEY)
            np.savez_compressed(Path(os.environ['STAND_TRACE_DIR']) / (name + '.npz'),
                                z=z, p=p, stat=self.stat, direct_hits=self.direct_hits, error=self.error)
        # Root quaternion is w,x,y,z. Measure true tilt, not the biased IMU input.
        tilt = np.degrees(np.arccos(np.clip(1 - 2 * (z[:, 4]**2 + z[:, 5]**2), -1, 1)))
        speed = np.linalg.norm(z[:, -3:-1], axis=1)
        row.update(completed_s=(len(z)-1)/50, error=self.error,
                   peak_tilt2_deg=tilt[:101].max(),
                   drift2_cm=100*np.linalg.norm(z[:101, :2]-z[0, :2], axis=1).max(),
                   peak_stand_deg=tilt[:1501].max(),
                   max_tilt_deg=tilt.max(), min_height_m=z[:, 2].min(),
                   ankle_cap_axis_samples=self.stat[6], motor_cap_samples=self.stat[3],
                   waist_nm=self.stat[2], direct_hits=self.direct_hits, last_phase=p[-1])
        if len(z) > 1500:
            row.update(phase_before_push=p[1499], last_stand_speed_m_s=speed[1450:1501].max(),
                       last_stand_joint_speed_rad_s=self.last_stand_joint_speed,
                       last_stand_max_abs_dy_m=np.abs(z[1450:1501, 1]-z[1450, 1]).max())
        if len(z) > self.restart:
            row.update(phase_before_restart=p[self.restart-1])
        for i, (start, release, end) in enumerate(((1500, 2100, self.restart),
                                                  (self.restart, self.restart+400, self.restart+700)), 1):
            if len(z) <= end:
                continue
            ready = np.flatnonzero(p[release:end] == 'ready_stopped')
            row[f'dx{i}_m'], row[f'dy{i}_m'] = z[end, :2] - z[start, :2]
            row[f'stop{i}_s'] = ready[0]/50 if ready.size else -1
            row[f'speed{i}_m_s'] = speed[end-50:end+1].max()


def run(case, long_pause=False, imu_path='original'):
    pitch, sensor_ms, target_ms, imu, feedback_ms = case
    row = dict.fromkeys(FIELDS + DIAGNOSTICS, float('nan'))
    row.update(dict.fromkeys(PHASES, 'missing'))
    row.update(zip(KEY, case))
    d = mj.MjData(m)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    elapsed, angle = warm(d, 5)
    lib.fixed_waist_peak.restype = ctypes.c_double
    row.update(fixed_s=elapsed, fixed_exit_deg=angle, fixed_waist_nm=lib.fixed_waist_peak())
    if elapsed == 5 and angle < 50:
        if pitch:
            d.qpos[:7] = pitched_root_pose(m, d.qpos.copy(), pitch, 0)[0]
            mj.mj_forward(m, d)
        commands = Commands((sensor_ms//20, target_ms//20, imu), long_pause)
        commands.imu_path = imu_path
        commands.noise_seed = None
        name, roll_kd, pitch_kd = tests[0][:3]
        if name != 'fixed':
            raise RuntimeError('The baseline test must start in fixed')
        trial((name, roll_kd, pitch_kd, feedback_ms//2, 0, 0), initial=d,
              peak=cfg['danc']['stick_pitch_peak_rad'], duration=cfg['danc']['takeover_duration_s'],
              release_test=commands)
        commands.metrics(row)
    row.update(evaluate(row, long_pause))
    return row


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--long-pause', action='store_true')
    parser.add_argument('--imu-path', choices=['original', 'filtered', 'paired'], default='original')
    opt = parser.parse_args()
    cases = PAUSE_CASES if opt.long_pause else CASES
    if os.environ.get('STAND_TRACE_DIR'):
        Path(os.environ['STAND_TRACE_DIR']).mkdir(parents=True, exist_ok=True)
    writer = csv.DictWriter(sys.stdout, fieldnames=FIELDS + PHASES + FLAGS + DIAGNOSTICS)
    writer.writeheader()
    with mp.get_context('fork').Pool(min(len(cases), int(os.environ.get('STAND_WORKERS', 5))), maxtasksperchild=1) as pool:
        for result in pool.imap_unordered(partial(run, long_pause=opt.long_pause, imu_path=opt.imu_path), cases):
            writer.writerow(result)
            sys.stdout.flush()
