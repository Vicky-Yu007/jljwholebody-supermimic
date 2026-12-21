"""Offline 2 ms pitch/roll traces for the three recorded fixed transitions.

The regression limits below apply to these recordings only. They do not
modify the live controller or constitute hardware acceptance limits.
"""
import argparse
import csv
import multiprocessing as mp
from pathlib import Path

import numpy as np

from check_recording import phases
from incident_replay import configure_ankle_encoding, joints, lib, m, recorded_pose, run


AXES = ('right_pitch', 'right_roll', 'left_pitch', 'left_roll')


def simulate(job):
    trial, obs, imu, ticks, out, encoded = job
    configure_ankle_encoding(encoded)
    trace = []
    result = run((trial, obs, imu, 'dm_l1', 0, ticks, 'filtered', out),
                 ankle_trace=trace)
    a = np.asarray(trace)
    if (a.shape != (1000, 13) or not np.isfinite(a).all()
            or not np.allclose(a[:, 0], np.arange(1000)*.002, rtol=0, atol=1.e-10)):
        raise ValueError(f'invalid or incomplete trial {trial}, delay {2*ticks} ms')
    names = ['dt_s'] + [f'{axis}_{unit}' for unit in ('Nm', 'rad', 'rad_s') for axis in AXES]
    np.savetxt(out/f'start{trial}_{2*ticks}ms.csv', a, delimiter=',',
               header=','.join(names), comments='')
    before = obs[[4, 5, 10, 11], 2]
    torque = a[:, 1:5]
    steps = np.abs(np.diff(np.vstack((before, torque)), axis=0))
    rows = []
    for j, axis in enumerate(AXES):
        index = (4, 5, 10, 11)[j]
        joint = joints[index]
        if joint['name'] != axis.replace('_', '_ankle_', 1):
            raise ValueError('Ankle mapping mismatch')
        q = a[:, 5+j]
        joint_id = m.joint('robot/' + joint['name'] + '_joint').id
        if m.jnt_qposadr[joint_id] != 7+index or not m.jnt_limited[joint_id]:
            raise ValueError('Unexpected MuJoCo ankle mapping or range')
        lower, upper = m.jnt_range[joint_id]
        margin = min(q.min()-max(lower, joint['lower']), min(upper, joint['upper'])-q.max())
        # 0..20 ms includes both endpoints and the last fixed -> t=0 change.
        loaded = abs(before[j]) >= 10.
        low = (np.sign(before[j])*torque[:11, j]).min()
        early = steps[:11, j].max()
        later = steps[11:81, j].max()
        ok = (result[14] == 0 and result[13] == 2 and result[5] < .2
              and result[7] < 10 and result[8] < 10 and result[9] < 30
              and result[10] == result[11] == result[12] == 0
              and margin > 0 and early < 4 and later < 5 and (not loaded or low > 0))
        rows.append(dict(trial=trial, delay_ms=2*ticks, axis=axis,
                         before_nm=before[j], first_nm=torque[0,j],
                         signed_min20_nm=low if loaded else '',
                         peak_step20_nm=early, peak_step22_160_nm=later,
                         peak_angle160_rad=np.abs(a[:81, 5+j]).max(),
                         peak_after160_rad=np.abs(q[80:]).max(),
                         angle_margin_rad=margin,
                         encoded_velocity=encoded,
                         case_motor_peak_rad_s=lib.ankle_motor_speed_peak(),
                         case_motor_over_range_samples=lib.ankle_speed_over_range(),
                         peak_speed160_rad_s=np.abs(a[:81, 9+j]).max(),
                         tilt2_deg=result[7], drift2_cm=result[8],
                         result='pass' if ok else 'FAIL'))
    return rows


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for arg in ('windows', 'independent', 'out'):
        parser.add_argument(arg, type=Path)
    parser.add_argument('--encoded-velocity', action='store_true',
                        help='Clip and quantize simulated ankle motor velocity feedback to ±10 rad/s')
    args = parser.parse_args()
    paths = (args.windows/'switch_01', args.windows/'switch_02',
             args.independent/'switch_01')
    jobs, snapshots = [], set()
    for trial, folder in enumerate(paths, 1):
        if phases(folder, True) != {'consistent': 21}:
            raise ValueError(f'IMU direction check failed for {folder}')
        obs, imu = recorded_pose(folder)
        snapshots.add((obs.tobytes(), imu.tobytes()))
        jobs.extend((trial, obs, imu, ticks, args.out, args.encoded_velocity)
                    for ticks in range(6))
    if len(snapshots) != 3:
        raise ValueError('three independent recordings required')
    args.out.mkdir(parents=True, exist_ok=False)
    passed = over_range = 0
    with (args.out/'summary.csv').open('x', newline='') as output, \
            mp.get_context('fork').Pool(2) as pool:
        writer = None
        for rows in pool.imap(simulate, jobs):
            if writer is None:
                writer = csv.DictWriter(output, fieldnames=rows[0].keys())
                writer.writeheader()
            writer.writerows(rows)
            output.flush()
            passed += all(r['result'] == 'pass' for r in rows)
            over_range += rows[0]['case_motor_over_range_samples'] > 0
    print(f'Four-axis ankle handoff: {passed}/18')
    print(f'Predicted motor speeds outside feedback range: {over_range}/18 cases '
          f'(encoded={args.encoded_velocity}). This is a separate diagnostic, not a hardware test.')
    if passed != 18:
        raise SystemExit('Ankle handoff regression. See summary.csv')


if __name__ == '__main__':
    main()
