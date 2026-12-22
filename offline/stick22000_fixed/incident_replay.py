"""Two t0-seeded incident replays. From t=0 no measured trajectories are injected.

With contradictory signs both versions are forced through the physics model
for diagnostic purposes only. The deployed gate must reject this input. The new C++ check is tested with check_recording.py.
There is no ROS, CAN, or gamepad input in these tests.
"""
import argparse
import csv
import ctypes as ct
import math
import multiprocessing as mp
from pathlib import Path

import numpy as np

from handoff import m, mj, q, joints
from handoff_trial import (Native, cap, ids, kd, kp, lib, lo, hi, offset, direct,
                           support_snapshot, support_weight, weight, dm_l1_decode, sensor_rotation, capture_fixed)
from check_recording import table, validate


def configure_ankle_encoding(enabled):
    """Configure only the current offline worker."""
    from handoff_trial import motors
    for side in ('right', 'left'):
        for index in (1, 2):
            bounds = motors[f'{side}_ankle_parallel_{index}']['limits']
            if (bounds['velocity_min'], bounds['velocity_max']) != (-10., 10.):
                raise ValueError('Ankle velocity encoding differs from the tested profile')
    lib.set_ankle_velocity_encoding.argtypes = [ct.c_int]
    lib.set_ankle_velocity_encoding.restype = None
    lib.set_ankle_velocity_encoding(int(enabled))
    lib.ankle_motor_speed_peak.restype = ct.c_double
    lib.ankle_speed_over_range.restype = ct.c_uint


def recorded_pose(path):
    rows = table(path / 'joints.csv')
    imu = table(path / 'imu.csv')
    joy = table(path / 'joy.csv')
    commands = [float(r['axis1_raw']) for r in joy if 0 <= float(r['dt_s']) <= 2]
    if len(commands)<90 or not np.all(np.abs(commands)<.15):
        raise ValueError('unexpected stick input')
    if not joy or len(rows) % 29 or any(r['joint'] != joints[i % 29]['name']
                                       for i, r in enumerate(rows)):
        raise ValueError('incomplete or disordered joint states')
    i = max(i for i in range(0, len(rows), 29) if float(rows[i]['dt_s']) <= 0.)
    snapshot = rows[i:i+29]
    if len({r['bag_ns'] for r in snapshot}) != 1 or float(snapshot[0]['dt_s']) < -.015:
        raise ValueError('stale or incoherent initial sample')
    sample = next(r for r in reversed(imu) if float(r['dt_s']) <= 0.)
    if float(sample['dt_s']) < -.003:
        raise ValueError('stale initial IMU')
    obs = np.array([[float(r[k]) for k in ('position_rad', 'velocity_rad_s', 'logical_effort_Nm')]
                    for r in snapshot])
    imu0 = np.array([float(sample[k]) for k in 'qw qx qy qz wx wy wz'.split()])
    if not np.isfinite(obs).all() or not np.isfinite(imu0).all():
        raise ValueError('non-finite sample')
    return obs, imu0


def initial(obs, imu0, signal, scale):
    d = mj.MjData(m)
    d.qpos[:] = q
    d.qpos[7:], d.qvel[6:] = obs[:, 0], obs[:, 1]/scale
    d.qpos[3:7], d.qvel[3:6] = imu0[:4], imu0[4:]
    if signal == 'dm_l1':
        d.qpos[3:7] = dm_l1_decode(imu0[:4])
    elif signal == 'gyro_xy':
        d.qvel[3:5] *= -1.
    elif signal == 'gravity_xy':
        d.qpos[4:6] *= -1.
    # No root translation or harness wrench was recorded. Place the lowest
    # sole capsule at z=0. Preserve the measured joint angles and heading.
    mj.mj_forward(m, d)
    feet = [i for i in range(m.ngeom) if '_foot' in m.geom(i).name
            and m.geom(i).name.endswith('_collision')]
    assert len(feet) == 10 and np.all(m.geom_type[feet] == mj.mjtGeom.mjGEOM_CAPSULE)
    d.qpos[2] -= np.min(d.geom_xpos[feet, 2]-m.geom_size[feet, 0]
                         -m.geom_size[feet, 1]*abs(d.geom_xmat[feet, 8]))
    mj.mj_forward(m, d)
    return d


def run(job, *, ankle_trace=None):
    rec, obs, imu0, signal, scaled, ticks, variant, out = job
    scale = np.ones(29)
    if scaled:  # Approximate sensitivity test, not a firmware calibration.
        scale[:12] = [.6, .6, .6, .6, .5, .5]*2
        scale[12:15] = .6
        scale[15:] = [.56, .56, .5, .5, .6, .6, .6]*2
    d = initial(obs, imu0, signal, scale)
    before = obs[:, 2].copy()
    start = d.qpos.copy()
    damping = kd.copy()
    damping[[5, 11]] = 1.25
    damping[12:15] = 5.
    correction = support_snapshot(before, obs[:, 1], kp, damping)
    if variant == 'old':
        correction.fill(0.)
    controller = original if variant == 'old' else lib
    controller.reset_observer()
    if variant != 'old':
        capture_fixed(before, obs[:, 1], kp, damping)
    direct_hits = 0
    engine = Native(Path.cwd(), 1)
    engine.reset()
    engine.feedback_ms = ticks * 2
    tau, demand, stats, rotation = np.zeros(29), np.zeros(29), np.zeros(94), np.empty(9)
    history, trace = [], []
    peak = drift = 0.
    # Only for the new incident check. The historical controls keep their
    # unfiltered inputs. Approximate the ROS callback at 500 Hz physics rate.
    smooth_q, smooth_w = d.qpos[3:7].copy(), d.qvel[3:6].copy()
    alpha = 1. - math.exp(-2.*math.pi*20.*.002)
    err = 0
    prev_ankle=before[[4,10]].copy()
    max_step=0.
    try:
        for step in range(1001):
            t = .002 * step
            mj.mju_quat2Mat(rotation, d.qpos[3:7])
            tilt = math.degrees(math.acos(np.clip(rotation[8], -1., 1.)))
            peak = max(tilt, peak)
            drift = max(drift, np.linalg.norm(d.qpos[:2]-start[:2])*100)
            if tilt >= 50 or d.qpos[2] < .4 or not np.isfinite(d.qpos).all():
                err = 98
                break
            if step == 1000:
                break
            history.append((d.qpos[7:].copy(), d.qvel[6:] * scale))
            p, v = history[max(0, step-ticks)]
            gyro = d.qvel[3:6]
            if signal == 'dm_l1':
                sensor_rotation(d.qpos[3:7], rotation)
                if variant == 'filtered':
                    # Shortest-arc quaternion interpolation, then gyro LPF.
                    q1 = d.qpos[3:7].copy()
                    if smooth_q @ q1 < 0:
                        q1 *= -1.
                    angle = math.acos(min(1., float(smooth_q @ q1)))
                    if angle < 1e-7:
                        smooth_q += alpha*(q1-smooth_q)
                    else:
                        smooth_q = (smooth_q*math.sin((1.-alpha)*angle) +
                                    q1*math.sin(alpha*angle))/math.sin(angle)
                    smooth_q /= np.linalg.norm(smooth_q)
                    smooth_w += alpha*(gyro-smooth_w)
                    gyro = smooth_w
                    mj.mju_quat2Mat(rotation, smooth_q)
            if step % 10 == 0:
                state = np.r_[p, v, gyro, -rotation[6:9], math.atan2(rotation[3], rotation[0])]
                if signal == 'dm_l1' and variant == 'filtered':
                    # Pair the filtered input with the same corrected sample
                    # for the policy only. Tests of legacy inputs stay separate.
                    sampled = np.empty(9)
                    sensor_rotation(d.qpos[3:7], sampled)
                    state = np.r_[state, d.qvel[3:6], -sampled[6:9],
                                  math.atan2(sampled[3], sampled[0])]
                if signal == 'gyro_xy' and variant != 'aligned_hypothesis':
                    state[58:60] *= -1
                if signal == 'gravity_xy' and variant != 'aligned_hypothesis':
                    state[61:63] *= -1
                if step:
                    for j in (4, 5, 10, 11, 13, 14):
                        state[j], state[j+29] = stats[7+j], stats[36+j]
                tar, phase, frame = engine.infer(state[None], 0.)
                assert frame[0] == 0 and phase[0] == 'standing'
            ref = start[7:] + weight(t, 1.) * (tar[0]-start[7:])
            ref += support_weight(t) * correction
            ref[[4, 10]] += offset(t, 1., -.04)
            err = controller.step(p, v, np.clip(ref, lo, hi), kp, damping, cap, tau, stats, demand, ticks)
            if err or not np.isfinite(tau).all():
                err = err or 99
                break
            if ankle_trace is not None:
                # Logical torques after the parallel transmission and MIT quantization.
                axes = [4, 5, 10, 11]
                ankle_trace.append([t, *tau[axes], *d.qpos[7:][axes], *d.qvel[6:][axes]])
            ankle=tau[[4,10]]
            if t<=.16:
                max_step=max(max_step, np.max(np.abs(ankle-prev_ankle)))
            prev_ankle=ankle
            direct_hits += np.count_nonzero(abs(tau[direct])>=cap[direct]-.031)
            trace.append([t, tilt, drift, math.degrees(math.asin(-rotation[6])),
                          math.degrees(math.atan2(rotation[7], rotation[8])),
                          *tau[[3, 9, 4, 10]], max(abs(tau[:15]-before[:15]))])
            d.ctrl[:] = tau[ids]
            mj.mj_step(m, d)
    finally:
        engine.close()
    if not trace:
        raise RuntimeError(f'no finite command, error {err}')
    if ankle_trace is None and not scaled and ticks == 0:
        np.savetxt(out/f'{rec}_{signal}_{variant}.csv', trace, delimiter=',', comments='',
                   header='dt_s,tilt_deg,peak_drift_cm,pitch_deg,roll_deg,rk,lk,ra,la,delta_nm')
    return [rec, signal, scaled, ticks*2, variant, trace[0][-1], max(x[-1] for x in trace[:10]),
            peak, drift, stats[2], stats[3], stats[6], direct_hits, t, err] + ([max_step] if signal=="dm_l1" else [])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows', type=Path)
    parser.add_argument('out', type=Path)
    parser.add_argument('--baseline-mit', required=True, type=Path,
                        help='Trusted original mit.so from the unmodified recorded revision')
    args = parser.parse_args()
    global original
    original = ct.CDLL(str(args.baseline_mit.resolve(strict=True)))
    original.step.argtypes = lib.step.argtypes
    original.reset_observer.restype = None
    if original.setup() != 0:
        raise SystemExit('baseline MIT/parallel setup failed')
    args.out.mkdir(parents=True, exist_ok=False)
    jobs = []
    for n in (1, 2):
        path = args.windows / f'switch_{n:02}'
        check = validate(path)
        print(f'Switch {n}, pre-entry IMU guard: {check}')
        if check[:5] != ('conflict', 'consistent', 'consistent', 'conflict', 'insufficient'):
            raise SystemExit('incident guard result changed')
        data, imu = recorded_pose(path)
        for signal in ('clean', 'gyro_xy', 'gravity_xy'):
            for scaled in (0, 1):
                for delay in (0, 2, 5):
                    for variant in ('old', 'support', 'aligned_hypothesis'):
                        if variant == 'aligned_hypothesis' and signal == 'clean':
                            continue
                        jobs.append((n, data, imu, signal, scaled, delay, variant, args.out))
    records = []
    with (args.out/'results.csv').open('w', newline='') as f, mp.get_context('fork').Pool(3) as pool:
        writer = csv.writer(f)
        writer.writerow(('switch input reduced_speed delay_ms version jump_nm max_delta_20ms_nm '
                         'peak_tilt_deg drift_cm waist_nm motor_hits ankle_hits direct_hits elapsed_s error').split())
        for row in pool.imap(run, jobs):
            writer.writerow(row)
            f.flush()
            records.append(row)
    clean = [r for r in records if r[1]=='clean' and r[4]=='support']
    counterfactual = [r for r in records if r[4]=='aligned_hypothesis']
    for name, group in [('clean', clean), ('aligned_hypothesis', counterfactual)]:
        valid = [r for r in group if np.isfinite(r[5:]).all() and r[-1]==0 and r[-2]==2
                 and r[5]<.2 and r[7]<10 and r[8]<10 and r[9]<30 and r[10]==0 and r[12]==0]
        print(f'{name}: {len(valid)}/{len(group)}')
    print('Historical negative control: unmodified inputs failed direction consistency. '
          'Counterfactual sensor changes cannot identify the mounted axes.')
    if len(records)!=96 or len(clean)!=12 or len(counterfactual)!=24 or not all(np.isfinite(r[5:]).all() and r[-1]==0 and r[-2]==2
        and r[5]<.2 and r[7]<10 and r[8]<10 and r[9]<30 and r[10]==0 and r[12]==0 for r in clean+counterfactual):
        raise SystemExit('additional incident dynamics check failed')


if __name__ == '__main__':
    main()
