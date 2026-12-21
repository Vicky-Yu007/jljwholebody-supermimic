"""Inspect all distinct 5 s fixed starts through the same IMU direction check.
This is an offline sensor gate test, separate from the post-entry controller tests.
"""
import subprocess

import numpy as np
from handoff import CASES, SCENARIOS, m, mj, pitched_root_pose, q, warm


def gate(data):
    raw = ''.join(' '.join(map(str, row))+'\n' for row in data)
    return subprocess.run(['./check_imu_record'], input=raw, text=True,
                          check=True, capture_output=True).stdout.strip()


def run(a, b, rate):
    d = mj.MjData(m)
    d.qpos[:] = q
    d.qpos[:7] = pitched_root_pose(m, q, a, b)[0]
    d.qvel[4] = rate
    mj.mj_forward(m, d)
    rows = []
    def collect(i, state):
        mat = np.empty(9)
        mj.mju_quat2Mat(mat, state.qpos[3:7])
        rows.append([1_000_000_000 + i * 2_000_000, *(-mat[6:]), *state.qvel[3:6]])
        return state.qvel[4], True
    seconds, tilt = warm(d, rate_source=collect)
    if seconds != 5 or tilt > 5:
        raise RuntimeError(f'fixed failed {a,b,rate,seconds,tilt}')
    # Use the last 501 samples. Compare with a single-axis defect in the
    # exact same trace, without making any change to the simulated dynamics.
    data = np.array(rows[-501:], dtype=object)
    result = [gate(data)]
    for idx in (4, 5):
        inverted = data.copy()
        inverted[:,idx] *= -1
        result.append(gate(inverted))
    result.append(gate(data[:450]))
    print(a, b, rate, *result, flush=True)
    return result == ['consistent', 'conflict', 'conflict', 'insufficient']


if __name__ == '__main__':
    poses = {(a,b,rate) for _,a,b,rate,_ in CASES}
    poses.update((row[1],row[2],0.) for row in SCENARIOS)
    poses.add((-1,0,0.))
    print('pitch roll pitch_rate nominal gyro_x_reversed gyro_y_reversed short_window')
    verdict = [run(*pose) for pose in sorted(poses)]
    print(f'IMU direction checks {sum(verdict)}/{len(poses)}')
    if not all(verdict):
        raise SystemExit(1)
