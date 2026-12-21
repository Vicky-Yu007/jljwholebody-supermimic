"""Check extracted pre-switch windows, offline, with the deployed C++ equations.

Default: regression check of the original incident (conflict expected).
--require-consistent: check the configured C++ orientation conversion.
The source CSV files are read only. Never apply this twice to a calibrated topic.
"""
import argparse
import csv
from collections import Counter
from pathlib import Path
import subprocess

import numpy as np


def table(path):
    with path.open(encoding='utf-8-sig') as f:
        return list(csv.DictReader(f))


def samples(path, corrected=False):
    imu = [r for r in table(path / 'imu.csv') if -2 <= float(r['dt_s']) < 0]
    if len(imu) < 1000 or float(imu[-1]['dt_s']) < -.01 or float(imu[0]['dt_s']) > -1.9:
        raise ValueError('missing pre-switch IMU window')
    stamps = np.array([int(r['source_ns']) for r in imu], dtype=np.int64)
    if stamps[0] <= 0 or np.min(np.diff(stamps)) <= 0 or np.max(np.diff(stamps)) > 10000000:
        raise ValueError('IMU clock gap')
    data = np.array([[float(r[k]) for k in 'qw qx qy qz wx wy wz'.split()] for r in imu])
    lengths = np.linalg.norm(data[:, :4], axis=1)
    if not np.isfinite(data).all() or np.abs(lengths-1).max() > .001:
        raise ValueError('invalid IMU')
    if corrected:
        from handoff_trial import dm_l1_decode
        data[:, :4] = np.array([dm_l1_decode(q) for q in data[:, :4]])
    w, x, y, z = (data[:, :4] / lengths[:, None]).T
    g = np.stack([2*(w*y-z*x), -2*(w*x+y*z), 2*(x*x+y*y)-1], axis=1)
    return stamps, g, data[:, 4:]


def check(stamps, g, omega):
    lines = [f"{t} "+' '.join(str(a) for a in values) for t, values in
             zip(stamps, np.column_stack((g, omega)), strict=True)]
    result = subprocess.run(['./check_imu_record'], input='\n'.join(lines)+'\n',
                            text=True, check=True, capture_output=True).stdout.strip()
    if result not in ('consistent', 'conflict', 'insufficient'):
        raise RuntimeError('missing or malformed sensor check output')
    return result


def phases(path, corrected=False):
    # The online buffer starts before the extracted data. Test offsets
    # covering a complete integration period, all ending before the button.
    stamps, g, omega = samples(path, corrected)
    offsets = np.searchsorted(stamps, stamps[0] + 1_000_000*np.arange(21))
    return Counter(check(stamps[i:], g[i:], omega[i:]) for i in offsets)


def validate(path):
    stamps, g, omega = samples(path)
    flip = np.array([-1., -1., 1.])
    t = (stamps-stamps[0])*1e-9
    dg = np.cross(g, omega)
    predicted = np.cumsum(.5*(dg[1:]+dg[:-1])*np.diff(t)[:, None], axis=0)
    predicted = np.vstack((np.zeros(3), predicted))
    # Diagnostic similarities use 20 samples. The C++ check uses elapsed time.
    a = np.diff(g[::20, :2], axis=0)
    b = np.diff(predicted[::20, :2], axis=0)
    denom = np.linalg.norm(a, axis=0)*np.linalg.norm(b, axis=0)
    similarity = np.divide((a*b).sum(0), denom, out=np.full(2, np.nan), where=denom > 0)
    return (check(stamps, g, omega), check(stamps, g*flip, omega),
            check(stamps, g, omega*flip), check(stamps, g*flip, omega*flip),
            check(stamps, np.tile([0., 0., -1.], (len(g), 1)), omega*0),
            *np.round(similarity, 5))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows', type=Path)
    parser.add_argument('--require-consistent', action='store_true')
    args = parser.parse_args()
    eligible = True
    folders = sorted(args.windows.glob('switch_[0-9][0-9]'))
    if not folders:
        raise SystemExit('No incident windows found')
    for folder in folders:
        n = folder.name
        results = phases(folder, args.require_consistent)
        profile = 'DM-L1 corrected' if args.require_consistent else 'raw'
        print(f'{n}: {profile} pre-switch IMU, integration start offsets 0–20 ms: {dict(results)}',
              flush=True)
        if args.require_consistent:
            eligible &= results == Counter(consistent=21)
            continue
        r = validate(folder)
        print(f'{n}: raw={r[0]} gravity_xy_inverted={r[1]} gyro_xy_inverted={r[2]} '
              f'both_inverted={r[3]} static={r[4]} signed_similarity={r[5]:.4f}/{r[6]:.4f}')
        if (r[:5] != ('conflict', 'consistent', 'consistent', 'conflict', 'insufficient')
                or results != Counter(conflict=21)):
            raise SystemExit('Unexpected IMU check outcome for this incident')
    if not eligible:
        raise SystemExit('HOLD: pre-switch IMU conflicts or has insufficient motion data')
    if args.require_consistent:
        print('IMU internal consistency only. Physical frame and mounting still require verification.')
    else:
        print('Negative test passed. The recorded inputs remain ineligible for takeover.')
