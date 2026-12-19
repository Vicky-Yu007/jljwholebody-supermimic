"""Isolate the 5 s fixed preparation. The same C++ trim is used with/without gyro feedback."""
import argparse
import csv
import math
import sys

import numpy as np

from handoff import ct, lib, m, mj, pitched_root_pose, q, warm


def measure(pitch, delay_ms, rate_bias, fresh):
    d = mj.MjData(m)
    d.qpos[:] = q
    if pitch:
        d.qpos[:7] = pitched_root_pose(m, q, pitch)[0]
    mj.mj_forward(m, d)
    origin = d.qpos[:2].copy()
    rates, angles, drifts, tilts = [], [], [], []

    def samples(i, data):
        w, x, y, z = data.qpos[3:7]
        angles.append(math.degrees(math.asin(max(-1., min(1., 2*(w*y-z*x))))))
        tilts.append(math.degrees(math.acos(max(-1., min(1., 1.-2*(x*x+y*y))))))
        drifts.append(100*np.linalg.norm(data.qpos[:2]-origin))
        rates.append(data.qvel[4]+rate_bias)
        return rates[max(0, i-delay_ms//2)], fresh

    seconds, exit_tilt = warm(d, 5, rate_source=samples)
    samples(len(rates), d)
    lib.fixed_waist_peak.restype = ct.c_double
    waist = lib.fixed_waist_peak()
    speed = np.linalg.norm(d.qvel[:3])
    travel = np.abs(np.diff(angles)).sum()
    ok = (seconds == 5 and max(tilts) < 50 and exit_tilt < 5 and speed < .03
          and 0 <= waist < 30 and np.isfinite([travel, max(drifts)]).all())
    return [pitch, delay_ms, rate_bias, int(fresh), seconds, max(tilts), max(drifts),
            travel, exit_tilt, speed, waist, 'pass' if ok else 'fail']


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline', action='store_true',
                        help='Run the three undamped comparisons only, with identical exit criteria.')
    args = parser.parse_args()
    settings = [(0, 0, False)] if args.baseline else [
        (0, 0, True), (20, 0, True), (40, 0, True), (0, -.05, True), (0, .05, True)]
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow('pitch_deg gyro_ms bias_rad_s feedback seconds tilt_deg drift_cm '
                    'pitch_travel_deg exit_tilt_deg exit_speed_m_s waist_nm result'.split())
    failed = False
    for pitch in (0, -4, 4):
        for delay, bias, fresh in settings:
            row = measure(pitch, delay, bias, fresh)
            writer.writerow(row)
            failed |= row[-1] != 'pass'
    sys.exit(int(failed))
