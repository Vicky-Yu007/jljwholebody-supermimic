"""Check completeness and independently evaluate the 33-row stand/walk audit."""
import argparse
import csv
import math
import sys

# (policy input age, target age, IMU pitch bias, motor feedback age).
# Times are milliseconds, angles are degrees. Each case begins after fixed.
SETTINGS = (
    (0, 0, 0, 0), (0, 0, 0, 10), (20, 20, 0, 0),
    *((20, target, imu, feedback) for target in (0, 20)
      for imu, feedback in ((-1, 4), (1, 4), (-2, 10), (2, 10))),
)
CASES = [(pitch, *setting) for setting in SETTINGS for pitch in (0, 4, -4)]
PAUSE_CASES = [(0, 0, 0, 0, 0), (-4, 20, 20, -2, 10), (4, 20, 20, 2, 10)]
KEY = 'pitch_deg sensor_ms target_ms imu_deg motor_ms'.split()
FIELDS = KEY + (
    'fixed_s fixed_exit_deg fixed_waist_nm completed_s error peak_tilt2_deg drift2_cm '
    'peak_stand_deg last_stand_speed_m_s max_tilt_deg min_height_m ankle_cap_axis_samples '
    'motor_cap_samples waist_nm direct_hits dx1_m dy1_m stop1_s speed1_m_s '
    'dx2_m dy2_m stop2_s speed2_m_s'
).split()
PHASES = 'phase_before_push phase_before_restart last_phase'.split()
FLAGS = 'motion motors result reasons'.split()
DIAGNOSTICS = ['last_stand_joint_speed_rad_s', 'last_stand_max_abs_dy_m']


def evaluate(row, long_pause=False):
    """Keep the original 30 s criteria and report the separate 44-case motor limits."""
    r = {k: float(row[k]) for k in FIELDS}
    motion, motors = [], []
    if not all(math.isfinite(x) for x in r.values()):
        motion.append('invalid_or_missing')
    if not 0 <= r['peak_tilt2_deg'] <= r['peak_stand_deg'] <= r['max_tilt_deg'] or r['drift2_cm'] < 0:
        motion.append('inconsistent_peaks')
    if any(k in row and not (math.isfinite(float(row[k])) and float(row[k]) >= 0) for k in DIAGNOSTICS):
        motion.append('invalid_diagnostics')
    if r['fixed_s'] != 5 or not 0 <= r['fixed_exit_deg'] < 50:
        motion.append('fixed_failed')
    if r['completed_s'] != (86 if long_pause else 62) or r['error'] != 0:
        motion.append('early_end_or_control_error')
    if not 0 <= r['max_tilt_deg'] < 50 or not r['min_height_m'] >= .4:
        motion.append('tilt_or_height')
    if not 0 <= r['last_stand_speed_m_s'] < .03:
        motion.append('stand_speed')
    if row['phase_before_push'] != 'ready':
        motion.append('not_ready')
    for i, phase in enumerate(('phase_before_restart', 'last_phase'), 1):
        if not r[f'dx{i}_m'] > .3:
            motion.append(f'low_progress_{i}')
        if not 0 <= r[f'stop{i}_s'] < 6 or row[phase] != 'ready_stopped':
            motion.append(f'not_stopped_{i}')
        if not 0 <= r[f'speed{i}_m_s'] < .03:
            motion.append(f'stop_speed_{i}')
    for field in ('fixed_waist_nm', 'waist_nm'):
        if not 0 <= r[field] < 30:
            motors.append(field)
    # Logical ankle clipping is diagnostic; it is not parallel motor saturation.
    if r['ankle_cap_axis_samples'] < 0 or not r['ankle_cap_axis_samples'].is_integer():
        motors.append('invalid_ankle_count')
    for field in ('motor_cap_samples', 'direct_hits'):
        if r[field] != 0:
            motors.append(field)
    return dict(motion='fail' if motion else 'pass', motors='fail' if motors else 'pass',
                result='fail' if motion or motors else 'pass', reasons='|'.join(motion + motors))


def main(path, long_pause=False):
    cases = PAUSE_CASES if long_pause else CASES
    with open(path, newline='') as stream:
        reader = csv.DictReader(stream)
        required = FIELDS + PHASES + FLAGS
        # A previous export without the two additional diagnostics is still valid.
        if reader.fieldnames not in (required, required + DIAGNOSTICS):
            sys.exit('Unexpected stand30 header or missing columns')
        rows = list(reader)
    if any(None in row or any(v is None or (not v.strip() and k != 'reasons')
                              for k, v in row.items()) for row in rows):
        sys.exit('Malformed or truncated stand30 row')
    if len(rows) != len(cases) or {tuple(int(r[k]) for k in KEY) for r in rows} != set(cases):
        sys.exit('Incomplete or mismatched stand test matrix')
    for row in rows:
        flags = evaluate(row, long_pause)
        if any(flags[k] != row[k] for k in FLAGS):
            sys.exit('Inconsistent verdict: ' + str(row))
        if flags['result'] != 'pass':
            print('FAIL', *(row[k] for k in KEY), flags['reasons'])
    for key in FLAGS[:3]:
        print(key, sum(r[key] == 'pass' for r in rows), '/', len(cases))
    return int(any(r['result'] != 'pass' for r in rows))


if __name__ == '__main__':
    try:
        parser = argparse.ArgumentParser()
        parser.add_argument('path', nargs='?')
        parser.add_argument('--long-pause', action='store_true')
        args = parser.parse_args()
        default = 'longpause.csv' if args.long_pause else 'stand30.csv'
        sys.exit(main(args.path or default, args.long_pause))
    except (ValueError, csv.Error) as exc:
        sys.exit(f'Invalid stand30 CSV: {exc}')
