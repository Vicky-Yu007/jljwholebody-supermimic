"""Check the fixed damping matrix and the two segments of the long walk."""
import csv
import math


def rows(path, columns, expected):
    with open(path, newline='') as stream:
        records = list(csv.DictReader(stream))
    found = set()
    for r in records:
        if None in r or r['result'] != 'pass' or any(
                not v or not math.isfinite(float(v)) for k, v in r.items() if k not in ('phase', 'result')):
            raise ValueError(f'{path}: failed or non-finite row {r}')
        found.add(tuple(float(r[k]) for k in columns))
    if found != expected or len(records) != len(expected):
        raise ValueError(f'{path}: duplicate, unexpected or missing case')
    return records


if __name__ == '__main__':
    expected = {(p, d, b) for p in (-4, 0, 4)
                for d, b in ((0, 0), (20, 0), (40, 0), (0, -.05), (0, .05))}
    for r in rows('startup.csv', ['pitch_deg', 'gyro_ms', 'bias_rad_s'], expected):
        if not (float(r['feedback']) == 1 and float(r['seconds']) == 5 and
                0 <= float(r['tilt_deg']) < 50 and 0 <= float(r['exit_tilt_deg']) < 5 and
                0 <= float(r['exit_speed_m_s']) < .03 and 0 <= float(r['waist_nm']) < 30 and
                min(float(r['drift_cm']), float(r['pitch_travel_deg'])) >= 0):
            raise ValueError(f'Failed fixed startup: {r}')
    print('startup 15 / 15')
    for r in rows('straight.csv', ['push_s', 'release_s', 'end_s'], {(30, 60, 66), (66, 74, 80)}):
        if not (r['phase'] == 'ready_stopped' and 0 <= float(r['stop_s']) < 6 and
                0 <= float(r['speed_m_s']) < .03 and float(r['dx_m']) > .3 and
                float(r['peak_lateral_m']) >= abs(float(r['dy_m'])) and
                0 <= float(r['waist_nm']) < 30 and float(r['motor_cap_samples']) == 0 and
                float(r['direct_hits']) == 0):
            raise ValueError(f'Failed straight walk: {r}')
    print('straight 1 / 1 (two pushes)')
