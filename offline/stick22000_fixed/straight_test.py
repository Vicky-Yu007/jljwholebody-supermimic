"""Longer straight-line test. Use the same physics and command path as stand30."""
import argparse
import csv
import sys

import numpy as np

from stand30 import Commands, cfg, m, mj, q, tests, trial, warm


class Straight(Commands):
    def __init__(self):
        super().__init__((0, 0, 0))
        self.restart = 3300
        self.ticks = 4001

    def input_at(self, t, data):
        return 1500 <= t < 3000 or self.restart <= t < 3700


def main(trace):
    d = mj.MjData(m)
    d.qpos[:] = q
    mj.mj_forward(m, d)
    seconds, angle = warm(d, 5)
    if seconds != 5 or not angle < 5 or not np.linalg.norm(d.qvel[:3]) < .03:
        sys.exit('Unstable fixed exit')
    c = Straight()
    trial(tests[0], initial=d, peak=cfg['danc']['stick_pitch_peak_rad'],
          duration=cfg['danc']['takeover_duration_s'], release_test=c)
    z, p = np.asarray(c.rows), np.asarray(c.phases)
    if trace:
        np.savez_compressed(trace, z=z, p=p)
    if (len(z) != c.ticks or c.error or not np.isfinite(z).all() or
            not np.isfinite(c.stat).all() or p[1499] != 'ready'):
        sys.exit('Incomplete, invalid or not ready')
    writer = csv.writer(sys.stdout, lineterminator='\n')
    writer.writerow('push_s release_s end_s dx_m dy_m peak_lateral_m stop_s speed_m_s '
                    'waist_nm motor_cap_samples direct_hits phase result'.split())
    failed = False
    for i, j, k in ((1500, 3000, 3300), (3300, 3700, 4000)):
        x, y = z[k, :2] - z[i, :2]
        peak = np.max(np.abs(z[i:k+1, 1] - z[i, 1]))
        speed = np.linalg.norm(z[k-50:k+1, 36:38], axis=1).max()
        ready = np.flatnonzero(p[j:k] == 'ready_stopped')
        stop = ready[0] / 50 if ready.size else -1.
        ok = (p[k-1] == 'ready_stopped' and 0 <= stop < 6 and speed < .03 and
              x > .3 and 0 <= c.stat[2] < 30 and c.stat[3] == 0 and c.direct_hits == 0)
        writer.writerow([i/50, j/50, k/50, x, y, peak, stop, speed, c.stat[2], c.stat[3],
                         c.direct_hits, p[k-1], 'pass' if ok else 'fail'])
        failed |= not ok
    return int(failed)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--trace', help='Optional output .npz path for plotting')
    sys.exit(main(parser.parse_args().trace))
