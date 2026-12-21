"""Offline only. Use all three real initial snapshots with the corrected sensor path."""
import argparse
import csv
from collections import Counter
import multiprocessing as mp
from pathlib import Path
import numpy as np

from incident_replay import recorded_pose, run
from check_recording import phases


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('windows', type=Path)
    parser.add_argument('independent', type=Path)
    parser.add_argument('out', type=Path)
    args = parser.parse_args()
    args.out.mkdir(parents=True, exist_ok=False)
    folders = [args.windows/'switch_01', args.windows/'switch_02', args.independent/'switch_01']
    jobs, identities = [], set()
    for i, path in enumerate(folders, 1):
        if phases(path) != Counter(conflict=21) or phases(path, True) != Counter(consistent=21):
            raise SystemExit(f'entry {i}: direction checks failed')
        data, imu = recorded_pose(path)
        identities.add((data.tobytes(), imu.tobytes()))
        for variant in ('unfiltered', 'filtered'):
            for scaled in (0, 1):
                for ticks in (0, 2, 5):
                    jobs.append((i, data, imu, 'dm_l1', scaled, ticks, variant, args.out))
    if len(identities) != 3:
        raise SystemExit('three independent initial samples required')
    with (args.out/'results.csv').open('w', newline='') as f, mp.get_context('fork').Pool(2) as pool:
        writer = csv.writer(f)
        writer.writerow(('switch input reduced_speed delay_ms version jump_nm max_delta_20ms_nm '
                         'peak_tilt_deg drift_cm waist_nm motor_hits ankle_hits direct_hits elapsed_s error ankle_step_160ms_nm').split())
        results = []
        for row in pool.imap(run, jobs):
            writer.writerow(row)
            f.flush()
            ok = (np.isfinite(row[5:]).all() and row[14]==0 and row[13]==2 and row[5]<.2 and
                  row[7]<10 and row[8]<10 and row[9]<30 and row[10]==0 and row[11]==0 and row[12]==0 and
                  row[6]<20. and row[15]<10.)
            results.append(ok)
            print('pass' if ok else 'FAIL', *row, flush=True)
    print(f'Corrected IMU handoff, 2 seconds: {sum(results)}/{len(results)}')
    if len(results)!=36 or not all(results):
        raise SystemExit('incident regression failed')


if __name__ == '__main__':
    main()
