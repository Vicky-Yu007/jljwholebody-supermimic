"""Release one tick past each of six stop seams; measure both stops in MuJoCo."""
import csv
import multiprocessing as mp
import sys
import numpy as np
from handoff import tests, warm, trial, q, m, mj, lib, ct, pitched_root_pose


class Commands:
    def __init__(self, seam):
        self.release = 250 + (seam - 195) + 246 + 1
        self.phases = []
        self.pos = []
        self.speed = []
        self.frames = []

    def input_at(self, tick, data):
        return 250 <= tick < self.release or 1150 <= tick < 1550

    def observe(self, tick, phase, data, frame):
        self.frames.append(frame)
        self.phases.append(phase)
        self.pos.append(data.qpos[:2].copy())
        self.speed.append(np.linalg.norm(data.qvel[:2]))

    def stop(self, t, end):
        # First ready_stopped sample with a preceding half second at <3 cm/s.
        for i in range(t+25, min(end, len(self.pos))):
            if self.phases[i]=='ready_stopped' and max(self.speed[i-24:i+1])<.03:
                return (i-t)*.02, np.linalg.norm(self.pos[i]-self.pos[t])
        return float('nan'), float('nan')


def run(pair):
    case, seam = pair
    c = Commands(seam)
    d = mj.MjData(m)
    d.qpos[:] = q
    d.qpos[:7] = pitched_root_pose(m, q, -1, 0)[0]
    mj.mj_forward(m,d)
    elapsed,angle = warm(d)
    lib.fixed_waist_peak.restype = ct.c_double
    stand = lib.fixed_waist_peak()
    if elapsed!=5 or angle>=5 or np.linalg.norm(d.qvel[:3])>=.03:
        return [case,seam,'fixed_fail']
    if case!='fixed':
        d.qpos[:7]=pitched_root_pose(m,d.qpos.copy(),float(case[5:]),0)[0]
        mj.mj_forward(m,d)
    args = next(a for a in tests if a[0]==case)
    row = trial(args,initial=d,peak=-.04,duration=1.,release_test=c)
    if row[0]!=37 or row[3]:
        return [case,seam,'early_end']
    a,b=c.stop(c.release,1150)
    e,f=c.stop(1550,1850)
    progress=c.pos[c.release][0]-c.pos[249][0]
    restart=c.pos[1549][0]-c.pos[1149][0]
    waist=max(stand,row[4+17])
    # The walking cursor only wraps at 727 (subtract 246). Earlier seams
    # are reached in the second stride before that wrap.
    prior_frame=c.frames[c.release-1]
    expected = seam + 246 if seam + 246 < 727 else seam
    ok=(row[12]=='pass' and row[14]=='ready_stopped' and prior_frame==expected
        and a<6 and e<6 and progress>.5 and restart>.3 and waist<30
        and row[4+18]==0 and row[4+28]==0)
    return [case,seam,'pass' if ok else 'fail',a,b,e,f,progress,restart,waist,prior_frame]


if __name__=='__main__':
    pairs=[(case,seam) for case in ('fixed','pitch-4','pitch+4') for seam in (423,443,454,471,499,515)]
    writer=csv.writer(sys.stdout)
    writer.writerow('case seam result stop1_s distance1_m stop2_s distance2_m walk_m restart_m waist_nm prior_frame'.split())
    with mp.get_context('fork').Pool(5) as pool:
        rows=list(pool.imap(run,pairs))
    writer.writerows(rows)
    sys.exit(int(any(row[2]!='pass' for row in rows)))
