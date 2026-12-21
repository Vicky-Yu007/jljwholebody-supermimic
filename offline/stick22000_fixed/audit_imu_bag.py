"""Summarize a closed SQLite ROS 2 bag. No ROS node or playback.
Requires system rclpy, sensor_msgs, NumPy and SciPy. Reads /imu/data only.
Do not point this diagnostic at an actively recorded bag.
"""
import argparse
import contextlib
from pathlib import Path
import shutil
import sqlite3
import tempfile

import numpy as np
from rclpy.serialization import deserialize_message
from scipy.spatial.transform import Rotation
from sensor_msgs.msg import Imu


def load(source):
    source = source.resolve(strict=True)
    wal = Path(str(source) + '-wal')
    def signature():
        return [(f.stat().st_size, f.stat().st_mtime_ns)
                for f in (source, wal) if f.exists()]
    before = signature()
    with tempfile.TemporaryDirectory() as work:
        # If SQLite still has uncheckpointed samples, read a private copy.
        if wal.exists():
            for f in (source, wal):
                shutil.copyfile(f, Path(work)/f.name)
            uri = (Path(work)/source.name).as_uri() + '?mode=rw'
        else:
            uri = source.as_uri() + '?mode=ro&immutable=1'
        with contextlib.closing(sqlite3.connect(uri, uri=True)) as db:
            if db.execute('pragma quick_check').fetchall() != [('ok',)]:
                raise ValueError('incomplete SQLite bag')
            ids = db.execute("SELECT id FROM topics WHERE name='/imu/data' "
                             "AND type='sensor_msgs/msg/Imu' AND serialization_format='cdr'").fetchall()
            if len(ids) != 1:
                raise ValueError('expected a single CDR /imu/data stream')
            n = db.execute('SELECT count(*) FROM messages WHERE topic_id=?', ids[0]).fetchone()[0]
            t, x = np.empty(n, dtype=np.int64), np.empty((n, 10))
            for k, (blob,) in enumerate(db.execute(
                    'SELECT data FROM messages WHERE topic_id=? ORDER BY timestamp,id', ids[0])):
                msg = deserialize_message(blob, Imu)
                t[k] = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
                q, w, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
                x[k] = q.x, q.y, q.z, q.w, w.x, w.y, w.z, a.x, a.y, a.z
    if before != signature():
        raise ValueError('source changed during read')
    return t, x


def metrics(t, x):
    if (len(t)<1000 or not np.isfinite(x).all() or t[0]<=0 or np.any(np.diff(t)<=0)
            or np.max(np.abs(np.linalg.norm(x[:, :4], axis=1)-1.))>.001):
        raise ValueError('invalid samples or timestamps')
    q, gyro, acc = x[:, :4], x[:, 4:7], x[:, 7:]
    dt = np.diff(t)
    idx = np.arange(0, len(t)-21, 20)
    elapsed = t[idx+20]-t[idx]
    good = np.r_[0, np.cumsum(dt>10_000_000)]
    i = idx[(elapsed>16e6) & (elapsed<24e6) & (good[idx+20]==good[idx])]
    if not len(i):
        raise ValueError('missing contiguous windows')
    sec = ((t[i+20]-t[i])*1.e-9)[:, None]
    integral = np.vstack((np.zeros(3), np.cumsum(.5e-9*(gyro[1:]+gyro[:-1])*dt[:, None], axis=0)))
    rate = (integral[i+20]-integral[i])/sec
    print('samples', len(t), 'gaps>10ms', int(sum(dt>10e6)))
    # This diagnostic compares alternatives, independent of the C++ decoder.
    for label, signs in [('raw', [1,1,1,1]), ('xy', [-1,-1,1,1]), ('inverse', [-1,-1,-1,1])]:
        d = (Rotation.from_quat(q[i]*signs).inv()*Rotation.from_quat(q[i+20]*signs)).as_rotvec()/sec
        norm = np.linalg.norm(rate, axis=0)*np.linalg.norm(d, axis=0)
        score = np.divide(np.sum(d*rate, axis=0), norm, out=np.full(3,np.nan), where=norm>0)
        print(label, 'signed cosines XYZ', score.round(4))
    # In quiet intervals the specific force should point opposite gravity.
    up = Rotation.from_quat(q).as_matrix()[:,2,:2]
    cuts = np.flatnonzero(np.diff((t-t[0])//1_000_000_000))+1
    errors = []
    for block in np.split(np.arange(len(t)), cuts):
        if (len(block)<980 or np.max(np.diff(t[block]))>=10e6
                or np.quantile(np.linalg.norm(gyro[block], axis=1), .95)>=.25
                or np.std(acc[block], axis=0).max()>=.12
                or abs(np.linalg.norm(acc[block].mean(axis=0))-9.81)>=.25):
            continue
        a = acc[block,:2].mean(axis=0)
        b = 9.81*up[block].mean(axis=0)
        errors.append([np.linalg.norm(a-b), np.linalg.norm(a+b)])
    if not errors:
        raise ValueError('no quiet intervals to distinguish attitude and rate signs')
    print('quiet intervals', len(errors), 'median horizontal residual raw/xy (m/s^2)',
          np.median(errors, axis=0).round(5))


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('db3', nargs='+', type=Path)
    for n, path in enumerate(parser.parse_args().db3, 1):
        print('Recording', n, flush=True)
        metrics(*load(path))
