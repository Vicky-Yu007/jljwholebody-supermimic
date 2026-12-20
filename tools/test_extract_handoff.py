#!/usr/bin/python3
"""Offline test. Real ROS 2 CDR messages in a temporary minimal rosbag2 schema."""
import csv
import sqlite3
import subprocess
import sys
import tempfile
import unittest
from contextlib import closing
from pathlib import Path

from rcl_interfaces.msg import Log
from rclpy.serialization import serialize_message
from sensor_msgs.msg import Imu, JointState, Joy
from std_msgs.msg import String

T0 = 1_800_000_000_000_000_013
SECOND = 1_000_000_000


def rows(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


class TestHandoff(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root = Path(tmp.name)
        self.bag = self.root / "bag"
        self.bag.mkdir()
        self.path = self.bag / "bag_0.db3"

    def fixture(self, times=(T0,), blocked=False, short=False):
        imu = Imu()
        imu.header.stamp.sec = 100
        imu.orientation.w = 1.0
        joints = JointState(name=[f"joint{i}" for i in range(29)], position=[0.0]*29,
                            velocity=[0.0]*29, effort=[2.5]*29)
        joy = Joy(axes=[0., -1., 0., 0., 0.], buttons=[0, 0, 1, 0, 0, 1])
        log = Log(name="jljwholebody_deploy", msg="Mode transition: fixed -> danc (RB + X)")
        with closing(sqlite3.connect(self.path)) as db, db:
            db.executescript("""
                CREATE TABLE topics(id INTEGER PRIMARY KEY, name TEXT, type TEXT, serialization_format TEXT);
                CREATE TABLE messages(id INTEGER PRIMARY KEY, topic_id INTEGER, timestamp INTEGER, data BLOB);
            """)
            db.executemany("INSERT INTO topics VALUES (?, ?, ?, 'cdr')", [
                (1, "/deploy/mode", "std_msgs/msg/String"), (2, "/rosout", "rcl_interfaces/msg/Log"),
                (3, "/imu/data", "sensor_msgs/msg/Imu"), (4, "/deploy/joint_states", "sensor_msgs/msg/JointState"),
                (5, "/joy", "sensor_msgs/msg/Joy")])

            def add(topic, stamp, msg):
                db.execute("INSERT INTO messages VALUES (NULL, ?, ?, ?)", (topic, stamp, serialize_message(msg)))

            for t in times:
                add(1, t - 3*SECOND, String(data="fixed"))
                if blocked:
                    add(1, t - SECOND, String(data="passive"))
                add(2, t - 1, log)
                add(1, t, String(data="danc"))
                add(1, t + 1, String(data="danc"))
                for i in range(-41, 10 if short else 42):
                    for topic, msg in enumerate([imu, joints, joy], 3):
                        add(topic, t + i*50_000_000, msg)

    def extract(self, expected):
        old = set(self.root.glob("handoff_*"))
        before = {p.name: p.read_bytes() for p in self.bag.iterdir()}
        result = subprocess.run([sys.executable, str(Path(__file__).with_name("extract_handoff.py")), str(self.bag)],
                                text=True, capture_output=True, timeout=30)
        self.assertEqual(result.returncode, expected, result.stdout + result.stderr)
        self.assertEqual(before, {p.name: p.read_bytes() for p in self.bag.iterdir()})
        if expected != 1:
            out, = set(self.root.glob("handoff_*")) - old
            return out

    def test_two_exact_windows(self):
        self.fixture((T0, T0 + 5*SECOND))
        out = self.extract(0)
        self.assertEqual(len(list(out.glob("switch_*"))), 2)
        for i in (1, 2):
            switch = out / f"switch_{i:02d}"
            imu = rows(switch / "imu.csv")
            self.assertEqual(len(imu), 81)
            self.assertEqual([float(r["dt_s"]) for r in imu[::40]], [-2., 0., 2.])
            self.assertEqual(int(imu[40]["bag_ns"]), T0 + (i-1)*5*SECOND)
            self.assertEqual(int(imu[40]["source_ns"]), 100*SECOND)
            self.assertEqual(len(rows(switch / "joints.csv")), 81*29)
            self.assertEqual(rows(switch / "joy.csv")[0]["RB"], "1")
            self.assertEqual(rows(switch / "events.csv")[0]["topic"], "/rosout")
        self.assertNotEqual(out, self.extract(0))

    def test_rejected_switch(self):
        self.fixture(blocked=True)
        out = self.extract(2)
        self.assertTrue(rows(out / "all_events.csv"))
        self.assertFalse(list(out.glob("switch_*")))

    def test_short_recording(self):
        self.fixture(short=True)
        out = self.extract(3)
        self.assertIn("窗口首尾", (out / "switch_01/summary.txt").read_text(encoding="utf-8"))

    def test_missing_bag_and_unmerged_wal(self):
        self.extract(1)
        self.fixture()
        Path(str(self.path) + "-wal").write_bytes(b"pending")
        self.extract(1)


if __name__ == "__main__":
    unittest.main()
