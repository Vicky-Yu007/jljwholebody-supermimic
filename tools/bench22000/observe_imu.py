#!/usr/bin/python3
"""Isolated IMU receiver. No device configuration, ROS motor nodes or CAN transmission."""

import csv
import math
import os
import signal
import statistics as stats
import subprocess
import sys
import tempfile
import time
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String

imu = os.environ["IMU"]
if (
    Path(imu).parent != Path("/dev/serial/by-id")
    or not Path(imu).match("usb-DM-Tech_DM-IMU-L1_*-if00")
    or not Path(imu).is_char_device()
):
    sys.exit("请核对 DM-IMU-L1 设备路径")
if subprocess.run(["fuser", "-s", imu]).returncode != 1:
    sys.exit("IMU 已被占用，请勿重复启动。")
root = Path(os.environ["R"])
out = Path(tempfile.mkdtemp(prefix="postbridge_", dir=root))
exe = Path.cwd() / "install/dm_imu/lib/dm_imu/dm_imu_node"
if not exe.is_file():
    sys.exit("请在此仓库构建 dm_imu")
os.environ.update(ROS_LOCALHOST_ONLY="1", ROS_DOMAIN_ID="173", ROS_LOG_DIR=str(out / "ros"))
rclpy.init()
n = rclpy.create_node("measure_standing_imu", enable_rosout=False)
topic = "/bench_imu_" + os.urandom(8).hex()
rows = []
status = []


def sample(m):
    q = m.orientation
    g = m.angular_velocity
    a = m.linear_acceleration
    if not 0.99 <= math.hypot(q.w, q.x, q.y, q.z) <= 1.01:
        raise ValueError("IMU 四元数无效")
    roll = math.degrees(math.atan2(2 * (q.w * q.x + q.y * q.z), 1 - 2 * (q.x * q.x + q.y * q.y)))
    pitch = math.degrees(math.asin(min(1, max(-1, 2 * (q.w * q.y - q.z * q.x)))))
    tilt = math.degrees(math.acos(min(1, max(-1, 1 - 2 * (q.x**2 + q.y**2)))))
    rows.append(
        [
            time.monotonic(),
            m.header.stamp.sec * 1000000000 + m.header.stamp.nanosec,
            roll,
            pitch,
            tilt,
            math.hypot(g.x, g.y, g.z),
            g.x,
            g.y,
            g.z,
            a.x,
            a.y,
            a.z,
        ]
    )


n.create_subscription(Imu, topic + "/data", sample, qos_profile_sensor_data)
n.create_subscription(String, topic + "/status", lambda m: status.append(m.data), 10)
print("目录", out, flush=True)
with open(out / "driver.log", "w") as log:
    p = subprocess.Popen(
        [
            str(exe),
            "--ros-args",
            "-p",
            "port:=" + imu,
            "-p",
            "baud:=921600",
            "-p",
            "configure_on_start:=false",
            "-p",
            "save_configuration:=false",
            "-p",
            "imu_topic:=" + topic + "/data",
            "-p",
            "status_topic:=" + topic + "/status",
        ],
        stdout=log,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    try:
        start = time.monotonic()
        while time.monotonic() - start < 5 and not rows and p.poll() is None:
            rclpy.spin_once(n, timeout_sec=0.05)
        if not rows:
            sys.exit("未收到 IMU 数据，请核对 " + str(out / "driver.log"))
        t0 = rows[0][0]
        for sec in range(1, 31 if sys.argv[1:] == ["--free"] else 11):
            while time.monotonic() < t0 + sec and p.poll() is None:
                rclpy.spin_once(n, timeout_sec=0.02)
            batch = [row for row in rows if t0 + sec - 1 <= row[0] < t0 + sec]
            if not batch:
                sys.exit("IMU 数据中断")
            print(
                "%2d s  n=%4d  pitch=%+.3f°  roll=%+.3f°  tilt=%.3f°"
                % (sec, len(batch), *(stats.mean(x[k] for x in batch) for k in (3, 2, 4))),
                flush=True,
            )
    finally:
        if p.poll() is None:
            p.send_signal(signal.SIGINT)
            try:
                p.wait(timeout=3)
            except subprocess.TimeoutExpired:
                p.terminate()
                p.wait(timeout=3)
        n.destroy_node()
        rclpy.shutdown()
headers = [
    "monotonic",
    "source_ns",
    "roll",
    "pitch",
    "tilt",
    "gyro_norm",
    "gx",
    "gy",
    "gz",
    "ax",
    "ay",
    "az",
]
with open(out / "imu.csv", "w") as f:
    w = csv.writer(f)
    w.writerow(headers)
    w.writerows(rows)
print(len(rows), "frames")
for name, col in list(zip(headers, zip(*rows)))[2:]:
    print(
        name, "mean/min/max/std", *(round(f(col), 5) for f in (stats.mean, min, max, stats.pstdev))
    )
print(
    "last - first second pitch, roll",
    *[
        round(
            stats.mean(x[k] for x in rows if x[0] >= t0 + 9)
            - stats.mean(x[k] for x in rows if x[0] < t0 + 1),
            6,
        )
        for k in (3, 2)
    ],
)
print("driver reports", len(status), status[-1:] if status else "none")
print(
    "nonzero error reports",
    [s for s in status if "crc_errors=0 format_errors=0 discarded_bytes=0" not in s],
)
