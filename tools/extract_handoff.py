#!/usr/bin/python3
"""Read one closed ROS 2 Humble SQLite bag, never play it or initialize a ROS node."""
import csv
import math
import re
import sqlite3
import sys
import tempfile
from collections import defaultdict
from contextlib import ExitStack, closing
from pathlib import Path

from rcl_interfaces.msg import Log
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, JointState, Joy
from std_msgs.msg import String

MODE = "/deploy/mode"
STREAMS = {"/imu/data": Imu, "/deploy/joint_states": JointState, "/joy": Joy}
EVENTS = {MODE: String, "/deploy/status": String, "/deploy/errors": String,
          "/imu/status": String, "/rosout": Log}
TYPES = {**STREAMS, **EVENTS}
WINDOW_NS = 2_000_000_000
SESSION_JOY = re.compile(r"/jlj_one_(loco|stick22000)_[0-9a-f]{16}/joy")


def bag_inputs(db, trial):
    """Identify the actual selected stream. Never merge different sessions."""
    names = {name for (name,) in db.execute("SELECT name FROM topics")
             if name == "/joy" or SESSION_JOY.fullmatch(name)}
    marker = trial / "selected_joy_topic"
    if marker.is_file():
        name = marker.read_text().strip()
        if not SESSION_JOY.fullmatch(name):
            raise ValueError("本轮手柄话题格式异常")
        names.add(name)
    if len(names) > 1:
        raise ValueError("存在多个手柄话题或本轮目录与录包不符，请核对原包")
    name = next(iter(names), "/joy")
    return name, "loco" if name.startswith("/jlj_one_loco_") else "danc"


def read(db, predicate, args):
    sql = """SELECT m.timestamp, t.name, t.type, t.serialization_format, m.data
             FROM messages m JOIN topics t ON m.topic_id=t.id
             WHERE """ + predicate + " ORDER BY m.timestamp, m.id"
    for t, topic, kind, encoding, data in db.execute(sql, args):
        if SESSION_JOY.fullmatch(topic):
            topic = "/joy"  # Normalize only after bag_inputs checked the unique stream.
        cls = TYPES.get(topic)
        if cls is None:
            continue
        expected = cls.__module__.split(".")[0] + "/msg/" + cls.__name__
        if kind != expected or encoding != "cdr":
            raise ValueError(f"{topic} 类型或编码不匹配，实际为 {kind} {encoding}")
        yield t, topic, deserialize_message(data, cls)


def source_time(msg):
    stamp = getattr(getattr(msg, "header", msg), "stamp", None)
    return stamp.sec * 10**9 + stamp.nanosec if stamp is not None else ""


def event_text(msg):
    return f"{msg.name} | {msg.msg}" if isinstance(msg, Log) else msg.data


def table(stack, folder, name, header):
    f = stack.enter_context((folder / (name + ".csv")).open("w", encoding="utf-8-sig", newline=""))
    writer = csv.writer(f)
    writer.writerow(header)
    return writer


def transitions(db, out, target):
    marks, logs = [], []
    previous = None
    with ExitStack() as stack:
        dst = table(stack, out, "all_events", ["bag_ns", "topic", "source_ns", "message"])
        predicate = "t.name IN (" + ",".join("?" for _ in EVENTS) + ")"
        for t, topic, msg in read(db, predicate, tuple(EVENTS)):
            dst.writerow([t, topic, source_time(msg), event_text(msg)])
            if topic == MODE:
                print("模式", t, msg.data)
                if previous == "fixed" and msg.data == target:
                    marks.append(t)
                previous = msg.data
            elif (topic == "/rosout" and msg.name == "jljwholebody_deploy"
                  and f"Mode transition: fixed -> {target} (" in msg.msg):
                logs.append((t, source_time(msg)))
    return marks, logs


def imu_row(msg):
    q, g, a = msg.orientation, msg.angular_velocity, msg.linear_acceleration
    x, y, z, w = q.x, q.y, q.z, q.w
    norm2 = x*x + y*y + z*z + w*w
    roll = pitch = ""
    if math.isfinite(norm2) and norm2 > 1e-8 and msg.orientation_covariance[0] != -1:
        roll = math.degrees(math.atan2(2*(w*x + y*z), norm2 - 2*(x*x + y*y)))
        pitch = math.degrees(math.asin(max(-1., min(1., 2*(w*y - z*x) / norm2))))
    return [roll, pitch, g.x, g.y, g.z, a.x, a.y, a.z, x, y, z, w]


def value(seq, i):
    return seq[i] if i < len(seq) else ""


def export_window(db, folder, t0, logs, target, joy_topic):
    folder.mkdir()
    seen = defaultdict(list)
    missing_joints = invalid_orientation = 0
    base = ["dt_s", "bag_ns", "source_ns"]
    with ExitStack() as stack:
        imu = table(stack, folder, "imu", base + [
            "roll_deg", "pitch_deg", "wx", "wy", "wz", "ax", "ay", "az", "qx", "qy", "qz", "qw"])
        joints = table(stack, folder, "joints", base + [
            "joint", "position_rad", "velocity_rad_s", "logical_effort_Nm"])
        joy = table(stack, folder, "joy", base + ["axis1_raw", "LT", "A", "X", "LB", "RB", "axes", "buttons"])
        events = table(stack, folder, "events", base + ["topic", "message"])
        for t, topic, msg in read(db, "m.timestamp BETWEEN ? AND ?", (t0-WINDOW_NS, t0+WINDOW_NS)):
            b = [f"{(t-t0)/1e9:.9f}", t, source_time(msg)]
            if topic in STREAMS:
                seen[topic].append(t)
            if topic == "/imu/data":
                row = imu_row(msg)
                invalid_orientation += row[0] == ""
                imu.writerow(b + row)
            elif topic == "/deploy/joint_states":
                fields = (msg.position, msg.velocity, msg.effort)
                if len(set(msg.name)) != 29 or len(msg.name) != 29 or any(len(f) != 29 for f in fields):
                    missing_joints += 1
                for i, name in enumerate(msg.name):
                    joints.writerow(b + [name] + [value(f, i) for f in fields])
            elif topic == "/joy":
                joy.writerow(b + [value(msg.axes, i) for i in (1, 4)] +
                             [value(msg.buttons, i) for i in (0, 2, 4, 5)] + [list(msg.axes), list(msg.buttons)])
            else:
                events.writerow(b + [topic, event_text(msg)])

    desc = [f"以 /deploy/mode 的 {target} 接收时刻为零，无法精确定位首帧电机指令。",
            f"fixed → {target}，表中 /joy 来自 {joy_topic}",
            f"t0_ns={t0}", "source_ns 为消息自带时间戳，空白代表消息无此字段。"]
    nearest = min(logs, key=lambda pair: abs(pair[0] - t0), default=None)
    if nearest and abs(nearest[0] - t0) < 500_000_000:
        desc.append(f"附近的切换日志接收时间与源时间 ns {nearest}")
    problems = []
    for topic in STREAMS:
        stamps = seen[topic]
        if not stamps:
            problems.append(f"缺失 {topic}")
            continue
        first, last = (stamps[0]-t0)/1e9, (stamps[-1]-t0)/1e9
        gap = max((b-a for a, b in zip(stamps, stamps[1:])), default=0) / 1e6
        desc.append(f"{topic} 共 {len(stamps)} 帧，范围 {first:+.4f} 至 {last:+.4f} s，最大接收间隔 {gap:.3f} ms")
        # These are coverage warnings for the recording, not controller thresholds.
        if first > -1.95 or last < 1.95:
            problems.append(f"{topic} 窗口首尾缺口超过 50 ms")
        if gap > 100:
            problems.append(f"{topic} 相邻接收间隔超过 100 ms")
    if missing_joints:
        problems.append(f"关节名或反馈数据不满足 29 轴的帧数 {missing_joints}")
    if invalid_orientation:
        problems.append(f"IMU 姿态不可用的帧数 {invalid_orientation}，对应欧拉角已留空")
    desc.extend("注意 " + issue for issue in problems)
    desc.append("接收间隔不能代表电机反馈延迟。IMU 轴向和单位需现场核实。关节力矩为逻辑反馈。")
    (folder / "summary.txt").write_text("\n".join(desc) + "\n", encoding="utf-8")
    print(folder.name, *desc, sep="\n")
    return bool(problems)


def extract(bag):
    files = list(bag.glob("*.db3"))
    if len(files) != 1:
        raise ValueError("需要一个已停止录制且未分卷的 SQLite3 bag 目录。")
    path = files[0]
    # SQLite immutable mode won't create sidecars, but cannot include pending WAL entries.
    for suffix in ("-wal", "-journal"):
        side = Path(str(path) + suffix)
        if side.exists() and side.stat().st_size:
            raise ValueError("存在未合并的数据库日志，请停止录制并保留全部原件，只在副本上恢复。")
    with closing(sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True)) as db:
        if db.execute("PRAGMA quick_check").fetchone()[0] != "ok":
            raise ValueError("SQLite 校验异常，请保留原始目录与所有附属文件。")
        out = Path(tempfile.mkdtemp(prefix="handoff_", dir=bag.parent))
        print("离线结果", out)
        joy_topic, target = bag_inputs(db, bag.parent)
        marks, logs = transitions(db, out, target)
        if not marks:
            print(f"没有录到相邻的 fixed → {target} 模式消息。请核查 all_events.csv 和启动日志。")
            return 2
        issues = False
        for i, t0 in enumerate(marks, 1):
            issues |= export_window(db, out / f"switch_{i:02d}", t0, logs, target, joy_topic)
        return 3 if issues else 0


if __name__ == "__main__":
    if len(sys.argv) != 2:
        sys.exit('用法：/usr/bin/python3 tools/extract_handoff.py "$R/bag"')
    try:
        sys.exit(extract(Path(sys.argv[1]).resolve()))
    except (OSError, sqlite3.Error, RuntimeError, ValueError) as exc:
        sys.exit(f"导出未完成，请保留原包。{exc}")
