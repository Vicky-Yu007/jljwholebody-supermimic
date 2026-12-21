"""Exercise the installed non-driving input gates, using only private ROS topics."""
import argparse
import math
import os
import pathlib
import re
import sqlite3
import statistics
import subprocess
import time
import uuid
from contextlib import closing

import rclpy
from rclpy.serialization import deserialize_message
from sensor_msgs.msg import Imu, Joy

root = pathlib.Path(__file__).resolve().parents[1]
node = root / 'install/jljwholebody_deploy/lib/jljwholebody_deploy/jljwholebody_deploy_node'
config = root / 'src/jljwholebody_deploy/config/deploy.stick_22000.yaml'
prefix = 'diag_' + uuid.uuid4().hex
directory = root / 'log' / prefix


def driver_benchmark():
    """Link only the tested sources and replace all CAN endpoints with socket pairs."""
    hw = root / 'src/jljwholebody_hardware'
    binary = directory / 'test_motor_wait'
    fixture = directory / 'can_formats.yaml'
    fixture.write_text("""defaults: {use_can_fd: false, bitrate_switch: false, model: 4340P}
interfaces:
- {name: mock0}
- {name: mock1, use_can_fd: true}
- {name: mock2, bitrate_switch: true}
- {name: mock3, use_can_fd: true, bitrate_switch: true}
motors:
- {name: classic, interface: mock0, can_id: 3, master_id: 19}
- {name: fd, interface: mock1, can_id: 3, master_id: 19, model: '4340'}
- {name: brs, interface: mock2, can_id: 3, master_id: 19, use_can_fd: true}
- {name: override, interface: mock3, can_id: 3, master_id: 19, use_can_fd: false}
""")
    subprocess.run([
        'g++', '-std=c++17', '-O2', '-pthread', '-I', hw / 'include',
        root / 'tools/test_motor_wait.cpp', hw / 'src/socketcan_transport.cpp',
        hw / 'src/dm_motor_driver.cpp', hw / 'src/dm_motor_protocol.cpp',
        hw / 'src/dm_motor_manager.cpp', '-lyaml-cpp',
        '-Wl,--wrap=socket,--wrap=setsockopt,--wrap=bind,--wrap=ioctl', '-o', binary,
    ], check=True)
    subprocess.run([binary, '--fixture', fixture], check=True, timeout=10)
    raw = subprocess.check_output([binary, '--benchmark'], text=True, timeout=10)
    (directory / 'waits_ms.txt').write_text(raw)
    waits = list(map(float, raw.split()))
    if len(waits) != 29 or not all(0 < x < 70 for x in waits):
        raise RuntimeError('Unexpected simulated driver wait times: ' + raw)
    delay = math.ceil(max(waits))
    print(f'2 ms mock replies: median {statistics.median(waits):.2f} ms, '
          f'max {max(waits):.2f} ms, sum {sum(waits):.2f} ms. '
          f'Simulating {delay} ms per axis in inputs-only mode.', flush=True)
    return delay


def load_samples(db, start):
    """Only read Joy/Imu from a finished SQLite bag. Never publish on the source topics."""
    samples = []
    types = {'/imu/data': Imu, '/joy': Joy}
    wal = pathlib.Path(str(db) + '-wal')
    if wal.exists() and wal.stat().st_size:
        raise ValueError('Use a finalized recording with no pending WAL entries')
    with closing(sqlite3.connect(db.resolve().as_uri() + '?mode=ro&immutable=1', uri=True)) as conn:
        from extract_handoff import bag_inputs
        joy_topic, _ = bag_inputs(conn, db.resolve().parent.parent)
        for stamp, topic, payload in conn.execute(
            """SELECT m.timestamp, t.name, m.data FROM messages m JOIN topics t ON m.topic_id=t.id
               WHERE ((t.name=? AND t.type='sensor_msgs/msg/Joy') OR
                      (t.name='/imu/data' AND t.type='sensor_msgs/msg/Imu'))
                 AND m.timestamp>=? AND m.timestamp<? ORDER BY m.timestamp""",
            (joy_topic, start, start + 5_000_000_000),
        ):
            if topic == joy_topic:
                topic = '/joy'
            msg = deserialize_message(payload, types[topic])
            header_ns = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            samples.append((stamp - start, topic, msg, header_ns - start))
    if {row[1] for row in samples} != set(types):
        raise ValueError('The selected 5 s window must include both /joy and /imu/data')
    print('Recording window:', {key: sum(row[1] == key for row in samples) for key in types},
          flush=True)
    return samples


def publish_inputs(src, pad, imu, proc, samples):
    if samples:
        # Shift all header stamps by the same amount, preserving original source ages.
        anchor = src.get_clock().now().nanoseconds
        begin = time.monotonic_ns()
        for offset, topic, msg, header in samples:
            if proc.poll() is not None:
                return
            wait = begin + offset - time.monotonic_ns()
            if wait > 0:
                time.sleep(wait / 1e9)
            msg.header.stamp.sec, msg.header.stamp.nanosec = divmod(anchor + header, 10**9)
            (pad if topic == '/joy' else imu).publish(msg)
        proc.wait(timeout=2)
        return
    joy = Joy(axes=[0.] * 8, buttons=[0] * 10)
    sample = Imu()
    sample.orientation.w = 1.
    start = tick = next_joy = time.monotonic()
    while proc.poll() is None:
        now = time.monotonic()
        if now - start > 22:
            raise RuntimeError('Input test timed out')
        if now < tick:
            time.sleep(tick - now)
            continue
        stamp = src.get_clock().now().to_msg()
        sample.header.stamp = stamp
        imu.publish(sample)
        if now >= next_joy:
            joy.header.stamp = stamp
            pad.publish(joy)
            next_joy = max(next_joy + .020, now + .001)
        tick = max(tick + .001, now + .0001)


def run(src, pad, imu, delay, trial, samples):
    # Inputs-only returns before constructing MotorManager. No live launch or hardware nodes.
    path = directory / f'wait_{delay}ms_{trial}.log'
    with path.open('x') as output:
        proc = subprocess.Popen([
            str(node), '--ros-args', '-p', 'config_path:=' + str(config),
            '-p', 'stick_inputs_only:=true', '-p', 'stick_22000_live:=false',
            '-p', f'stick_input_test_delay_ms:={delay}',
            '-r', '/joy:=' + pad.topic_name, '-r', '/imu/data:=' + imu.topic_name,
        ], stdout=output, stderr=subprocess.STDOUT)
        try:
            publish_inputs(src, pad, imu, proc, samples)
        finally:
            if proc.poll() is None:
                proc.kill()
                proc.wait()
    text = path.read_text()
    if proc.returncode == 0 and 'PASS neutral gamepad and upright IMU; hardware was not opened' in text:
        result = 'all 29 simulated steps and final check passed'
    else:
        match = re.search(r'STICK_ABORT .*drive=0 .*', text)
        if proc.returncode != 1 or not match:
            raise RuntimeError('Unexpected test result: ' + text[-650:])
        result = match.group()
    print(f'{delay} ms #{trial}: {result}', flush=True)
    return proc.returncode == 0


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--driver-only', action='store_true',
                        help='Test CAN framing and driver waits without starting ROS nodes')
    parser.add_argument('--bag-db', type=pathlib.Path, help='Optional local ROS 2 SQLite .db3')
    parser.add_argument('--start-ns', type=int, help='Beginning of a neutral recording window in ns')
    args = parser.parse_args()
    if (args.bag_db is None) != (args.start_ns is None):
        parser.error('Supply --bag-db and --start-ns together')
    if args.driver_only and args.bag_db:
        parser.error('--driver-only does not use ROS bags')
    os.environ['ROS_LOCALHOST_ONLY'] = '1'
    directory.mkdir(mode=0o700, parents=True)
    print('Logs:', directory, flush=True)
    samples = load_samples(args.bag_db, args.start_ns) if args.bag_db else None
    measured = driver_benchmark()
    if args.driver_only:
        print('PASS isolated CAN driver tests. No hardware or ROS nodes opened.')
        return
    rclpy.init(args=[])
    src = rclpy.create_node(prefix)
    failures = []
    try:
        pad = src.create_publisher(Joy, '/' + prefix + '/joy', 10)
        imu = src.create_publisher(Imu, '/' + prefix + '/imu', 10)
        for delay in dict.fromkeys([0, measured, 10, 99]):
            passed = sum(run(src, pad, imu, delay, trial, samples) for trial in range(1, 4))
            if delay == 99:
                print(f'Old blocking control: {3 - passed}/3 interrupted (timing dependent).')
            elif passed != 3:
                failures.append(delay)
    finally:
        src.destroy_node()
        rclpy.shutdown()
    if failures:
        raise SystemExit(f'Input checks failed at these delays (ms): {failures}')
    print('PASS short-wait input checks. No physical motor communication tested.')


if __name__ == '__main__':
    main()
