"""Regression tests. Device operations, network sockets and process launch are always blocked."""

import contextlib
import csv
import io
import math
import struct
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

import bench as b
import evaluate as e


def csv_read(file):
    with file.open() as f:
        return list(csv.DictReader(f))


def samples(axis, reverse=False, wrong_q=False):
    rows = []
    for i in range(10001):
        t = i / 1000.0
        a = 3 * max(0.0, min(1.0, (t - 2) / 2, (8 - t) / 2))
        v = 1.5 if 2 <= t < 4 else -1.5 if 6 <= t < 8 else 0.0
        radians = math.radians(a)
        row = dict(
            source_ns=10**18 + i * 10**6,
            pitch=0.0,
            roll=0.0,
            tilt=a,
            gx=0.0,
            gy=0.0,
            gz=0.0,
            ax=0.0,
            ay=0.0,
            az=9.81 * math.cos(radians),
        )
        row[axis] = a if wrong_q else -a
        row["gy" if axis == "pitch" else "gx"] = math.radians(0.1 + (-v if reverse else v))
        row["ax" if axis == "pitch" else "ay"] = (
            (-1 if axis == "pitch" else 1) * 9.81 * math.sin(radians)
        )
        rows.append(row)
    return rows


def reply_for(i, state=0):
    return bytes([i | (state << 4), 128, 0, 128, 0, 128, 25, 25])


def dataset(motors):
    rows, wire = [], []
    for k in range(1, e.ROUNDS + 1):
        for m in motors:
            ns = 1700000000000000000 + len(rows) * 45000000
            bus, i, master = m["interface"], m["can_id"], m["master_id"]
            body = b.status_request(bus, i, master)[8:16].hex()
            reply = reply_for(i).hex()
            rows.append(
                dict(
                    round=k,
                    bus=bus,
                    can_id=i,
                    master_id=master,
                    motor=m["name"],
                    tx_ns=ns,
                    request=body,
                    reply=reply,
                    status="disabled",
                    rx_id=master,
                    response_ms=2.2,
                    wait_ms=2.2,
                )
            )
            wire.extend(
                [
                    dict(bus=bus, direction="TX", ns=ns + 100000, can_id=2047, payload=body),
                    dict(bus=bus, direction="RX", ns=ns + 2100000, can_id=master, payload=reply),
                ]
            )
    return rows, wire


def synthetic_pcap(file, frames):
    with file.open("xb") as f:
        f.write(struct.pack("<IHHIIII", 0xA1B2C3D4, 2, 4, 0, 0, 65535, 1))
        for seq, g in enumerate(frames):
            dest = src = 14000 + int(g["bus"][-1])
            host, unit = e.IPv4Address(e.HOST).packed, e.IPv4Address(e.LINK).packed
            if g["direction"] == "RX":
                host, unit = unit, host
            fd = g["direction"] == "TX" or seq % 4 == 1
            payload = struct.pack("!BBBHIB", 2, 0, seq % 256, 1, g["can_id"], 136 if fd else 8)
            if fd:
                payload += bytes([1])
            payload += bytes.fromhex(g["payload"])
            udp = struct.pack("!HHHH", src, dest, len(payload) + 8, 0) + payload
            ip = struct.pack("!BBHHHBBH4s4s", 0x45, 0, 20 + len(udp), 0, 0, 64, 17, 0, host, unit)
            pkt = bytes(12) + bytes([8, 0]) + ip + udp
            sec, ns = divmod(g["ns"], 10**9)
            f.write(struct.pack("<IIII", sec, ns // 1000, len(pkt), len(pkt)) + pkt)


class Bench(unittest.TestCase):
    def setUp(self):
        st = contextlib.ExitStack()
        self.addCleanup(st.close)
        self.ctx = st.enter_context
        self.ctx(patch.object(b.socket, "socket", side_effect=AssertionError("no real sockets")))
        self.ctx(patch.object(b.sp, "Popen", side_effect=AssertionError("no subprocesses")))
        self.tmp = Path(self.ctx(tempfile.TemporaryDirectory()))
        self.motors = b.mapping()
        self.buf = io.StringIO()
        self.ctx(contextlib.redirect_stdout(self.buf))

    def test_repo_config(self):
        b.check_config()
        self.assertEqual(len(self.motors), 29)
        self.assertEqual(
            [m["name"] for m in self.motors if m["interface"] == "vcan0" and m["can_id"] == 3],
            [e.LEFT],
        )

    def test_unique_imu(self):
        a = Path("/dev/serial/by-id/usb-DM-Tech_DM-IMU-L1_test-if00")
        with (
            patch.object(Path, "glob", return_value=[a]),
            patch.object(Path, "is_char_device", return_value=True),
            patch.object(b.os, "access", return_value=True),
        ):
            self.assertEqual(b.imu_device(), str(a))
        for devices in ([], [a, a]):
            with patch.object(Path, "glob", return_value=devices):
                with self.assertRaises(ValueError):
                    b.imu_device()

    def test_direct_link_only(self):
        import json

        good = {"prefsrc": e.HOST, "dev": "enp3s0"}
        with (
            patch.object(b, "get", return_value=json.dumps([good])),
            patch.object(Path, "exists", return_value=False),
            patch.object(Path, "read_text", return_value="1"),
        ):
            self.assertEqual(b.route(), "enp3s0")
            with self.assertRaises(ValueError):
                b.route("eth1")
        for change in ({"dev": "wlp3s0"}, {"gateway": "192.168.1.1"}, {"prefsrc": "192.168.1.1"}):
            with patch.object(b, "get", return_value=json.dumps([dict(good, **change)])):
                with self.assertRaises(ValueError):
                    b.route()

    def test_both_imu_axes(self):
        for axis in ("pitch", "roll"):
            r = e.imu_data(samples(axis), axis)
            self.assertEqual(r["result"], "方向一致", r)
            self.assertAlmostEqual(r["gyro_out_deg"], 3, places=2)
            self.assertAlmostEqual(r["gyro_back_deg"], -3, places=2)
            self.assertAlmostEqual(r["corrected_deg"], 3, places=2)

    def test_imu_conflicting_signs_or_time_gap(self):
        for arg in ("reverse", "wrong_q"):
            x = samples("pitch", **{arg: True})
            self.assertIn("方向与指定动作冲突", e.imu_data(x, "pitch")["detail"])
        x = samples("roll")
        self.assertNotEqual(e.imu_data(x, "pitch")["result"], "方向一致")
        with self.assertRaises(ValueError):
            e.imu_data(x[:2000] + x[2050:], "roll")
        x[4700]["gx"] = float("nan")
        with self.assertRaises(ValueError):
            e.imu_data(x, "roll")

    def test_stationary_input_is_inconclusive(self):
        rows = samples("pitch")
        for row in rows:
            row.update(pitch=0.0, gy=0.0, ax=0.0, az=9.81, tilt=0.0)
        self.assertIn("动作太小", e.imu_data(rows, "pitch")["detail"])

    def test_status_whitelist(self):
        for bus, i, m in (
            ("vcan0", 0, 16),
            ("vcan1", 9, 25),
            ("vcan3", 7, 23),
            ("vcan0", 3, 18),
            ("unlisted", 1, 17),
        ):
            with self.assertRaises(ValueError):
                b.status_request(bus, i, m)
        for m in self.motors:
            i = m["can_id"]
            raw = b.status_request(m["interface"], i, 16 + i)
            self.assertEqual(
                raw, bytes.fromhex("ff07000008010000") + bytes([i, 0, 204]) + bytes(61)
            )
        for n in (8, 64):
            form = "=IB3x%ds" % n
            for state, want in [(0, "disabled"), (1, "enabled"), (9, "fault_or_unknown_9")]:
                self.assertEqual(
                    b.decode_status(struct.pack(form, 19, 8, reply_for(3, state)), 3, 19), want
                )
            self.assertEqual(
                b.decode_status(struct.pack(form, 19, 8, bytes([3, 0, 51])), 3, 19),
                "register_or_ambiguous",
            )
            self.assertEqual(
                b.decode_status(struct.pack(form, 18, 8, reply_for(3)), 3, 19), "wrong_id"
            )
            self.assertEqual(
                b.decode_status(struct.pack(form, 19, 8, reply_for(2)), 3, 19), "wrong_id"
            )
        self.assertEqual(b.decode_status(b"", 3, 19), "wrong_frame")

    def test_absent_shoulders_27_of_29(self):
        rows, wire = dataset(self.motors)
        rows = rows[:29]
        wire = wire[:58]
        for j in reversed(range(len(rows))):
            if rows[j]["motor"] in (e.LEFT, e.RIGHT):
                rows[j].update(status="no_reply", response_ms="", reply="", rx_id="", wait_ms=250.0)
                del wire[2 * j + 1]
        self.assertTrue(e.link_rows(rows, wire))
        summary = e.summarize(rows, self.motors)
        self.assertEqual(sum(r["disabled"] for r in summary), 27)
        self.assertEqual({r["motor"] for r in summary if r["no_reply"]}, {e.LEFT, e.RIGHT})
        self.assertTrue(all(r["max_ms"] == "" and r["ge10"] == 0 for r in summary if r["no_reply"]))
        self.assertIn("两侧 yaw", e.focus_summary(summary)[-1])

    def test_left_only_and_shared_bus(self):
        rows, wire = dataset(self.motors)
        rows[2].update(status="no_reply", response_ms="", reply="", rx_id="", wait_ms=250.0)
        wire.pop(5)
        self.assertTrue(e.link_rows(rows, wire))
        self.assertIn("集中在左肩", e.focus_summary(e.summarize(rows, self.motors))[-1])
        rows[1].update(response_ms=15.0)
        self.assertIn("共用", e.focus_summary(e.summarize(rows, self.motors))[-1])

    def test_matched_290(self):
        rows, wire = dataset(self.motors)
        synthetic_pcap(self.tmp / "linkx.pcap", wire)
        output = []
        self.assertTrue(b.can_report(self.tmp, rows, output.append))
        self.assertEqual(len(csv_read(self.tmp / "motors.csv")), 29)
        self.assertEqual(len(csv_read(self.tmp / "matched.csv")), 290)
        focus = csv_read(self.tmp / "left_shoulder_yaw.csv")
        self.assertEqual(len(focus), 10)
        self.assertTrue(
            all(r["motor"] == e.LEFT and r["bus"] == "vcan0" and r["rx_id"] == "19" for r in focus)
        )
        self.assertTrue(all(r["wire_ms"] == 2.0 for r in rows))
        self.assertIn("29/29", output[-1])

    def test_wrong_bus_duplicate_and_nonmatching(self):
        for variant in ("wrong_bus", "duplicate", "other", "app_missing", "no_tx"):
            rows, wire = dataset(self.motors)
            idx = next(i for i, r in enumerate(rows) if r["motor"] == e.LEFT)
            g = wire[2 * idx + 1]
            if variant == "wrong_bus":
                g["bus"] = "vcan1"
            if variant == "duplicate":
                wire.append(g.copy())
            if variant == "other":
                g["payload"] = g["payload"][:-2] + "e0"
            if variant == "app_missing":
                rows[idx].update(reply="", status="no_reply", response_ms="")
            if variant == "no_tx":
                del wire[2 * idx]
            self.assertTrue(e.link_rows(rows, wire))
            self.assertNotEqual(rows[idx]["link"], "一致")
            self.assertTrue(all(r["link"] == "一致" for r in rows if r["motor"] == e.RIGHT))

    def test_link_latency_diagnosis(self):
        rows, wire = dataset(self.motors)
        yaw = [i for i, r in enumerate(rows) if r["motor"] == e.LEFT]
        rows[yaw[0]]["response_ms"] = 10.0
        rows[yaw[1]]["response_ms"] = 14.0
        wire[2 * yaw[1] + 1]["ns"] += 10_000_000
        self.assertTrue(e.link_rows(rows, wire))
        self.assertIn("主机", rows[yaw[0]]["link"])
        self.assertIn("网桥", rows[yaw[1]]["link"])
        self.assertIn("集中在左肩", e.focus_summary(e.summarize(rows, self.motors))[-1])

    def test_truncated_pcap_fails_closed(self):
        rows, wire = dataset(self.motors)
        (self.tmp / "linkx.pcap").write_bytes(bytes(14))
        self.assertFalse(b.can_report(self.tmp, rows, lambda s: None))
        self.assertNotIn("完整", [r["result"] for r in csv_read(self.tmp / "motors.csv")])

    def run_fake(self, mode, rows, sent):
        pending = []

        class Fake:
            def __init__(self, *args):
                pass

            def __enter__(self):
                return self

            def __exit__(self, *args):
                pass

            def setsockopt(self, *args):
                pass

            def settimeout(self, *args):
                pass

            def bind(self, dev):
                self.bus = dev[0]

            def send(self, data):
                i = data[8]
                if data != b.status_request(self.bus, i, 16 + i):
                    raise AssertionError("non-query")
                sent.append((self.bus, i))
                self.frame = struct.pack("=IB3x8s", 16 + i, 8, reply_for(i, int(mode == "enabled")))
                if mode != "missing" or (self.bus, i) != ("vcan0", 3):
                    pending.append(self)
                return 72

            def recv(self, n):
                if pending.pop() != self:
                    raise AssertionError()
                return self.frame

        def ready(socks, _, __, timeout):
            return (socks if mode == "busy" else pending[:], [], [])

        self.ctx(patch.object(b.socket, "socket", Fake))
        self.ctx(patch.object(b.select, "select", ready))
        for fn in ("guard", "route", "quiet_listeners"):
            self.ctx(patch.object(b, fn))
        self.ctx(patch.object(b.time, "sleep"))
        pc = Mock()
        pc.poll.return_value = 1 if mode == "dead" else None
        b.measure(self.tmp, self.motors, {x: x for x in b.BUS}, [], pc, rows, "eth0")

    def test_fake_clean_measurement(self):
        rows = []
        sent = []
        self.run_fake("ok", rows, sent)
        self.assertEqual(len(rows), 290)
        self.assertEqual(sent.count(("vcan0", 3)), 10)
        self.assertTrue(all(r["status"] == "disabled" for r in rows))

    def test_fake_guard_stop(self):
        for mode, exp in [("busy", 0), ("dead", 0), ("enabled", 1), ("missing", 29)]:
            with self.subTest(mode):
                rows = []
                sent = []
                with self.assertRaises(ValueError):
                    self.run_fake(mode, rows, sent)
                self.assertEqual(len(sent), exp)
                (self.tmp / "requests.csv").unlink()

    def test_profile_mismatch_stops(self):
        f = self.tmp / "deployment.yaml"
        with patch.object(b, "PROFILE", f):
            for bad in (
                "{orientation_convention: ros}",
                "{orientation_convention: dm_l1_euler_xy_reversed, pitch_offset_deg: 2, roll_offset_deg: 0, yaw_offset_deg: 0}",
            ):
                f.write_text("deployment: {imu_mount: " + bad + "}")
                with self.assertRaises(ValueError):
                    b.check_config()

    def test_host_send_delay_and_bad_clocks(self):
        rows, wire = dataset(self.motors)
        idx = next(i for i, r in enumerate(rows) if r["motor"] == e.LEFT)
        rows[idx]["response_ms"] = 14
        wire[idx * 2]["ns"] += 11_000_000
        wire[idx * 2 + 1]["ns"] += 11_000_000
        rows[-1]["response_ms"] = 1.0
        self.assertTrue(e.link_rows(rows, wire))
        self.assertIn("主机发送侧", rows[idx]["link"])
        self.assertIn("时序不一致", rows[-1]["link"])
        self.assertEqual(rows[idx]["wire_ms"], 2.0)

    def test_replay_full_interactive_flow(self):
        class TTY(io.StringIO):
            def isatty(self):
                return True

        def fake_can(out, rows, net):
            batch, wire = dataset(self.motors)
            rows.extend(batch)
            synthetic_pcap(out / "linkx.pcap", wire)

        def fake_imu(out, axis, pose, device):
            return e.imu_data(samples(axis), axis)

        self.ctx(patch.object(b, "BASE", self.tmp))
        self.ctx(patch.object(b, "HERE", self.tmp))
        self.ctx(patch.object(b, "check_build"))
        self.ctx(patch.object(b, "imu_device", return_value="mock"))
        self.ctx(patch.object(b, "route", return_value="eth0"))
        self.ctx(patch.object(b, "mapping", return_value=self.motors))
        self.ctx(patch.object(b, "guard"))
        self.ctx(patch.object(b.os, "geteuid", return_value=1000))
        self.ctx(patch.object(b.sys, "stdin", TTY()))
        tty = TTY()
        self.ctx(patch.object(b.sys, "stdout", tty))
        self.ctx(patch.object(b, "can_round", side_effect=fake_can))
        self.ctx(patch.object(b, "imu_round", side_effect=fake_imu))
        self.ctx(patch("builtins.input", side_effect=["", "", "", "CAN"]))
        self.assertEqual(b.lab(), 0, tty.getvalue())
        (out,) = self.tmp.glob("no_enable_*")
        final = (out / "summary.txt").read_text()
        self.assertIn("左肩 yaw 最慢有效回复", final)
        self.assertIn("两轴方向及静态通信检查未见异常", final)
        self.assertIn("不能据此确认上机安全", final)
        self.assertEqual(len(csv_read(out / "imu_result.csv")), 2)
        self.assertEqual(len(csv_read(out / "motors.csv")), 29)
        self.assertEqual(len(csv_read(out / "matched.csv")), 290)

    def test_no_capture_no_queries(self):
        fake = Mock()
        fake.poll.return_value = 1
        fake.wait.return_value = 1
        self.ctx(patch.object(b.sp, "Popen", return_value=fake))
        self.ctx(patch.object(b.time, "sleep"))
        with self.assertRaisesRegex(ValueError, "抓包未启动"):
            with b.capture(self.tmp, "eth0"):
                self.fail("capture was not started")

    def test_fake_driver_prompts_and_statistics(self):
        def driver(cmd, **kwargs):
            self.assertEqual(cmd[-1], str(b.HERE / "observe_imu.py"))
            self.assertEqual(kwargs["env"]["ROS_LOCALHOST_ONLY"], "1")
            d = Path(kwargs["env"]["R"]) / "postbridge_mock"
            d.mkdir()
            e.csv_out(d / "imu.csv", samples("roll"))
            (d / "driver.log").write_text(
                "configure=no save=no\n" + ("crc_errors=0 format_errors=0 discarded_bytes=0\n" * 10)
            )
            p = Mock()
            p.stdout = ["%2d s  n=1000" % i for i in range(1, 11)]
            p.wait.return_value = p.poll.return_value = 0
            return p

        self.ctx(patch.object(b, "guard"))
        self.ctx(patch.object(b, "imu_device", return_value="mock"))
        self.ctx(patch.object(b.sp, "Popen", side_effect=driver))
        self.assertEqual(b.imu_round(self.tmp, "roll", "右倾", "mock")["result"], "方向一致")
        self.assertIn("现在缓慢右倾", self.buf.getvalue())
        self.assertIn("缓慢回中", self.buf.getvalue())

    def test_watchdog_snapshot_and_decode(self):
        from feedback_log import describe
        prefix = "Stick feedback older than 10 ms, oldest=left_shoulder_yaw, bus=vcan0, "
        line = prefix + ("age_ms=12.1, at_snapshot_ms=11.9, after_snapshot_ms=0.2, "
                         "rx_id=0x13, rx_peers_decoded_since_last=27, rx_rejected_since_last=2")
        result = describe(line)
        for word in (e.LEFT, "vcan0", "0x13", "取样时已超时", "27 帧", "2 帧被拒"):
            self.assertIn(word, result)
        line = prefix + ("age_ms=10.02, at_snapshot_ms=9.99, after_snapshot_ms=0.03, "
                         "rx_peers_decoded_since_last=0, rx_rejected_since_last=0")
        self.assertIn("取样后才越过阈值", describe(line))
        self.assertIn("未解码到其他轴", describe(line))
        self.assertNotIn("帧被拒", describe(line))

    def test_watchdog_incomplete(self):
        from feedback_log import describe, MARKER
        self.assertIsNone(describe("stick_feedback_ms=1.5"))
        self.assertIn("缺少轴名", describe(MARKER))
        for age in ("nan", "inf", "15", "-1"):
            msg = MARKER + (f", oldest=right_elbow, age_ms={age}, "
                            "at_snapshot_ms=11, after_snapshot_ms=0.1")
            self.assertIn("无法确定", describe(msg))
        self.assertIn("常规状态保护", describe("fixed safety: stale feedback for xyz age=0.045s"))

    def test_measured_control_interval(self):
        from feedback_log import describe, MARKER
        fields = (", oldest=left_shoulder_yaw, age_ms=13.5, at_snapshot_ms=12.5, "
                  "after_snapshot_ms=1, poll_gap_ms=2, max_poll_gap_8_ms=13, poll_snapshot_ms=.2")
        result = describe(MARKER + fields)
        self.assertIn("13.000 ms", result)
        self.assertIn("主机控制循环长间隔", result)
        self.assertIn("计时不完整", describe(MARKER + fields.replace("ms=13,", "ms=1,")))
        self.assertNotIn("长间隔", describe(MARKER + fields.replace("ms=13,", "ms=2,")))
        self.assertIn("13.000 ms", describe("fixed safety: stale feedback for y age=0.1s" + fields))

    def test_final_tx_guard_reports_first_axis(self):
        from feedback_log import describe
        line = ("control loop exception: Stick feedback older than 10 ms before TX: "
                "left_shoulder_yaw, outside stationary stop envelope, poll_gap_ms=2.0, "
                "max_poll_gap_8_ms=11.5, poll_snapshot_ms=0.16")
        result = describe(line)
        for token in (e.LEFT, "发送前", "未必最旧", "超出允许保姿", "11.500 ms"):
            self.assertIn(token, result)
        self.assertNotIn("缺少轴名", result)
        self.assertNotIn("取样后才越过", result)

    def test_guarded_stop_transition_includes_age(self):
        from feedback_log import describe
        line = ("Mode transition: danc -> stick_stop (Stick feedback older than 10 ms, "
                "oldest=right_shoulder_yaw, age_ms=11.204000, policy stopped, awaiting fresh batch)")
        text = describe(line)
        for token in ("stick_stop", e.RIGHT, "11.204 ms", "缺少取样分段"):
            self.assertIn(token, text)
        self.assertNotIn(e.LEFT, text)
        self.assertNotIn("取样时已超时", text)
        self.assertNotIn("nan ms", describe(line.replace("11.204000", "nan")))
        self.assertIsNone(describe("Mode transition: stick_stop -> passive (joystick)"))

    def test_missing_stamp_and_failed_hold(self):
        from feedback_log import describe
        self.assertIn(e.LEFT, describe("Missing stick CAN receive timestamp: " + e.LEFT))
        self.assertIn("日志未区分", describe(
            "Stick stop: missing fresh batch, repeated fault or unsafe hold"))
        self.assertIn("IMU", describe("Stick stop: invalid input, passive requested or unstable IMU"))
        self.assertIn("left_elbow", describe("Stick stop: invalid motor left_elbow"))
        self.assertIn("不满足", describe("Stick timeout outside settled standing"))
        self.assertIsNone(describe("mode=danc faults=0 stick_phase=ready_stopped"))

    def test_stop_status_dedup_and_later_fault(self):
        log = self.tmp / "status.log"
        log.write_text("mode=stick_stop faults=0\n" * 5 +
                       "mode=stick_stop Stick stop: invalid motor right_elbow\n"
                       "mode=passive faults=1\nmode=stick_stop faults=1\n")
        with patch.object(b, "lab") as lab:
            self.assertEqual(b.analyze(str(log), self.tmp), 2)
            lab.assert_not_called()
        self.assertEqual(self.buf.getvalue().count("行  "), 3)
        self.assertIn("right_elbow", self.buf.getvalue())

    def test_read_only_log_mode(self):
        log = self.tmp / "22000_sample/live.log"
        log.parent.mkdir()
        with patch.object(b, "lab") as lab, patch.object(b, "BASE", self.tmp), \
                patch.object(b.sys, "argv", ["bench.py", "--analyze-log", "latest"]):
            with self.assertRaises(ValueError):
                b.main()
            log.write_text("ok\n")
            self.assertEqual(b.main(), 0)
            log.write_text("error: Stick feedback older than 10 ms\n")
            self.assertEqual(b.main(), 2)
            self.assertIn("缺少轴名", self.buf.getvalue())
            self.assertEqual(b.analyze(str(log), self.tmp), 2)
            lab.assert_not_called()

    def test_delay_breakdown_in_report(self):
        rows, wire = dataset(self.motors)
        idx = next(i for i, r in enumerate(rows) if r["motor"] == e.LEFT)
        rows[idx]["response_ms"] = 10.5
        synthetic_pcap(self.tmp / "linkx.pcap", wire)
        report = []
        self.assertFalse(b.can_report(self.tmp, rows, report.append))
        self.assertTrue(any(e.LEFT in s and "主机收包后 8.4" in s for s in report))
        self.assertTrue(any("主机接收侧" in s for s in report))

    def test_attended_only(self):
        with patch.object(b.sys.stdin, "isatty", return_value=False):
            with self.assertRaises(ValueError):
                b.lab()

    def test_no_real_io_in_unknown_mode(self):
        with patch.object(b.sys, "argv", ["bench.py", "--live"]), patch.object(b, "lab") as run:
            self.assertEqual(b.main(), 2)
            run.assert_not_called()

    def test_interactions_are_gated(self):
        class TTY(io.StringIO):
            def isatty(self):
                return True

        self.ctx(patch.object(b, "BASE", self.tmp))
        self.ctx(patch.object(b, "HERE", self.tmp))
        self.ctx(patch.object(b, "check_build"))
        self.ctx(patch.object(b, "imu_device", return_value="mock"))
        self.ctx(patch.object(b, "route", return_value="eth0"))
        self.ctx(patch.object(b, "guard"))
        self.ctx(patch.object(b.os, "geteuid", return_value=1000))
        self.ctx(patch.object(b.sys, "stdin", TTY()))
        self.ctx(patch.object(b.sys, "stdout", TTY()))
        can = self.ctx(patch.object(b, "can_round"))
        with patch("builtins.input", side_effect=["s", "s", "", ""]):
            self.assertEqual(b.lab(), 2)
        can.assert_not_called()


if __name__ == "__main__":
    unittest.main()
