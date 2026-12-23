"""Attended DM-L1 and LinkX diagnostic. Only one fixed CAN status query is allowed.
Use --self-test to test the decoder and decisions without opening any devices.
"""

import csv
import fcntl
import hashlib
import json
import os
import re
import secrets
import select
import signal
import socket
import struct
import subprocess as sp
import sys
import tempfile
import time
from collections import Counter
from contextlib import ExitStack, contextmanager
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from evaluate import (
    HOST,
    LEFT,
    LINK,
    RIGHT,
    ROUNDS,
    csv_out,
    focus_summary,
    imu_data,
    link_rows,
    summarize,
    wire_packets,
)
from packets import require
from feedback_log import analyze

ROOT = HERE.parents[1]
BASE = Path.home() / "jlj-tests"
CONFIG = ROOT / "src/jljwholebody_deploy/config"
DRIVER = ROOT / "install/dm_imu/lib/dm_imu/dm_imu_node"
BIN = ROOT / "third_party/cannelloni/build/cannelloni"
PROFILE = CONFIG / "deploy.stick_22000.yaml"
INSTALLED = ROOT / "install/jljwholebody_deploy/share/jljwholebody_deploy/config"
IMU_GLOB = "usb-DM-Tech_DM-IMU-L1_*-if00"
BUS = {f"vcan{i}": n for i, n in enumerate((9, 8, 6, 6))}
MAP_SHA = "81ff6ba88a7a5a8533bda2a834a9c88d4140e999954154bb67abf4777d9abe15"
IMU_SOURCE_SHA = "5979c349f49abf9e92598b759fedfe03bcc88bd15f30303d85b28be193b344c4"


def pinned(path, digest):
    require(
        hashlib.sha256(path.read_bytes()).hexdigest() == digest, f"{path.name} 已变化，需重新核对"
    )


def check_config():
    # Never launch a deployment node, even for configuration checks.
    pinned(ROOT / "src/dm_imu/src/imu_driver.cpp", IMU_SOURCE_SHA)
    mount = yaml.safe_load(PROFILE.read_bytes())["deployment"]["imu_mount"]
    require(
        mount.get("orientation_convention") == "dm_l1_euler_xy_reversed",
        "本工作区未声明 DM-L1 姿态 XY 修正，停止检查",
    )
    require(
        all(float(mount[k + "_offset_deg"]) == 0 for k in ("roll", "pitch", "yaw")),
        "安装偏置非零，不能按本测试的坐标假设判断",
    )
    if INSTALLED.exists():
        for name in (PROFILE.name, "motors_22000.yaml"):
            require(
                (CONFIG / name).read_bytes() == (INSTALLED / name).read_bytes(),
                "安装与源码配置不一致，请在本工作区重新构建",
            )
    mapping()


def check_build():
    """Check this checkout's build paths, not a machine-specific binary hash."""
    check_config()
    for binary, source, directory in (
        (DRIVER, ROOT / "src/dm_imu", ROOT / "build/dm_imu"),
        (BIN, ROOT / "third_party/cannelloni", BIN.parent),
    ):
        require(
            binary.is_file()
            and os.access(binary, os.X_OK)
            and binary.resolve() == directory / binary.name,
            f"缺少本仓库构建的 {binary.name}，请按 README 的无使能检查步骤编译",
        )
        lines = (directory / "CMakeCache.txt").read_text().splitlines()
        require(
            f"CMAKE_HOME_DIRECTORY:INTERNAL={source}" in lines
            and f"CMAKE_CACHEFILE_DIR:INTERNAL={directory}" in lines,
            f"{binary.name} 构建目录不匹配，请在此仓库重新编译",
        )
    for program in (
        "/usr/bin/tcpdump",
        "/usr/bin/ip",
        "/usr/bin/fuser",
        "/usr/bin/ss",
        "/usr/bin/sudo",
        "/usr/bin/timeout",
        "/usr/sbin/modprobe",
        "/usr/bin/ps",
    ):
        require(os.access(program, os.X_OK), "缺少 " + program)
    require(Path("/opt/ros/humble/setup.bash").is_file(), "未找到 ROS 2 Humble")


def imu_device():
    matches = sorted(Path("/dev/serial/by-id").glob(IMU_GLOB))
    require(
        len(matches) == 1 and matches[0].is_char_device(),
        "需要恰好一个 DM-IMU-L1，检查 /dev/serial/by-id/，不要猜测串口",
    )
    require(os.access(matches[0], os.R_OK | os.W_OK), "请核对 IMU 串口权限，脚本不会修改权限")
    return str(matches[0])


def mapping():
    path = CONFIG / "motors_22000.yaml"
    pinned(path, MAP_SHA)
    motors = yaml.safe_load(path.read_bytes())["motors"]
    keys = {(b, i, 16 + i) for b, n in BUS.items() for i in range(1, n + 1)}
    require(
        len(motors) == 29
        and {(m["interface"], m["can_id"], m["master_id"]) for m in motors} == keys,
        "29 轴地址不符",
    )
    require(
        {
            m["name"]: m["interface"]
            for m in motors
            if m["can_id"] == 3 and m["interface"] in ["vcan0", "vcan1"]
        }
        == {LEFT: "vcan0", RIGHT: "vcan1"},
        "肩部映射不符",
    )
    return motors


def get(*args):
    return sp.check_output(args, text=True, timeout=5).strip()


def guard():
    blocked = (
        "jljwholebody_de",
        "controller_mana",
        "ros2_control_no",
        "dm_motor",
        "canplayer",
        "cangen",
        "cansend",
        "candump",
        "dm_imu_node",
        "ros2bag",
        "rosbag2_play",
    )
    conflicts = [p for p in get("ps", "-eo", "comm=").splitlines() if p.strip().startswith(blocked)]
    require(not conflicts, "存在其他设备或控制进程，请先按现场流程退出 " + str(conflicts))


def imu_round(out, axis, pose, device, *, free=False):
    guard()
    require(imu_device() == device, "IMU 设备发生变化，停止采集")
    d = out / axis
    d.mkdir()
    env = dict(
        os.environ,
        IMU=device,
        R=str(d),
        PYTHONNOUSERSITE="1",
        PYTHONDONTWRITEBYTECODE="1",
        ROS_LOCALHOST_ONLY="1",
        ROS_DOMAIN_ID="173",
        ROS_HOME=str(d / "ros_home"),
    )
    for k in list(env):
        if k.startswith(
            ("CONDA_", "AMENT_", "COLCON_", "RMW_", "FASTRTPS_", "CYCLONEDDS_", "BASH_FUNC_")
        ) or k in ("BASH_ENV", "ENV", "PYTHONPATH", "PYTHONHOME", "LD_LIBRARY_PATH", "LD_PRELOAD"):
            env.pop(k, None)
    cmd = [
        "/bin/bash",
        "--norc",
        "--noprofile",
        "-c",
        'source /opt/ros/humble/setup.bash && exec /usr/bin/python3 -Bsu "$@"',
        "imu-monitor",
        str(HERE / "observe_imu.py"),
    ]
    if free:
        cmd.append("--free")
        print("先保持中立，看到开始提示后再动。", flush=True)
    else:
        print("准备采集，保持中立，等屏幕提示再动。", flush=True)
    prompts = {
        1: "保持中立",
        2: "现在缓慢" + pose + "约 3°",
        4: "保持当前角度",
        6: "缓慢回中",
        8: "保持中立",
        10: "本轮采集结束",
    }
    if free:
        prompts = {1: "开始自由动作，缓慢"+pose+"约 3°，停稳后回到原位，保持至采集结束。"}
    with (d / "raw.log").open("w") as log:
        p = sp.Popen(cmd, cwd=ROOT, env=env, stdout=sp.PIPE, stderr=sp.STDOUT, text=True, bufsize=1)
        try:
            for line in p.stdout:
                log.write(line)
                log.flush()
                m = re.match(r"^\s*(\d+) s\s+n=", line)
                if m and int(m[1]) in prompts:
                    print(f"{m[1]:>2} s  " + prompts[int(m[1])], flush=True)
            require(p.wait() == 0, "采集失败，查看 " + str(d / "raw.log"))
        finally:
            if p.poll() is None:
                p.send_signal(signal.SIGINT)
                try:
                    p.wait(timeout=5)
                except sp.TimeoutExpired:
                    p.terminate()
                    p.wait(timeout=3)
    paths = list(d.glob("postbridge_*/imu.csv"))
    require(len(paths) == 1, "无法确定 IMU 数据文件")
    log = (paths[0].parent / "driver.log").read_text()
    status = [s for s in log.splitlines() if "crc_errors=" in s]
    require(
        "configure=no save=no" in log
        and len(status) >= 8
        and all("crc_errors=0 format_errors=0 discarded_bytes=0" in s for s in status),
        "串口数据或驱动统计异常，检查 " + str(paths[0].parent / "driver.log"),
    )
    with paths[0].open() as f:
        if free:
            from free_imu import assess
            data = list(csv.DictReader(f))
            require(len(data)>=27000 and 29.5 < (int(data[-1]["source_ns"])-int(data[0]["source_ns"]))*1e-9 < 30.5, "自由采集不完整")
            return assess(data, axis)
        return imu_data(list(csv.DictReader(f)), axis)


def route(expected=None):
    records = json.loads(get("ip", "-j", "route", "get", LINK))
    require(len(records) == 1, "无法确定唯一的网桥路由")
    r = records[0]
    net = r.get("dev", "")
    require(
        re.fullmatch(r"en[a-zA-Z0-9_.-]+|eth[0-9]+", net)
        and r.get("prefsrc") == HOST
        and not r.get("gateway"),
        f"需使用专用有线网卡从 {HOST} 直连 {LINK}，请检查 ip route get {LINK}",
    )
    require(expected is None or net == expected, "网桥路由已改变")
    info = Path("/sys/class/net") / net
    require(
        not (info / "wireless").exists() and (info / "carrier").read_text().strip() == "1",
        "需要已连接的有线网卡",
    )
    return net


def ports():
    result = {i: [] for i in range(14000, 14004)}
    for line in get("ss", "-Huanp").splitlines():
        words = line.split()
        if len(words) >= 5 and words[3].rsplit(":", 1)[-1].isdigit():
            port = int(words[3].rsplit(":", 1)[-1])
            if port in result:
                result[port].append(line)
    return result


def quiet_listeners(names, howmany):
    for typ in ("all", "fil", "sff", "inv", "eff"):
        count = Counter()
        for line in Path("/proc/net/can/rcvlist_" + typ).read_text().splitlines():
            fields = line.split()
            if not fields or "raw" not in line:
                continue
            require(fields[0] != "any", "发现全通道 CAN 监听者")
            if fields[0] in names:
                count[fields[0]] += 1
        required = Counter({b: howmany for b in names}) if typ == "all" else Counter()
        require(count == required, "存在其他 CAN 客户端或隧道未就绪 " + str(count))


def sudo(*args):
    sp.run(["/usr/bin/sudo", "-n", *args], timeout=8, check=True)


def stop_owned(p):
    if p.poll() is None:
        p.terminate()
        try:
            p.wait(timeout=2)
        except sp.TimeoutExpired:
            p.kill()
            p.wait(timeout=2)


def drop_owned(name, idx):
    path = Path("/sys/class/net") / name / "ifindex"
    if path.exists() and int(path.read_text()) == idx:
        sudo("/usr/bin/ip", "link", "del", "dev", name)


@contextmanager
def tunnels(out, net):
    """Reuse only a verified four-port session, otherwise use private, temporary vcan links."""
    guard()
    route(net)
    pmap = ports()
    if any(pmap.values()):
        print("检查已有网桥，四路不完整或不匹配则停止，不重启已有进程。")
        sp.run(
            ["/usr/bin/python3", "-IB", str(HERE / "check_can.py")],
            check=True,
            cwd=ROOT,
            env=dict(os.environ, NET=net, LINK=LINK),
            timeout=8,
        )
        quiet_listeners(BUS, 1)
        yield {b: b for b in BUS}, []
        return
    require(
        "cannelloni" not in get("ps", "-eo", "comm=").splitlines(), "发现非预期网桥，请现场核实"
    )
    print("创建本次专用虚拟 CAN 和临时隧道，结束后只清理本次创建的资源。")
    sudo("/usr/sbin/modprobe", "vcan")
    prefix = "jc" + secrets.token_hex(3)
    procs = []
    interfaces = {}
    with ExitStack() as stack:
        for i, bus in enumerate(BUS):
            dev = prefix + str(i)
            interfaces[bus] = dev
            port = str(14000 + i)
            sudo("/usr/bin/ip", "link", "add", "dev", dev, "type", "vcan")
            idx = socket.if_nametoindex(dev)
            stack.callback(drop_owned, dev, idx)
            sudo("/usr/bin/ip", "link", "set", "dev", dev, "up")
            info = json.loads(get("ip", "-j", "-d", "link", "show", "dev", dev))[0]
            require(
                info["mtu"] == 72
                and "UP" in info["flags"]
                and info["linkinfo"]["info_kind"] == "vcan",
                "专用接口未就绪",
            )
            log = stack.enter_context((out / (bus + ".log")).open("w"))
            p = sp.Popen(
                [str(BIN), "-I", dev, "-R", LINK, "-r", port, "-l", port, "-t", "50"],
                stdout=log,
                stderr=sp.STDOUT,
                start_new_session=True,
            )
            stack.callback(stop_owned, p)
            procs.append(p)
        time.sleep(0.5)
        pmap = ports()
        for i, p in enumerate(procs):
            lines = pmap[14000 + i]
            require(
                p.poll() is None and len(lines) == 1 and "pid=" + str(p.pid) + "," in lines[0],
                f"第 {i} 路临时网桥未就绪或端口冲突",
            )
        quiet_listeners(interfaces.values(), 1)
        print("通道映射", interfaces)
        yield interfaces, procs


@contextmanager
def capture(out, net):
    # Capture network traffic only. No extra raw CAN reader. Bounded lifetime even on interruption.
    path = out / "linkx.pcap"
    log = out / "capture.log"
    filt = f"ip and udp and host {HOST} and host {LINK} and portrange 14000-14003"
    with path.open("xb") as f, log.open("x") as err:
        p = sp.Popen(
            [
                "/usr/bin/sudo",
                "-n",
                "/usr/bin/timeout",
                "--signal=INT",
                "--kill-after=2s",
                "26s",
                "/usr/bin/tcpdump",
                "-p",
                "-nn",
                "-s",
                "0",
                "-U",
                "-i",
                net,
                "-w",
                "-",
                filt,
            ],
            stdout=f,
            stderr=err,
        )
        try:
            for _ in range(60):
                if p.poll() is not None:
                    break
                if "listening on " + net in log.read_text() or path.stat().st_size >= 24:
                    break
                time.sleep(0.05)
            require(
                p.poll() is None
                and ("listening on " + net in log.read_text() or path.stat().st_size >= 24),
                "抓包未启动，未发送查询。请看 capture.log",
            )
            print("四路抓包已开始。仅查询电机状态，预计约 26 秒。")
            yield p
        finally:
            print("等待抓包文件关闭…")
            rc = p.wait(timeout=31)
        require(rc in (0, 124), "抓包异常退出，请核对 capture.log")
    text = log.read_text()
    require(
        re.search(r"(?m)^0 packets dropped by kernel\s*$", text) is not None,
        "抓包发生丢包或未返回统计，不能可靠判断链路",
    )


def status_request(bus, motor_id, master):
    """Exactly one non-actuating status query, with no arbitrary frame input."""
    require(
        bus in BUS and 1 <= motor_id <= BUS[bus] and master == 16 + motor_id, "禁止查询映射外地址"
    )
    return struct.pack("=IBB2x64s", 0x7FF, 8, 1, bytes([motor_id, 0, 0xCC, 0]))


def decode_status(packet, motor_id, master):
    if len(packet) not in (16, 72):
        return "wrong_frame"
    arb, n = struct.unpack_from("=IB", packet)
    if arb != master or n != 8 or (packet[8] & 15) != motor_id:
        return "wrong_id"
    if packet[9] == 0 and packet[10] in (0x33, 0x55, 0xAA):
        return "register_or_ambiguous"
    state = packet[8] >> 4
    return {0: "disabled", 1: "enabled"}.get(state, "fault_or_unknown_" + str(state))


def read_one(socks, motor, number):
    bus, i, m = motor["interface"], motor["can_id"], motor["master_id"]
    s = socks[bus]
    req = status_request(bus, i, m)
    # An independent byte-for-byte allowlist is the only path to socket.send.
    require(req == bytes.fromhex("ff07000008010000%02x00cc00" % i) + bytes(60), "拒绝非状态帧")
    require(
        not select.select(list(socks.values()), [], [], 0.002)[0],
        "发现其他流量或迟到回复，停止查询",
    )
    wall = time.time_ns()
    start = time.monotonic_ns()
    require(s.send(req) == 72, "查询未完整发送")
    ready = select.select(list(socks.values()), [], [], 0.250)[0]
    buf = b""
    if ready:
        require(ready == [s], "另一通道出现流量或同时收到无关帧，停止查询")
        buf = s.recv(72)
    elapsed = (time.monotonic_ns() - start) / 1e6
    status = decode_status(buf, i, m) if buf else "no_reply"
    return dict(
        round=number,
        bus=bus,
        motor=motor["name"],
        can_id=i,
        master_id=m,
        tx_ns=wall,
        request=req[8:16].hex(),
        reply=buf[8:16].hex(),
        rx_id=struct.unpack_from("=I", buf)[0] if len(buf) >= 4 else "",
        status=status,
        response_ms=round(elapsed, 3) if buf else "",
        wait_ms=round(elapsed, 3),
    )


def measure(out, motors, interfaces, procs, pcap, rows, net):
    with ExitStack() as stack:
        f = stack.enter_context((out / "requests.csv").open("x", newline=""))
        socks = {}
        for bus, dev in interfaces.items():
            s = stack.enter_context(socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW))
            s.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FD_FRAMES, 1)
            s.bind((dev,))
            s.settimeout(0.25)
            socks[bus] = s
        require(
            not select.select(list(socks.values()), [], [], 0.30)[0],
            "总线已有流量，不发送任何查询，请检查来源",
        )
        for number in range(1, ROUNDS + 1):
            guard()
            route(net)
            quiet_listeners(interfaces.values(), 2)
            batch = []
            for motor in motors:
                if motor["can_id"] == 1:
                    guard()
                require(
                    pcap.poll() is None and all(p.poll() is None for p in procs),
                    "抓包或隧道中断，停止",
                )
                row = read_one(socks, motor, number)
                if not rows:
                    writer = csv.DictWriter(f, fieldnames=list(row))
                    writer.writeheader()
                rows.append(row)
                batch.append(row)
                writer.writerow(row)
                f.flush()
                status = row["status"]
                if status not in ("disabled", "no_reply"):
                    reason = (
                        f"{row['bus']} {row['motor']} 报告 {status}，立即停止查询，按现场规程处理"
                    )
                    print(reason, flush=True)
                    raise ValueError(reason)
                if status == "no_reply" or row["response_ms"] >= 10:
                    print(
                        "注意",
                        row["bus"],
                        row["motor"],
                        status,
                        row["response_ms"],
                        "ms" if row["response_ms"] != "" else "",
                    )
                time.sleep(0.04)
            n = sum(r["status"] == "disabled" for r in batch)
            focus = "  ".join(
                r["motor"]
                + " "
                + (str(r["response_ms"]) + " ms" if r["status"] == "disabled" else "未回复")
                for r in batch
                if r["motor"] in (LEFT, RIGHT)
            )
            print(f"第 {number:2d}/{ROUNDS} 轮，报告失能 {n}/29  {focus}")
            if n < 29:
                raise ValueError("本轮反馈不全，不再发送下一轮查询。")
        require(not select.select(list(socks.values()), [], [], 0.1)[0], "最后一轮出现额外回包")


def can_round(out, rows, net):
    guard()
    route(net)
    check_build()
    motors = mapping()
    print("sudo 仅用于限时网卡抓包和必要的本机临时虚拟接口管理。")
    sp.run(["/usr/bin/sudo", "-v"], check=True)
    (out / "network_before.txt").write_text(get("ip", "-s", "link", "show", "dev", net) + "\n")
    try:
        with tunnels(out, net) as (names, children), capture(out, net) as pc:
            measure(out, motors, names, children, pc, rows, net)
    finally:
        (out / "network_after.txt").write_text(get("ip", "-s", "link", "show", "dev", net) + "\n")


def can_report(out, rows, write):
    if not rows:
        write("未取得本次电机状态记录，不能诊断电机。")
        return False
    try:
        wire = list(wire_packets(out / "linkx.pcap"))
        csv_out(out / "ethernet.csv", wire)
        issues = link_rows(rows, wire)
        write(f"网卡解码 {len(wire)} 帧，状态查询 {len(rows)} 次。")
        write("慢回按只读请求往返 ≥10 ms 标记。未回表示等待 250 ms 未收到，单独计数。")
    except (OSError, ValueError, struct.error) as e:
        issues = ["抓包解析不完整 " + str(e)]
    csv_out(out / "matched.csv", rows)
    csv_out(out / "left_shoulder_yaw.csv", [r for r in rows if r["motor"] == LEFT])
    summary = summarize(rows, mapping())
    csv_out(out / "motors.csv", summary)
    for s in focus_summary(summary):
        write(s)
    for s in issues:
        write("链路提示  " + s)
    for bus in BUS:
        group = [r for r in summary if r["bus"] == bus]
        write(
            f"{bus} 失能回复 {sum(r['disabled'] for r in group)}/{sum(r['sent'] for r in group)}，"
            f"未回复 {sum(r['no_reply'] for r in group)}，慢回 {sum(r['ge10'] for r in group)}"
        )
    for r in summary:
        if r["unexpected"] or r["no_reply"] or r["ge10"] or r["detail"]:
            write(
                f"需复核 {r['bus']} {r['motor']}  未回 {r['no_reply']}  非失能或无效 {r['unexpected']}  "
                f"慢回 {r['ge10']}  {r['detail']}"
            )
    left_rows = [r for r in rows if r["motor"] == LEFT and r["status"] == "disabled"]
    if left_rows:
        worst = max(left_rows, key=lambda r: r["response_ms"])
        if worst.get("wire_ms", "") != "":
            write(
                f"左肩 yaw 最慢有效回复在第 {worst['round']} 轮，应用往返 {worst['response_ms']} ms，"
                f"同期网卡往返 {worst['wire_ms']} ms。"
            )
    slowest = {}
    for r in rows:
        if r["status"] != "disabled" or float(r["response_ms"]) < 10:
            continue
        if r.get("wire_ms", "") == "" or r.get("host_after_ms", "") == "":
            continue
        name = r["motor"]
        if name not in slowest or float(r["response_ms"]) > float(slowest[name]["response_ms"]):
            slowest[name] = r
    for name, r in slowest.items():
        write(
            f"{name} 最慢第 {r['round']} 轮，应用往返 {r['response_ms']} ms，"
            f"主机发送前 {r['host_before_ms']} / 网卡往返 {r['wire_ms']} / "
            f"主机收包后 {r['host_after_ms']} ms。{r['link']}"
        )
    count = sum(r["result"] == "完整" for r in summary)
    write(f"十轮全部收到失能状态、往返均低于 10 ms 且逐帧配对的电机 {count}/29。")
    return count == 29 and not issues


def lock_file(stack, path):
    handle = stack.enter_context(path.open("a"))
    try:
        fcntl.flock(handle, fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        raise ValueError("已有诊断进程运行，不重复启动")


def lab():
    require(
        os.geteuid() != 0 and sys.stdin.isatty() and sys.stdout.isatty(),
        "请使用普通用户的交互式终端运行，勿用 sudo 启动整个脚本",
    )
    os.umask(0o077)
    check_build()
    BASE.mkdir(mode=0o700, parents=True, exist_ok=True)
    with ExitStack() as stack:
        lock_file(stack, BASE / "bench22000.lock")
        out = Path(tempfile.mkdtemp(dir=BASE, prefix=time.strftime("no_enable_%Y%m%d_%H%M%S_")))
        fp = stack.enter_context((out / "summary.txt").open("x"))

        def write(s):
            print(s, flush=True)
            print(s, file=fp, flush=True)

        write("本次记录 " + str(out))
        write("工作区 " + str(ROOT))
        write("静态诊断，不启动控制器，不发送运动、使能、失能、清错或参数写入。Ctrl+C 中止。")
        write("现场请先退出部署程序和其他设备读写程序，不需要启动手柄、ROS 或 CAN 脚本。")
        write("检查本仓库 22000 版 DM-L1 姿态 XY 修正的方向，保留原始数据和三轴角速度。")
        write("只核对部署配置，不会启动部署节点。")
        write("IMU 检验俯仰与侧倾，不检验偏航、传感器安装部位或实际控制节点。")
        rows = []
        imu = []
        success = False
        try:
            guard()
            write("请确认电机动力已物理隔离，有可靠独立支撑和现场监护。不要徒手推晃或扶住机器人。")
            write("只在可控支撑工装允许时，按屏幕提示进行小角度调整。无法安全调整请选 s。")
            device = None
            for axis, pose in [("pitch", "前倾"), ("roll", "向机器人自身右侧倾")]:
                response = (
                    input(f"本轮{pose}。保持中立，已确认安全按回车，s 跳过，q 结束 > ")
                    .strip()
                    .lower()
                )
                if response == "s":
                    write(f"{pose} 未测")
                    continue
                require(not response, "已取消")
                try:
                    if device is None:
                        device = imu_device()
                        write("本轮使用 " + device)
                    r = imu_round(out, axis, pose, device)
                    imu.append(r)
                    csv_out(out / "imu_result.csv", imu)
                    write(
                        f"{pose}  {r['result']}  修正后 {r['corrected_deg']:+.2f}°  "
                        f"去程积分 {r['gyro_out_deg']:+.2f}°  回程 {r['gyro_back_deg']:+.2f}°  "
                        f"比力估角 {r['accel_deg']:+.2f}°  回中残差 {r['return_deg']:+.2f}°"
                    )
                    if r["detail"]:
                        write(r["detail"])
                except (ValueError, OSError, sp.SubprocessError, KeyError) as e:
                    write(f"{pose} 无法判定  {e}")
            good = len(imu) == 2 and all(r["result"] == "方向一致" for r in imu)
            write(
                "IMU 两轴方向与指定动作一致。"
                if good
                else "IMU 需复核或数据不全，请勿据此切换策略。"
            )
            write("现在回到中立并锁定支撑。按现场规程接好 LinkX 并为通信供电，勿带电插拔。")
            require(
                input(
                    "确认已锁定支撑、已接好专用网线且驱动保持失能，回车核对路由，q 结束 > "
                ).strip()
                == "",
                "已取消",
            )
            net = route()
            write("专用网卡 " + net + "，请核对现场连接。")
            write(
                "本机 "
                + HOST
                + "，网桥 "
                + LINK
                + "。左肩 yaw 在 vcan0，电机 ID 0x03，预期反馈 0x13。"
            )
            write("只有在确认全部驱动已失能、无其他控制器且急停可用时才进行状态读取。")
            require(
                input("输入 CAN 开始四路抓包和状态查询，其他输入结束 > ").strip() == "CAN",
                "已取消 CAN 检查",
            )
            completed = False
            try:
                can_round(out, rows, net)
                completed = True
            finally:
                matched = can_report(out, rows, write)
            success = good and completed and matched
        except (KeyboardInterrupt, EOFError):
            write("用户中止，结果不完整。")
        except (OSError, ValueError, sp.SubprocessError, KeyError, IndexError) as e:
            write("停止  " + str(e))
        finally:
            write(
                "结论  "
                + (
                    "本轮两轴方向及静态通信检查未见异常。"
                    if success
                    else "未完成或发现异常，请复核。"
                )
            )
            write(
                "只读往返耗时与 500 Hz 控制下从上次有效反馈到当前时刻的年龄不同。不能据此确认上机安全。"
            )
            write("结果文件 " + str(out / "summary.txt"))
        return 0 if success else 2


def free_mode():
    require(os.geteuid()!=0 and sys.stdin.isatty(), "普通用户在终端运行")
    os.umask(0o077)
    check_build()
    BASE.mkdir(mode=0o700, parents=True, exist_ok=True)
    with ExitStack() as stack:
        lock_file(stack, BASE / "bench22000.lock")
        guard()
        device=imu_device()
        out=Path(tempfile.mkdtemp(dir=BASE,prefix=time.strftime("imu_free_%Y%m%d_%H%M%S_")))
        print("只采集 IMU，每轮 30 秒。结果目录",out)
        print("先退出控制器，物理隔离电机动力，独立支撑并由现场人员监护。仅用可控工装调整，勿徒手推晃。")
        ok=True
        with (out/"summary.txt").open("x") as log:
            for axis,pose in [("pitch","前倾"),("roll","向机器人自身右侧倾")]:
                ans=input(pose+"，确认安全且中立后回车，s 跳过，其他输入退出 > ").strip()
                if ans not in ("","s"):
                    return 2
                result="跳过" if ans else imu_round(out,axis,pose,device,free=True)
                print(pose,result)
                print(pose,result,file=log,flush=True)
                ok &= result.startswith("方向一致")
        print("仅检查方向，不代表可使能。")
        return 0 if ok else 2


def main():
    if sys.argv[1:] == ["--self-test"]:
        import unittest

        sys.modules["bench"] = sys.modules[__name__]
        suite = unittest.defaultTestLoader.discover(str(HERE), pattern="test_bench.py")
        require(suite.countTestCases() > 0, "未找到本地测试")
        return int(not unittest.TextTestRunner(verbosity=2).run(suite).wasSuccessful())
    if sys.argv[1:] == ["--check-build"]:
        check_build()
        print("PASS 本工作区 DM-L1、Cannelloni、22000 配置和依赖检查，未打开设备")
        return 0
    if len(sys.argv) == 3 and sys.argv[1] == "--analyze-log":
        return analyze(sys.argv[2], BASE)
    if sys.argv[1:] == ["--free-imu"]:
        signal.signal(signal.SIGHUP, lambda *_: sys.exit(2))
        signal.signal(signal.SIGTERM, lambda *_: sys.exit(2))
        return free_mode()
    if len(sys.argv) != 1:
        print("用法  bash tools/check22000.sh [--free-imu | --self-test | --check-build | --analyze-log 文件或latest]")
        return 2

    def stop(*args):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGHUP, stop)
    signal.signal(signal.SIGTERM, stop)
    return lab()


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (ValueError, OSError, KeyError, TypeError, AttributeError, yaml.YAMLError) as e:
        sys.exit("停止  " + str(e))
