"""Pure calculations on stored data. All angles below are degrees."""

import csv
import math
import statistics as stats
from collections import defaultdict
from ipaddress import IPv4Address

from packets import decode, records, require, udp

HOST = "192.168.1.158"
LINK = "192.168.1.157"
LEFT, RIGHT = "left_shoulder_yaw", "right_shoulder_yaw"
FOCUS = (LEFT, RIGHT, "left_shoulder_pitch", "left_shoulder_roll", "left_elbow")
ROUNDS = 10


def csv_out(path, rows):
    if not rows:
        return
    with path.open("w", newline="") as f:
        out = csv.DictWriter(f, fieldnames=rows[0])
        out.writeheader()
        out.writerows(rows)


def imu_data(rows, axis):
    """Isolated +pitch (forward), +roll (right). Never infer signs from stillness."""
    require(axis in ("pitch", "roll"), "未知测试轴")
    require(len(rows) >= 9000, "IMU 样本不足，检查 1000 Hz 数据流")
    stamps = [int(r["source_ns"]) for r in rows]
    t = [(u - stamps[0]) * 1e-9 for u in stamps]
    dt = [b - a for a, b in zip(t, t[1:])]
    require(
        stamps[0] > 0 and min(dt) > 0 and max(dt) <= 0.010 and 9.5 < t[-1] < 10.5,
        "IMU 时间戳异常、间断超过 10 ms 或窗口不完整",
    )
    values = {
        k: [float(r[k]) for r in rows]
        for k in ("pitch", "roll", "gx", "gy", "gz", "ax", "ay", "az", "tilt")
    }
    require(all(math.isfinite(x) for v in values.values() for x in v), "IMU 出现非有限值")
    windows = [[i for i, u in enumerate(t) if abs(u - mid) < 0.45] for mid in (1, 5, 9)]
    require(min(map(len, windows)) >= 750, "静止窗口样本不足")

    def av(k, j):
        return stats.mean(values[k][i] for i in windows[j])

    def delta(key, j):
        # For ZYX and a zero mount offset, (-qx,-qy,qz,qw) negates
        # roll/pitch only, exactly as the dedicated DM-L1 profile does.
        return av(key, 0) - av(key, j)

    gyro, acc, sign, other = (
        ("gy", "ax", -1, "roll") if axis == "pitch" else ("gx", "ay", 1, "pitch")
    )
    bias = av(gyro, 0)

    def integral(a, b):
        x = values[gyro]
        return math.degrees(
            sum(((x[i] + x[i + 1]) * 0.5 - bias) * d for i, d in enumerate(dt) if a <= t[i] < b)
        )

    def force_angle(j):
        return math.degrees(math.atan2(sign * av(acc, j), av("az", j)))

    angle, outward, back = delta(axis, 1), integral(1, 5), integral(5, 9)
    accel = force_angle(1) - force_angle(0)
    cross, residual = delta(other, 1), delta(axis, 2)
    errors = []
    if min(av("az", j) for j in range(3)) < 8 or any(
        abs(math.sqrt(sum(av(k, j) ** 2 for k in ("ax", "ay", "az"))) - 9.81) > 0.65
        for j in range(3)
    ):
        errors.append("静止比力异常，检查坐标、传感器或支撑")
    if max(abs(av(k, 0)) for k in ("pitch", "roll")) > 5:
        errors.append("起始姿态偏离中立")
    if (
        max(stats.pstdev(values[k][i] for i in w) for k in ("pitch", "roll") for w in windows)
        > 0.30
    ):
        errors.append("中立或保持阶段不够平稳")
    if max(abs(av(k, 0)) for k in ("gx", "gy", "gz")) > 0.035:
        errors.append("初始角速度或偏差较大")
    if max(values["tilt"]) > 9:
        errors.append("超出小角度检查范围")
    if min(abs(x) for x in (angle, outward, back, accel)) < 1.0:
        errors.append("动作太小或时序不符，方向无法确认")
    elif angle < 0 or outward < 0 or back > 0 or accel < 0:
        errors.append("方向与指定动作冲突，核对实际倾斜方向和安装轴")
    if abs(angle) > 5.5 or max(abs(outward - angle), abs(back + angle), abs(accel - angle)) > max(
        0.85, 0.30 * abs(angle)
    ):
        errors.append("角度、陀螺积分或比力估角不一致")
    if abs(cross) > max(0.8, 0.4 * abs(angle)):
        errors.append("另一轴变化明显，检查安装或动作串轴")
    if max(abs(residual), abs(delta(other, 2))) > 0.8:
        errors.append("回中残差大")
    return dict(
        axis=axis,
        raw_delta_deg=round(-angle, 3),
        corrected_deg=round(angle, 3),
        gyro_out_deg=round(outward, 3),
        gyro_back_deg=round(back, 3),
        accel_deg=round(accel, 3),
        return_deg=round(residual, 3),
        cross_deg=round(cross, 3),
        samples=len(t),
        max_gap_ms=round(1000 * max(dt), 3),
        result="需复核" if errors else "方向一致",
        detail="，".join(errors),
    )


def wire_packets(path):
    """Recover exact CAN payloads and NIC timestamps, without transmitting."""
    with path.open("rb") as f:
        for stamp, data, truncated in records(f):
            require(not truncated, "网卡抓包被截断")
            item = udp(data, IPv4Address(HOST).packed, IPv4Address(LINK).packed)
            if item is None:
                continue
            bus, direction, unequal_ports, payload = item
            require(not unequal_ports, "网桥源和目的端口不一致，请核对通道映射")
            seq, frames = decode(payload)
            for can_id, content, kind in frames:
                yield dict(
                    ns=stamp,
                    bus=bus,
                    direction=direction,
                    seq=seq,
                    can_id=can_id,
                    payload=content.hex(),
                    kind=kind,
                )


def link_rows(rows, frames):
    """Match TX and RX one by one by bus, ID, bytes and a bounded time window.
    The protocol has no transaction number. Never borrow a reply from another round.
    """
    problems = []
    by_bus = defaultdict(list)
    for i, f in enumerate(frames):
        by_bus[f["bus"], f["direction"]].append((i, f))
    used = set()
    for r in rows:
        r.update(wire_ms="", host_before_ms="", host_after_ms="", link="未确认")
        sent = int(r["tx_ns"])
        ident = int(r["can_id"])
        tx = [
            (i, f)
            for i, f in by_bus[r["bus"], "TX"]
            if i not in used
            and f["can_id"] == 2047
            and f["payload"] == r["request"]
            and -1e6 <= f["ns"] - sent < 250e6
        ]
        if len(tx) != 1:
            r["link"] = "网卡请求缺失或无法唯一配对"
            problems.append(r["link"])
            continue
        i, f = tx[0]
        used.add(i)
        r["host_before_ms"] = round((f["ns"] - sent) * 1e-6, 3)
        rx = [
            (j, g)
            for j, g in by_bus[r["bus"], "RX"]
            if j not in used
            and g["can_id"] == int(r["master_id"])
            and len(g["payload"]) == 16
            and int(g["payload"][:2], 16) & 15 == ident
            and 0 <= g["ns"] - f["ns"] <= 250e6
        ]
        if not rx:
            r["link"] = "网卡有请求，未见匹配回复"
        elif len(rx) != 1:
            r["link"] = "网卡回复重复，无法唯一配对"
        else:
            j, g = rx[0]
            used.add(j)
            r["wire_ms"] = round((g["ns"] - f["ns"]) * 1e-6, 3)
            if r["reply"] and r["response_ms"] != "":
                r["host_after_ms"] = round(float(r["response_ms"]) - (g["ns"] - sent) * 1e-6, 3)
            if not r["reply"]:
                r["link"] = "网卡有候选回复，应用未收到"
            elif g["payload"] != r["reply"] or r["rx_id"] != g["can_id"]:
                r["link"] = "网卡和应用回复内容不一致"
            elif r["status"] != "disabled":
                r["link"] = "驱动状态异常或帧格式异常，需复核"
            elif r["host_before_ms"] < -0.2 or r["host_after_ms"] < -0.2:
                r["link"] = "抓包与应用时序不一致，查系统时钟或重复包"
            elif r["wire_ms"] >= 10:
                r["link"] = "网卡往返达到 10 ms，优先查网桥、总线和驱动器"
            elif float(r["response_ms"]) >= 10:
                where = "发送侧" if r["host_before_ms"] > r["host_after_ms"] else "接收侧"
                r["link"] = "应用往返较慢，优先查主机" + where + "调度和隧道转发"
            else:
                r["link"] = "一致"
        if r["link"] != "一致":
            problems.append(r["link"])
    if len(used) != len(frames):
        problems.append(f"网卡有 {len(frames) - len(used)} 个未配对帧，检查抓包及其他流量")
    return list(dict.fromkeys(problems))


def summarize(rows, motors):
    result = []
    for m in motors:
        part = [r for r in rows if r["motor"] == m["name"]]
        times = [float(r["response_ms"]) for r in part if r["status"] == "disabled"]
        wire = [float(r["wire_ms"]) for r in part if r.get("wire_ms", "") != ""]
        missed = sum(r["status"] == "no_reply" for r in part)
        slow = sum(x >= 10 for x in times)
        unexpected = len(part) - len(times) - missed
        indices = {int(r["round"]) for r in part}
        complete = len(part) == ROUNDS and indices == set(range(1, ROUNDS + 1))
        links = list(
            dict.fromkeys(r.get("link", "未确认") for r in part if r.get("link") != "一致")
        )
        ok = complete and not (slow or unexpected or missed or links)
        result.append(
            dict(
                bus=m["interface"],
                motor=m["name"],
                can_id=m["can_id"],
                master_id=m["master_id"],
                sent=len(part),
                disabled=len(times),
                no_reply=missed,
                unexpected=unexpected,
                ge10=slow,
                median_ms=round(stats.median(times), 3) if times else "",
                max_ms=round(max(times), 3) if times else "",
                nic_max_ms=round(max(wire), 3) if wire else "",
                result="完整" if ok else ("未测" if not part else "需复核"),
                detail="，".join(links),
            )
        )
    return result


def focus_summary(summary):
    by = {r["motor"]: r for r in summary}
    left = by[LEFT]
    lines = ["左肩 yaw 对照（失能回复/请求，应用中位/最大 ms，网卡最大 ms，未回/慢回）"]
    for name in FOCUS:
        r = by[name]
        val = lambda k: str(r[k]) if r[k] != "" else "—"
        lines.append(
            f"{r['bus']} {name:<21} {r['disabled']}/{r['sent']}  "
            f"{val('median_ms')}/{val('max_ms')}  {val('nic_max_ms')}  "
            f"{r['no_reply']}/{r['ge10']}  {r['detail']}"
        )
    bad = lambda r: bool(r["no_reply"] or r["ge10"] or r["unexpected"] or r["detail"])
    if not left["sent"]:
        lines.append("本次未取得左肩 yaw 测量。")
    elif bad(left):
        others = [r for r in summary if r["bus"] == "vcan0" and r["motor"] != LEFT]
        if any(bad(o) for o in others):
            lines.append("vcan0 还有其他异常，优先检查共用的网桥通道、接头和主机时序。")
        elif all(o["sent"] >= left["sent"] for o in others + [by[RIGHT]]):
            if bad(by[RIGHT]):
                lines.append("两侧 yaw 均有异常，核对两路 0x03/0x13 的配置、收发和相关线束。")
            else:
                lines.append("异常集中在左肩 yaw。优先排查 vcan0 的 0x03/0x13、局部线束及驱动器。")
        else:
            lines.append("左肩 yaw 有异常，对照采样不完整。")
    elif left["result"] == "完整":
        lines.append("本次静态查询未复现左肩 yaw 超时，不能排除带载或高频控制时的间歇故障。")
    else:
        lines.append("左肩 yaw 样本不全，不能判定。")
    return lines
