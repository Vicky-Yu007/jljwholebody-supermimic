"""Read previously saved controller output without opening ROS, CAN or serial devices."""

import math
import re
from pathlib import Path

MARKER = "Stick feedback older than 10 ms"
BEFORE_TX = re.compile(re.escape(MARKER) + r" before TX:\s*([A-Za-z0-9_]+)")
MISSING_STAMP = re.compile(r"Missing stick CAN receive timestamp:\s*([A-Za-z0-9_]+)")
STOP_MODE = re.compile(r"\bmode=stick_stop\b|Mode transition: \w+ -> stick_stop\b")
STOP_REASONS = {
    "Stick stop: missing fresh batch, repeated fault or unsafe hold":
        "保姿中止。新反馈不齐、重复故障或保姿条件不满足，日志未区分三者。",
    "Stick stop: invalid input, passive requested or unstable IMU":
        "保姿中止。检查手柄、回到 passive 的请求及 IMU，不足以认定电机断联。",
    "Stick timeout outside settled standing": "不满足接管初期或静站保姿条件。",
    "outside stationary stop envelope": "超出允许保姿的条件。",
}
STALE = re.compile(r"safety: stale feedback for (\w+) age=([0-9.eE+-]+)s")
FIELD = re.compile(r"\b(\w+)=([\w.+-]+)")
COLOR = re.compile(r"\x1b\[[0-9;]*m")


def polling(fields):
    if not any(k in fields for k in ("poll_gap_ms", "max_poll_gap_8_ms", "poll_snapshot_ms")):
        return ""
    try:
        gap, peak, work = (float(fields[k]) for k in
                           ("poll_gap_ms", "max_poll_gap_8_ms", "poll_snapshot_ms"))
        if not all(math.isfinite(x) and x >= 0 for x in (gap, peak, work)) or gap > peak:
            raise ValueError()
    except (KeyError, ValueError):
        return "轮询计时不完整或不一致。"
    msg = (f"本轮与上轮起点相隔 {gap:.3f} ms，最近至多 8 个间隔峰值 {peak:.3f} ms，"
           f"本轮轮询和取样耗时 {work:.3f} ms。")
    if peak > 10 or work > 10:
        msg += "发现主机控制循环长间隔或取样耗时过长，核查调度和处理负载。"
    return msg


def describe(line):
    """Classify one watchdog line. Timing is relative to the driver's cached state."""
    line = COLOR.sub("", line)
    facts = []
    if STOP_MODE.search(line):
        facts.append("进入或仍在 stick_stop，策略已退出，不能继续推杆。")
    for token, explanation in STOP_REASONS.items():
        if token in line:
            facts.append(explanation)
    invalid = re.search(r"Stick stop: invalid motor (\w+)", line)
    if invalid:
        facts.append(f"保姿中止，{invalid[1]} 的状态、映射或收帧时间无效。")
    missing = MISSING_STAMP.search(line)
    if missing:
        facts.append(f"{missing[1]} 缺少 CAN 接收时间戳。核对主机收帧路径，不能据此判定电机离线。")
    other = STALE.search(line)
    if other:
        facts.append(f"{other[1]} 常规状态保护 age={other[2]} s，检查状态有效性与时间戳。"
                     "不能等同于手柄版 10 ms 超时。")
    tx = BEFORE_TX.search(line)
    if tx:
        facts.append(f"{tx[1]} 在发送前检查时反馈超过 10 ms，本拍未发送。"
                     "这是首个被检测到的超期轴，未必最旧。请核对取样至发送的耗时。")
    if MARKER not in line or tx:
        if not facts:
            return None
        return " ".join(facts) + polling(dict(FIELD.findall(line)))

    fields = dict(FIELD.findall(line.split(MARKER, 1)[1]))
    if "oldest" not in fields:
        facts.append("反馈超过 10 ms。旧日志或记录不完整，缺少轴名，不能归因到左肩或其他电机。")
        return " ".join(facts) + polling(fields)
    out = facts + ["最旧轴", fields["oldest"], fields.get("bus", ""), fields.get("rx_id", "")]
    try:
        age, before, after = (float(fields[k]) for k in
                              ("age_ms", "at_snapshot_ms", "after_snapshot_ms"))
        if (not all(math.isfinite(x) and x >= 0 for x in (age, before, after))
                or age < 10 or abs(age - before - after) > .01):
            raise ValueError()
    except (ValueError, KeyError):
        if "age_ms" in fields and not {"at_snapshot_ms", "after_snapshot_ms"} & fields.keys():
            try:
                age = float(fields["age_ms"])
                if math.isfinite(age) and age >= 10:
                    out.append(f"记录的反馈年龄 {age:.3f} ms，缺少取样分段时间，无法确定超时阶段。")
                else:
                    raise ValueError()
            except ValueError:
                out.append("反馈年龄无效，无法确定超时阶段。")
        else:
            out.append("计时字段缺失或不一致，无法确定超时阶段。")
    else:
        out.append(f"总年龄 {age:.3f} ms，取样时 {before:.3f} ms，取样后 {after:.3f} ms。")
        if before > 10:
            out.append("取样时已超时。查该轴有效回包、解码和控制循环轮询间隔。")
        else:
            out.append("取样后才越过阈值。核对取样时余量、控制线程调度及处理耗时。")
    peers = fields.get("rx_peers_decoded_since_last", "")
    rejected = fields.get("rx_rejected_since_last", "")
    if rejected.isdecimal() and int(rejected):
        out.append(f"该反馈 ID 另有 {rejected} 帧被拒，检查帧长度、格式和 ID。")
    if peers.isdecimal():
        out.append(f"同期同路其他轴解码 {peers} 帧。" if int(peers)
                   else "同期同路未解码到其他轴，检查整路及主机轮询。")
    out.append(polling(fields))
    return " ".join(x for x in out if x)


def analyze(value, base):
    if value == "latest":
        paths = [p for p in base.glob("22000_*/live.log") if p.is_file()]
        if not paths:
            raise ValueError("未找到 ~/jlj-tests/22000_*/live.log，请指定本轮日志路径")
        path = max(paths, key=lambda p: p.stat().st_mtime_ns)
    else:
        path = Path(value).expanduser()
    if not path.is_file():
        raise ValueError("需要现有的普通日志文件")
    print("仅读取日志，请核对试验轮次", path)
    count = 0
    stop_status_seen = False
    with path.open(encoding="utf-8", errors="replace") as fp:
        for i, line in enumerate(fp, 1):
            # Status can repeat at high rate. Keep all transition and fault lines.
            clean = COLOR.sub("", line)
            if "Mode transition:" in clean:
                stop_status_seen = bool(STOP_MODE.search(clean))
            elif "mode=" in clean:
                stopped = bool(STOP_MODE.search(clean))
                if stopped and stop_status_seen and not any(
                    key in clean for key in (MARKER, "Stick stop:", "Missing stick", "safety:")
                ):
                    continue
                stop_status_seen = stopped
            text = describe(clean)
            if text:
                count += 1
                print(f"第 {i} 行  {text}")
    print(f"命中 {count} 行反馈或保姿记录。行数不等于故障次数。")
    print("日志不能单独判定硬件故障。未命中也不能证明通信正常。")
    return 2 if count else 0
