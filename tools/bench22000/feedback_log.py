"""Read previously saved controller output without opening ROS, CAN or serial devices."""

import math
import re
from pathlib import Path

MARKER = "Stick feedback older than 10 ms"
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
    other = STALE.search(line)
    if MARKER not in line:
        if other:
            return (f"{other[1]}  常规状态保护 age={other[2]} s，"
                    "检查状态有效性与时间戳。不能等同于手柄版 10 ms 超时。"
                    + polling(dict(FIELD.findall(line))))
        return None

    fields = dict(FIELD.findall(line.split(MARKER, 1)[1]))
    if "oldest" not in fields:
        return "反馈超过 10 ms。旧日志或记录不完整，缺少轴名，不能归因到左肩或其他电机。"
    out = [fields["oldest"], fields.get("bus", "总线未知"), fields.get("rx_id", "")]
    try:
        age, before, after = (float(fields[k]) for k in
                              ("age_ms", "at_snapshot_ms", "after_snapshot_ms"))
        if (not all(math.isfinite(x) and x >= 0 for x in (age, before, after))
                or age < 10 or abs(age - before - after) > .01):
            raise ValueError()
    except (ValueError, KeyError):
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
    with path.open(encoding="utf-8", errors="replace") as fp:
        for i, line in enumerate(fp, 1):
            text = describe(line)
            if text:
                count += 1
                print(f"第 {i} 行  {text}")
    print(f"命中 {count} 行反馈保护记录。重复行可能属于同一事件。")
    print("日志不能单独判定硬件故障。未命中也不能证明通信正常。")
    return 2 if count else 0
