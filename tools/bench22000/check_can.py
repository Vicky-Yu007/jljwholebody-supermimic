#!/usr/bin/python3
"""Read-only four-channel LinkX / vcan check. Never launch daemons or send CAN frames."""

import json
import os
import re
import subprocess
import sys
from pathlib import Path


def require(ok, msg):
    if not ok:
        sys.exit("STOP  " + msg)


def output(*args):
    return subprocess.check_output(args, text=True)


def ports():
    return output("ss", "-H", "-u", "-a", "-n", "-p").splitlines()


def channel(i, lines):
    dev = "vcan" + str(i)
    port = str(14000 + i)
    pf = Path("/tmp/cannelloni_" + dev + ".pid")
    sockets = [s for s in lines if len(s.split()) >= 5 and s.split()[3].endswith(":" + port)]
    info = Path("/sys/class/net") / dev
    require(info.exists() and pf.is_file() and not pf.is_symlink(), dev + " 缺少接口或 PID 文件")
    x = json.loads(output("ip", "-j", "-d", "link", "show", "dev", dev))[0]
    require(
        x.get("linkinfo", {}).get("info_kind") == "vcan" and "UP" in x["flags"] and x["mtu"] == 72,
        dev + " 类型、UP 或 MTU 异常",
    )
    pid = pf.read_text().strip()
    require(pid.isdigit() and int(pid) > 1, dev + " PID 无效")
    proc = Path("/proc") / pid
    require((proc / "exe").resolve() == exe, dev + " 网桥进程或程序路径不匹配")
    args = (proc / "cmdline").read_bytes().decode().split(chr(0))
    for flag, value in [("-I", dev), ("-R", link), ("-r", port), ("-l", port), ("-t", "50")]:
        require(flag in args and args[args.index(flag) + 1] == value, dev + " 进程参数异常 " + flag)
    require(
        len(sockets) == 1 and ("pid=" + pid + ",") in sockets[0], dev + " UDP 端口与 PID 不匹配"
    )
    print(
        dev,
        "UP MTU=72",
        "PID=" + pid,
        link + ":" + port,
        "RX/TX 帧数",
        *(
            str((info / "statistics" / (side + "_packets")).read_text().strip())
            for side in ("rx", "tx")
        ),
    )


net, link = os.environ["NET"], os.environ["LINK"]
exe = (Path.cwd() / "third_party/cannelloni/build/cannelloni").resolve()
require(os.access(exe, os.X_OK), "网桥程序不可用")
require(
    re.fullmatch(r"en[a-zA-Z0-9_.-]+|eth[0-9]+", net) and link == "192.168.1.157",
    "与本次现场设备不符",
)
require((Path("/sys/class/net") / net / "carrier").read_text().strip() == "1", "网线没有连接")
route = json.loads(output("ip", "-j", "route", "get", link))[0]
require(
    route.get("dev") == net
    and route.get("prefsrc") == "192.168.1.158"
    and not route.get("gateway"),
    "路由或本机地址发生变化",
)
print("路由", net, route["prefsrc"], "→", link)
lines = ports()
for i in range(4):
    channel(i, lines)
print("PASS 主机侧四路网桥检查，未验证电机通信")
