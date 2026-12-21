#!/usr/bin/env python3
"""Offline Ethernet + Cannelloni v2 decoder adapted from the local shoulder diagnostic."""

import struct

MAGIC = {
    bytes.fromhex(x): (order, scale)
    for x, order, scale in (
        ("d4c3b2a1", "<", 1000),
        ("a1b2c3d4", ">", 1000),
        ("4d3cb2a1", "<", 1),
        ("a1b23c4d", ">", 1),
    )
}


def require(condition, reason):
    if not condition:
        raise ValueError(reason)


def records(f):
    header = f.read(24)
    require(len(header) == 24 and header[:4] in MAGIC, "需要经典 pcap 文件（非 pcapng）")
    order, scale = MAGIC[header[:4]]
    major, minor, _, _, snap, linktype = struct.unpack(order + "HHIIII", header[4:])
    require((major, minor) == (2, 4) and linktype & 0xFFFF == 1, "仅支持 Ethernet pcap 2.4")
    while True:
        head = f.read(16)
        if not head:
            return
        require(len(head) == 16, "pcap 记录头截断")
        sec, sub, size, original = struct.unpack(order + "IIII", head)
        require(size <= min(snap, 16 * 1024 * 1024, original), "pcap 记录长度非法")
        data = f.read(size)
        require(len(data) == size, "pcap 文件尾截断")
        yield sec * 10**9 + sub * scale, data, size < original


def udp(data, host, bridge):
    require(len(data) >= 14, "Ethernet 头截断")
    offset = 14
    while data[offset - 2 : offset] in (b"\x81\x00", b"\x88\xa8", b"\x91\x00"):
        offset += 4
        require(len(data) >= offset, "VLAN 头截断")
    if data[offset - 2 : offset] != b"\x08\x00":
        return
    ip = data[offset:]
    require(len(ip) >= 20 and ip[0] >> 4 == 4, "IPv4 头不完整")
    if ip[9] != 17:
        return
    direction = {(host, bridge): "TX", (bridge, host): "RX"}.get((ip[12:16], ip[16:20]))
    if not direction:
        return
    ihl = (ip[0] & 15) * 4
    length = int.from_bytes(ip[2:4], "big")
    require(not int.from_bytes(ip[6:8], "big") & 0x3FFF, "IPv4 分片未重组")
    require(ihl >= 20 and ihl + 8 <= length <= len(ip), "IPv4 长度异常")
    src, dst, n = struct.unpack_from("!HHH", ip, ihl)
    if dst not in (14000, 14001, 14002, 14003):
        if src in (14000, 14001, 14002, 14003):
            raise ValueError("UDP 目的端口不符")
        return
    require(n >= 8 and ihl + n == length, "UDP 长度异常")
    return "vcan" + str(dst - 14000), direction, src != dst, ip[ihl + 8 : length]


def decode(payload):
    # Validated against third_party/cannelloni/{cannelloni.h,parser.cpp}.
    require(len(payload) >= 5, "隧道头截断")
    version, op, seq, count = struct.unpack_from("!BBBH", payload)
    require((version, op) == (2, 0), "非 Cannelloni v2 DATA")
    pos, frames = 5, []
    for _ in range(count):
        require(pos + 5 <= len(payload), "CAN 帧头截断")
        identifier, dlc = struct.unpack_from("!IB", payload, pos)
        pos += 5
        fd, n = bool(dlc & 128), dlc & 127
        require(n <= (64 if fd else 8), "CAN 长度异常")
        if fd:
            require(pos < len(payload), "CAN FD flags 缺失")
            pos += 1
        if identifier & 0x40000000:  # CAN_RTR_FLAG, no data on the wire
            n = 0
        require(pos + n <= len(payload), "CAN 数据截断")
        frames.append((identifier, payload[pos : pos + n], "FD" if fd else "Classic"))
        pos += n
    require(pos == len(payload), "隧道帧计数和载荷长度不一致")
    return seq, frames
