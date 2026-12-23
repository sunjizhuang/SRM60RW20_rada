#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UDP 旁路：把点云帧发送给局域网非 ROS2 设备。

支持两种格式：
  json   - 文本 JSON，易调试、跨语言
  binary - 紧凑二进制，低 CPU / 低带宽

点数组顺序固定为 [x, y, z, doppler, snr]，与 README 约定一致。
"""

import json
import socket
import struct
import time

BINARY_MAGIC = b"SRM6"
BINARY_HEADER = struct.Struct("<4sIdH")   # magic, frame(uint32), stamp(float64), count(uint16)
BINARY_POINT = struct.Struct("<5f")       # x, y, z, dopp, snr


class UDPBridge:
    def __init__(self, host, port, fmt="json"):
        self.host = host
        self.port = int(port)
        self.fmt = fmt if fmt in ("json", "binary") else "json"
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        # 广播地址需显式开启 SO_BROADCAST
        if self.host.endswith(".255") or self.host.lower() in ("broadcast", "<broadcast>"):
            self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
        self.target = (self.host, self.port)
        self.sent = 0
        self.failed = 0

    def send_frame(self, frame_num, frame_id, points, stamp=None):
        if stamp is None:
            stamp = time.time()
        # 入口统一为 5 元素 [x, y, z, dopp, snr]；坐标变换由调用方负责
        rows = [(float(p[0]), float(p[1]), float(p[2]), float(p[3]), float(p[4]))
                for p in points]
        try:
            if self.fmt == "json":
                payload = {
                    "frame": int(frame_num),
                    "stamp": stamp,
                    "frame_id": frame_id,
                    "count": len(rows),
                    "points": [list(r) for r in rows],
                }
                data = json.dumps(payload, separators=(",", ":")).encode("utf-8")
            else:
                parts = [BINARY_HEADER.pack(BINARY_MAGIC, int(frame_num) & 0xFFFFFFFF,
                                            float(stamp), len(rows) & 0xFFFF)]
                parts.extend(BINARY_POINT.pack(*r) for r in rows)
                data = b"".join(parts)
            self.sock.sendto(data, self.target)
            self.sent += 1
        except OSError:
            self.failed += 1

    def close(self):
        self.sock.close()
