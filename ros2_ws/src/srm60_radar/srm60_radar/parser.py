#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SRM60RW20 帧解析模块（纯标准库，无 ROS2 依赖）。

逻辑源自 TI Industrial_Visualizer，按 SRM60RW20 规格书 TLV 1020 裁剪。
点元组结构: (frame, x, y, z, dopp, snr, range, azi_deg)
"""

import math
import struct
import time

MAGIC = bytes([0x02, 0x01, 0x04, 0x03, 0x06, 0x05, 0x08, 0x07])
HEADER = struct.Struct("<8s8I")       # 40 bytes
TLV_HEADER = struct.Struct("<II")     # type, length
POINT_UNIT = struct.Struct("<5f")     # elev, azi, dopp, range, snr 单位
POINT = struct.Struct("<bbhHH")       # elev, azi, dopp, range, snr (8 bytes)

TLV_POINTCLOUD = 1020
TLV_TARGET = 1021

# 点元组各字段下标（避免散落的数字下标）
P_FRAME, P_X, P_Y, P_Z, P_DOPP, P_SNR, P_RANGE, P_AZI_DEG = range(8)


def parse_frame(frame):
    """解析一整帧。返回 dict；points 为点元组列表。"""
    out = {"error": 0, "points": []}
    if len(frame) < HEADER.size:
        out["error"] = 1
        return out

    magic, ver, total, plat, fnum, ts, nobj, ntlv, sub = HEADER.unpack_from(frame, 0)
    if magic != MAGIC:
        out["error"] = 2
        return out

    out.update(frame_num=fnum, num_obj=nobj, num_tlvs=ntlv,
               version=ver, platform=plat, timestamp=ts)

    off = HEADER.size
    for _ in range(ntlv):
        if off + TLV_HEADER.size > len(frame):
            out["error"] = 3
            break
        tlv_type, tlv_len = TLV_HEADER.unpack_from(frame, off)
        off += TLV_HEADER.size
        body = frame[off:off + tlv_len]
        off += tlv_len

        if tlv_type == TLV_POINTCLOUD and len(body) >= POINT_UNIT.size:
            eu, au, du, ru, su = POINT_UNIT.unpack_from(body, 0)
            npts = (len(body) - POINT_UNIT.size) // POINT.size
            for i in range(npts):
                e, a, d, r, s = POINT.unpack_from(body, POINT_UNIT.size + i * POINT.size)
                elev = e * eu          # rad
                azi = a * au           # rad
                dopp = d * du          # m/s
                rng = r * ru           # m
                snr = s * su           # dB
                x = rng * math.sin(azi) * math.cos(elev)
                y = rng * math.cos(azi) * math.cos(elev)
                z = rng * math.sin(elev)
                out["points"].append((fnum, x, y, z, dopp, snr, rng, math.degrees(azi)))
        # 1021 目标 TLV 实测恒为 0，不解析；其余类型忽略

    calc = 32 * ((off + 31) // 32)
    out["len_ok"] = (calc == total)
    return out


class FrameReader:
    """从字节流中按 magicWord + totalPacketLen 稳定切帧。"""

    def __init__(self, source):
        self.src = source
        self.buf = bytearray()
        self.synced = False

    def read_frame(self, timeout_s=5.0):
        deadline = time.time() + timeout_s
        while time.time() < deadline:
            if not self.synced:
                idx = self.buf.find(MAGIC)
                if idx < 0:
                    self.buf = self.buf[-len(MAGIC):]
                else:
                    del self.buf[:idx]
                    self.synced = True
            if self.synced and len(self.buf) >= 16:
                total = struct.unpack_from("<I", self.buf, 12)[0]
                if not (40 <= total <= 65536):
                    self.synced = False
                    del self.buf[:8]
                    continue
                if len(self.buf) >= total:
                    frame = bytes(self.buf[:total])
                    del self.buf[:total]
                    self.synced = False
                    return frame
            chunk = self.src.read(4096)
            if chunk:
                self.buf.extend(chunk)
            else:
                time.sleep(0.01)
        return None


class HexLogSource:
    """把 SSCOM 十六进制文本日志当作字节流读取（离线复现）。"""

    def __init__(self, path):
        with open(path, "r", encoding="utf-8", errors="replace") as f:
            toks = f.read().split()
        self.data = bytes(int(t, 16) for t in toks
                          if len(t) == 2 and all(c in "0123456789abcdefABCDEF" for c in t))
        self.pos = 0

    def read(self, n):
        part = self.data[self.pos:self.pos + n]
        self.pos += len(part)
        return part


def selftest_main():
    """自检：离线 hex 日志回放，或用 --port 实时串口读取并解析。"""
    import argparse
    ap = argparse.ArgumentParser(description="SRM60RW20 parser selftest")
    ap.add_argument("log", nargs="?", default=None,
                    help="SSCOM hex log path for offline replay")
    ap.add_argument("--port", default=None,
                    help="serial port for live capture, e.g. /dev/ttyACM0")
    ap.add_argument("--baud", type=int, default=921600,
                    help="serial baudrate (default: 921600)")
    ap.add_argument("--frames", type=int, default=5,
                    help="frame count; 0 = unlimited in live mode, until EOF in replay mode")
    args = ap.parse_args()

    if args.port and args.log:
        ap.error("give either a log path or --port, not both")
    if not args.port and not args.log:
        ap.error("need a log path or --port")

    if args.port:
        try:
            import serial
        except ImportError:
            ap.error("pyserial missing: sudo apt install python3-serial")
        try:
            src = serial.Serial(args.port, args.baud, timeout=0.1)
        except Exception as exc:
            ap.error("open %s failed: %s" % (args.port, exc))
        timeout_s = 1.0
        print("serial opened: %s @ %d" % (args.port, args.baud))
    else:
        src = HexLogSource(args.log)
        timeout_s = 2.0

    reader = FrameReader(src)
    count = 0
    total_pts = 0
    unlimited = (args.frames == 0)
    interrupted = False
    try:
        while unlimited or count < args.frames:
            frame = reader.read_frame(timeout_s=timeout_s)
            if frame is None:
                if args.port:
                    continue
                break
            res = parse_frame(frame)
            count += 1
            total_pts += len(res["points"])
            print("frame=%6d nobj=%3d parsed=%3d len_ok=%s error=%d"
                  % (res["frame_num"], res["num_obj"], len(res["points"]),
                     res["len_ok"], res["error"]), flush=True)
            if res["points"]:
                p = res["points"][0]
                print("  first XYZ=(%.3f, %.3f, %.3f) range=%.3f snr=%.2f"
                      % (p[P_X], p[P_Y], p[P_Z], p[P_RANGE], p[P_SNR]))
    except KeyboardInterrupt:
        interrupted = True
    finally:
        if args.port:
            src.close()
    print("selftest done: %d frames, %d points%s"
          % (count, total_pts, " (interrupted)" if interrupted else ""))


if __name__ == "__main__":
    selftest_main()
