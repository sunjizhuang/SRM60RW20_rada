#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SRM60RW20 ROS2 节点：发布 sensor_msgs/PointCloud2 + 静态 TF + UDP 旁路。

坐标约定：
  parser.py 原始 XYZ 为雷达局部坐标（+Y 正前方、+X 方位+90度、+Z 上方）。
  本节点将其转换为 ROS 标准轴（+X 前、+Y 左、+Z 上）后发布，
  安装高度与下倾角通过 base_link -> radar_link 静态 TF 表达。

线程模型：
  串口读取在独立线程中阻塞执行；定时器仅做队列出队与发布，不阻塞 executor。
"""

import math
import queue
import struct
import threading
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import StaticTransformBroadcaster

from .parser import (FrameReader, HexLogSource, parse_frame,
                     P_X, P_Y, P_Z, P_DOPP, P_SNR)
from .udp_bridge import UDPBridge

POINT_STEP = 20  # 5 x float32


def euler_to_quaternion(roll, pitch, yaw):
    """标准 ZYX 欧拉角转四元数，返回 (x, y, z, w)。"""
    cy, sy = math.cos(yaw * 0.5), math.sin(yaw * 0.5)
    cp, sp = math.cos(pitch * 0.5), math.sin(pitch * 0.5)
    cr, sr = math.cos(roll * 0.5), math.sin(roll * 0.5)
    return (cr * cp * cy + sr * sp * sy,
            sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy,
            cr * cp * sy - sr * sp * cy)


class RadarNode(Node):
    def __init__(self):
        super().__init__("radar_node")

        # ---- 参数 ----
        self.declare_parameter("port", "/dev/ttyACM0")
        self.declare_parameter("baud", 921600)
        self.declare_parameter("replay", "")
        self.declare_parameter("read_timeout", 5.0)
        self.declare_parameter("topic_name", "/radar/points")
        self.declare_parameter("frame_id", "radar_link")
        self.declare_parameter("queue_size", 2)
        self.declare_parameter("publish_tf", True)
        self.declare_parameter("parent_frame", "base_link")
        self.declare_parameter("mount_height", 0.50)
        self.declare_parameter("mount_pitch_deg", 10.0)
        self.declare_parameter("mount_yaw_deg", 0.0)
        self.declare_parameter("mount_x", 0.0)
        self.declare_parameter("mount_y", 0.0)
        self.declare_parameter("enable_udp", True)
        self.declare_parameter("udp_host", "192.168.1.255")
        self.declare_parameter("udp_port", 5005)
        self.declare_parameter("udp_format", "json")

        g = lambda name: self.get_parameter(name).value
        self.port = str(g("port"))
        self.baud = int(g("baud"))
        self.replay = str(g("replay"))
        self.read_timeout = float(g("read_timeout"))
        self.topic_name = str(g("topic_name"))
        self.frame_id = str(g("frame_id"))
        self.publish_tf = bool(g("publish_tf"))
        self.parent_frame = str(g("parent_frame"))
        self.mount_height = float(g("mount_height"))
        self.mount_pitch_deg = float(g("mount_pitch_deg"))
        self.mount_yaw_deg = float(g("mount_yaw_deg"))
        self.mount_x = float(g("mount_x"))
        self.mount_y = float(g("mount_y"))
        self.enable_udp = bool(g("enable_udp"))

        # ---- 发布者 ----
        self.publisher = self.create_publisher(PointCloud2, self.topic_name, 10)
        if self.publish_tf:
            self._publish_static_tf()

        # ---- UDP 旁路 ----
        self.udp = None
        if self.enable_udp:
            self.udp = UDPBridge(str(g("udp_host")), int(g("udp_port")),
                                 str(g("udp_format")))
            self.get_logger().info("UDP bridge -> %s:%d (%s)" %
                                   (self.udp.host, self.udp.port, self.udp.fmt))

        # ---- 串口线程与队列 ----
        qsize = max(1, int(g("queue_size")))
        self._queue = queue.Queue(maxsize=qsize)
        self._stop = threading.Event()
        self._thread = threading.Thread(target=self._serial_loop, daemon=True)
        self._thread.start()
        self._timer = self.create_timer(0.01, self._publish_from_queue)  # 100 Hz 检查

        self.get_logger().info("radar_node ready: %s @ %d -> %s" %
                               ("replay:" + self.replay if self.replay else self.port,
                                self.baud, self.topic_name))

    # ------------------------------------------------------------------
    def _publish_static_tf(self):
        br = StaticTransformBroadcaster(self)
        t = TransformStamped()
        t.header.stamp = self.get_clock().now().to_msg()
        t.header.frame_id = self.parent_frame
        t.child_frame_id = self.frame_id
        t.transform.translation.x = self.mount_x
        t.transform.translation.y = self.mount_y
        t.transform.translation.z = self.mount_height
        q = euler_to_quaternion(0.0,
                                math.radians(self.mount_pitch_deg),
                                math.radians(self.mount_yaw_deg))
        t.transform.rotation.x, t.transform.rotation.y = q[0], q[1]
        t.transform.rotation.z, t.transform.rotation.w = q[2], q[3]
        br.sendTransform(t)
        self.get_logger().info("static TF: %s -> %s (h=%.2fm pitch=%.1fdeg yaw=%.1fdeg)" %
                               (self.parent_frame, self.frame_id, self.mount_height,
                                self.mount_pitch_deg, self.mount_yaw_deg))

    # ------------------------------------------------------------------
    def _serial_loop(self):
        src = None
        try:
            if self.replay:
                src = HexLogSource(self.replay)
                self.get_logger().info("replay mode: %s" % self.replay)
            else:
                import serial
                src = serial.Serial(self.port, self.baud,
                                    parity=serial.PARITY_NONE,
                                    stopbits=serial.STOPBITS_ONE,
                                    timeout=0.2)
                self.get_logger().info("serial opened: %s @ %d" % (self.port, self.baud))

            reader = FrameReader(src)
            while not self._stop.is_set():
                frame = reader.read_frame(timeout_s=1.0)
                if frame is None:
                    continue
                res = parse_frame(frame)
                if res.get("error"):
                    self.get_logger().warn("parse error=%d" % res["error"],
                                           throttle_duration_sec=5.0)
                    continue
                item = (res, time.time())
                try:
                    self._queue.put_nowait(item)
                except queue.Full:
                    try:
                        self._queue.get_nowait()   # 丢最旧帧
                    except queue.Empty:
                        pass
                    try:
                        self._queue.put_nowait(item)
                    except queue.Full:
                        pass
        except Exception as exc:
            self.get_logger().error("serial loop failed: %s" % exc)
        finally:
            if src is not None and hasattr(src, "close"):
                src.close()

    # ------------------------------------------------------------------
    @staticmethod
    def _to_ros_axes(x, y, z):
        """雷达局部(+Y前/+X右/+Z上) -> ROS(+X前/+Y左/+Z上)。"""
        return y, -x, z

    def _build_pc2(self, points, stamp):
        n = len(points)
        msg = PointCloud2()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.height = 1
        msg.width = n
        msg.fields = [
            PointField(name="x", offset=0, datatype=PointField.FLOAT32, count=1),
            PointField(name="y", offset=4, datatype=PointField.FLOAT32, count=1),
            PointField(name="z", offset=8, datatype=PointField.FLOAT32, count=1),
            PointField(name="intensity", offset=12, datatype=PointField.FLOAT32, count=1),
            PointField(name="doppler", offset=16, datatype=PointField.FLOAT32, count=1),
        ]
        msg.is_bigendian = False
        msg.point_step = POINT_STEP
        msg.row_step = POINT_STEP * n
        msg.is_dense = True

        data = bytearray()
        for p in points:
            x, y, z = self._to_ros_axes(p[P_X], p[P_Y], p[P_Z])
            data.extend(struct.pack("<fffff", x, y, z,
                                    float(p[P_SNR]), float(p[P_DOPP])))
        msg.data = bytes(data)
        return msg

    # ------------------------------------------------------------------
    def _publish_from_queue(self):
        while True:
            try:
                res, recv_stamp = self._queue.get_nowait()
            except queue.Empty:
                break

            points = res.get("points", [])
            stamp = self.get_clock().now().to_msg()
            self.publisher.publish(self._build_pc2(points, stamp))

            if self.udp is not None:
                udp_pts = []
                for p in points:
                    x, y, z = self._to_ros_axes(p[P_X], p[P_Y], p[P_Z])
                    udp_pts.append((x, y, z, float(p[P_DOPP]), float(p[P_SNR])))
                self.udp.send_frame(res["frame_num"], self.frame_id, udp_pts, recv_stamp)

    # ------------------------------------------------------------------
    def destroy_node(self):
        self._stop.set()
        self._thread.join(timeout=2.0)
        if self.udp is not None:
            self.udp.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = RadarNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
