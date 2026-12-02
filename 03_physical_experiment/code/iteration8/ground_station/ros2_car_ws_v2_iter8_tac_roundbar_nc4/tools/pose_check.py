#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pose_check.py — 六车位姿快照(标定/演示前确认"每台车都被 Motive 稳定跟踪")

用法: python3 tools/pose_check.py [时长秒, 默认 3]
打印每台车: 话题频率、世界坐标 (x_w=东, y_w=北)、板 yaw(度, 经 heading_offset 折算后的车头方位可选)。
世界坐标约定: x_w = natnet x, y_w = -natnet z, 板 yaw = atan2(2(qw*qy+qz*qx), 1-2(qx^2+qy^2))。
"""
import sys, math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 3.0
N = 6

rclpy.init()
node = Node("pose_check")
prof = QoSProfile(depth=4, reliability=ReliabilityPolicy.BEST_EFFORT,
                  history=HistoryPolicy.KEEP_LAST)
last = {i: None for i in range(1, N + 1)}
cnt = {i: 0 for i in range(1, N + 1)}


def make_cb(i):
    def cb(m):
        p, q = m.pose.position, m.pose.orientation
        yaw = math.degrees(math.atan2(2 * (q.w * q.y + q.z * q.x),
                                      1 - 2 * (q.x * q.x + q.y * q.y)))
        last[i] = (p.x, -p.z, yaw, p.z)
        cnt[i] += 1
    return cb


for i in range(1, N + 1):
    node.create_subscription(PoseStamped, "/syx_car_%d/pose_stamped" % i,
                             make_cb(i), prof)

t0 = time.monotonic()
while time.monotonic() - t0 < DUR:
    rclpy.spin_once(node, timeout_sec=0.05)

print("车  频率(Hz)  世界x(m)  世界y(m)   板yaw(°)   natnet_z(m)")
for i in range(1, N + 1):
    if last[i] is None:
        print("car%d   无数据 ⚠(未被 Motive 跟踪 / 未上电)" % i)
    else:
        x, y, yaw, z = last[i]
        print("car%d  %7.1f  %8.3f  %8.3f  %8.2f  %9.3f"
              % (i, cnt[i] / DUR, x, y, yaw, z))
rclpy.shutdown()
