#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""calib.py — 车体系运动学标定:记录位姿 + 三段开环脉冲(不依赖用户按键)

用法: python3 calib.py <car_id> <pose_topic> <logfile>
段:  A: vx=+20 cm/s 2.0 s   车头方向
     B: vy=+20 cm/s 1.5 s   横向通道
     C: w=+1.0      1.2 s   转向通道(单位未知,只测符号与速率)
每段结束立即发零;段间停 1.2 s。日志行:
     <mono秒> P x y z qx qy qz qw     位姿
     <mono秒> S <name> ... [BEGIN|end]
"""
import rclpy, sys, time
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Char
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

CAR = int(sys.argv[1])
PTOPIC = sys.argv[2]
LOG = sys.argv[3]

rclpy.init()
node = Node("calib")
prof = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE,
                  history=HistoryPolicy.KEEP_LAST)

logf = open(LOG, "w")
def log(line):
    logf.write("%.4f %s\n" % (time.monotonic(), line)); logf.flush()

def on_pose(m):
    p, q = m.pose.position, m.pose.orientation
    log("P %.4f %.4f %.4f %.5f %.5f %.5f %.5f" % (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
node.create_subscription(PoseStamped, PTOPIC, on_pose, prof)
pub = node.create_publisher(Twist, "/car%d_vsafe" % CAR, prof)
pub_key = node.create_publisher(Char, "/Car/key", prof)

for _ in range(3):
    c = Char(); c.data = 10          # ENTER 使能事件
    pub_key.publish(c)
    rclpy.spin_once(node, timeout_sec=0.05)

def cmd(vx, vy, w):
    t = Twist()
    t.linear.x = float(vx); t.linear.y = float(vy); t.angular.z = float(w)
    pub.publish(t)

def seg(tag, dur, vx=0.0, vy=0.0, w=0.0):
    log("S %s vx=%.0f vy=%.0f w=%.2f BEGIN" % (tag, vx, vy, w))
    t_end = time.monotonic() + dur
    t_next = time.monotonic()
    while True:
        now = time.monotonic()
        if now >= t_end:
            break
        cmd(vx, vy, w)
        rclpy.spin_once(node, timeout_sec=0.002)
        t_next += 0.05
        sl = t_next - time.monotonic()
        if sl > 0:
            time.sleep(sl)
    cmd(0.0, 0.0, 0.0)
    log("S %s end" % tag)

time.sleep(1.0)
log("S PREP end")
seg("A_fwd", 2.0, vx=20.0)
time.sleep(1.2)
seg("B_lat", 1.5, vy=20.0)
time.sleep(1.2)
seg("C_yaw", 1.2, w=1.0)
time.sleep(1.0)
log("S ALLDONE")
logf.close()
print("calib done ->", LOG)
rclpy.shutdown()
