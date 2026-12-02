#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pulse.py — 单车开环脉冲(标定/验证用;可一次跑多段,减少 DDS 节点反复创建)

用法:
  # 单段:
  python3 tools/pulse.py <car_id> <vx> <vy> <w> <dur秒> [日志文件]
  # 多段(推荐,一辆车一个进程):
  python3 tools/pulse.py <car_id> <日志文件> <段名:vx,vy,w,dur>...
例:
  python3 tools/pulse.py 3 20 0 0 0.8 /tmp/p.log                  # 向前 0.8 s
  python3 tools/pulse.py 3 /tmp/cal3.log A:20,0,0,2.0 A-:-20,0,0,2.0 B:0,20,0,1.5 C:0,0,1,1.2

说明:
  * 直接以 <car_id> 发 /carN_vsafe(绕开 agent) —— **标定期间该车 agent 必须已停**,否则两条
    发布者抢同一话题,底盘收到的是混合指令。
  * 车端只需 chassis_bridge 在跑(它订阅 /carN_vsafe 并写串口)。
  * 位姿用 BEST_EFFORT 订阅: 与 natnet 的高频流匹配(RELIABLE 订阅会被重传/队列拖住,
    实测出现过整段收不到、事后成串补发的现象),car_agent 用的也是 BEST_EFFORT。
  * 日志格式与 tools/calib.py 相同,直接喂 tools/calib_analyze.py。
  * 物理单位:linear.x/y 为 cm/s(100·u),angular.z 为底盘通道原始值(见指南 §3.2)。
"""
import sys, math, time
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Char
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

CAR = int(sys.argv[1])

# ---- 解析段落参数 ----
SEGS = []          # (tag, vx, vy, w, dur)
try:
    _ = float(sys.argv[2])                      # 老式单段
    VX, VY, W, DUR = (float(sys.argv[2]), float(sys.argv[3]),
                      float(sys.argv[4]), float(sys.argv[5]))
    LOG = sys.argv[6] if len(sys.argv) > 6 else "/tmp/pulse_car%d.log" % CAR
    SEGS = [("P_vx%.0f_vy%.0f_w%.1f" % (VX, VY, W), VX, VY, W, DUR)]
except (IndexError, ValueError):
    LOG = sys.argv[2]                           # 多段模式
    for spec in sys.argv[3:]:
        tag, vals = spec.split(":")
        vx, vy, w, dur = [float(v) for v in vals.split(",")]
        SEGS.append((tag, vx, vy, w, dur))
if not SEGS:
    print(__doc__)
    sys.exit(1)

PTOPIC = "/syx_car_%d/pose_stamped" % CAR
POSE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)
CTL_QOS = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)

rclpy.init()
node = Node("pulse_car%d" % CAR)
logf = open(LOG, "w")
npose = [0]


def log(line):
    logf.write("%.4f %s\n" % (time.monotonic(), line))
    logf.flush()


def on_pose(m):
    p, q = m.pose.position, m.pose.orientation
    npose[0] += 1
    log("P %.4f %.4f %.4f %.5f %.5f %.5f %.5f"
        % (p.x, p.y, p.z, q.x, q.y, q.z, q.w))


pose_sub = node.create_subscription(PoseStamped, PTOPIC, on_pose, POSE_QOS)
pub = node.create_publisher(Twist, "/car%d_vsafe" % CAR, CTL_QOS)
pub_key = node.create_publisher(Char, "/Car/key", CTL_QOS)


def wait_match(timeout=10.0):
    """等 DDS 真正匹配再发令:固定静置 1.5 s 不保证发现完成,否则车会在段中才起步
    (2026-09-12 car5:静置 1.58 s 后才动,整段测量作废)。等待期间反复发 ENTER。"""
    def spin_until(cond, label):
        t0 = time.monotonic()
        while not cond() and time.monotonic() - t0 < timeout:
            c = Char(); c.data = 10
            pub_key.publish(c)
            rclpy.spin_once(node, timeout_sec=0.05)
        dt = time.monotonic() - t0
        ok = cond()
        print("  %s: %s (%.2f s)" % (label, "已匹配" if ok else "**超时未匹配**", dt))
        return ok

    return (spin_until(lambda: pose_sub.get_publisher_count() >= 1, "位姿发布者") and
            spin_until(lambda: pub.get_subscription_count() >= 1, "车端 vsafe 订阅者") and
            spin_until(lambda: pub_key.get_subscription_count() >= 1, "车端 key 订阅者"))


matched = wait_match()

cur = (0.0, 0.0, 0.0)


def hold(dur):
    """按 20 Hz 持续发当前指令(dur 秒);每个 50 ms 节拍内把位姿回调尽量排空(≈240 Hz 全记录)。"""
    t_end = time.monotonic() + dur
    t_tick = time.monotonic()
    t_enter = time.monotonic()
    while time.monotonic() < t_end:
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = cur
        pub.publish(t)                       # 20 Hz 持续发(桥/watchdog 靠它保持)
        if time.monotonic() >= t_enter:      # 定期重发 ENTER: 桥若处于"禁用"态会忽略 vsafe
            c = Char(); c.data = 10          # (车不动);全程重发可自愈,见指南 §7 第 12 条
            pub_key.publish(c)
            t_enter = time.monotonic() + 0.5
        while time.monotonic() < t_tick + 0.048:
            rclpy.spin_once(node, timeout_sec=0.001)
        t_tick += 0.05
        if t_tick < time.monotonic():        # 落后则重新对齐节拍
            t_tick = time.monotonic()


hold(1.5)                                # 起始静置:等发现/位姿流稳定
if npose[0] < 20:
    print("⚠ 位姿样本很少(%d),检查 natnet 与该车是否被跟踪" % npose[0])
print("开始 %d 段: %s" % (len(SEGS), ", ".join(s[0] for s in SEGS)))
for tag, vx, vy, w, dur in SEGS:
    log("S %s vx=%.0f vy=%.0f w=%.1f BEGIN" % (tag, vx, vy, w))
    cur = (vx, vy, w)
    hold(dur)
    cur = (0.0, 0.0, 0.0)
    log("S %s end" % tag)
    hold(0.8)                            # 段间停稳
log("S ALLDONE")
logf.close()
print("pulse done -> %s (car%d, %d 位姿样本)" % (LOG, CAR, npose[0]))
rclpy.shutdown()
