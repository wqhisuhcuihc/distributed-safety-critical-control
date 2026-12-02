#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""axis_check.py — 闭环验收:用 car_agent 的同款公式命令小车朝"世界方向"走,量实际走向误差

用法:
  python3 tools/axis_check.py <car_id> <目标方位°> <correctpi3> <heading_offset_deg> \
                              [时长s, 默认1.5] [日志文件] [--ys ±1]

例:
  python3 tools/axis_check.py 6 0  1  -85.2 1.5 /tmp/ax_car6.log           # 正常车: 朝东
  python3 tools/axis_check.py 3 0 -1  -87.4 2.0 /tmp/ax_car3.log --ys -1   # 镜像车: 朝东

原理(car_agent.cpp 输出段逐行一致):
  ψ = yaw_sign·板yaw + heading_offset;  wu0 = correctpi3·u_x, wu1 = u_y
  vx_b = 100·( cosψ·wu0 + sinψ·wu1 )   vy_b = 100·( −sinψ·wu0 + cosψ·wu1 )
  u = 20 cm/s 的世界速度(方位 = 目标方位),即 |v_b| 需求 20 cm/s。
测得的实际走向 φ 与目标之差 ε 即该组参数的实际误差;修正量:
  * 正常车(correctpi3=1):  offset += ε
  * 镜像车(correctpi3=-1): offset −= ε     (与 yaw_sign 取值无关)
镜像车必须 correctpi3=−1 **且** yaw_sign=−1(原理见指南 §3.7);只用 −1 + 合成 offset
是"只在当前朝向下成立"的应急解。

稳健性:命令前先等 /carN_vsafe 与位姿话题真正匹配上 DDS(见 2026-09-12 car5 教训:
固定 1.5 s 静置不保证发现完成,车会在段中突然起步 → 测量作废)。
标定期间该车 agent 必须停(否则 /carN_vsafe 上两条发布者互相打架)。
"""
import sys, os, math, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from calib_analyze import fit_dir, norm180          # 复用同一套方向拟合

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped, Twist
from std_msgs.msg import Char
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy

# ---- 参数解析(--ys 可出现在任意位置)----
_argv = sys.argv[:]
YS = 1.0
if "--ys" in _argv:
    _i = _argv.index("--ys")
    YS = float(_argv[_i + 1])
    del _argv[_i:_i + 2]
if len(_argv) < 5:
    print(__doc__)
    sys.exit(1)
CAR = int(_argv[1])
TARGET = float(_argv[2])
CORR = float(_argv[3])
OFFSET = float(_argv[4])
DUR = float(_argv[5]) if len(_argv) > 5 else 1.5
LOG = _argv[6] if len(_argv) > 6 else "/tmp/axis_car%d.log" % CAR
SPEED = 20.0                                     # cm/s 世界速度
PTOPIC = "/syx_car_%d/pose_stamped" % CAR

POSE_QOS = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)
CTL_QOS = QoSProfile(depth=4, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)

rclpy.init()
node = Node("axis_car%d" % CAR)
logf = open(LOG, "w")
last = [None]
npose = [0]


def log(line):
    logf.write("%.4f %s\n" % (time.monotonic(), line))
    logf.flush()


def on_pose(m):
    p, q = m.pose.position, m.pose.orientation
    yaw = math.degrees(math.atan2(2 * (q.w * q.y + q.z * q.x),
                                  1 - 2 * (q.x * q.x + q.y * q.y)))
    last[0] = (p.x, -p.z, yaw)
    npose[0] += 1
    log("P %.4f %.4f %.4f %.5f %.5f %.5f %.5f"
        % (p.x, p.y, p.z, q.x, q.y, q.z, q.w))


pose_sub = node.create_subscription(PoseStamped, PTOPIC, on_pose, POSE_QOS)
pub = node.create_publisher(Twist, "/car%d_vsafe" % CAR, CTL_QOS)
pub_key = node.create_publisher(Char, "/Car/key", CTL_QOS)


def wait_match(timeout=10.0):
    """等到位姿发布者与 /carN_vsafe 订阅者都真正匹配(否则段中晚起步会毁掉测量)。"""
    def spin_until(cond, label):
        t0 = time.monotonic()
        while not cond() and time.monotonic() - t0 < timeout:
            c = Char(); c.data = 10      # 等待期间也发 ENTER,匹配上即刻生效
            pub_key.publish(c)
            rclpy.spin_once(node, timeout_sec=0.05)
        dt = time.monotonic() - t0
        ok = cond()
        print("  %s: %s (%.2f s)" % (label, "已匹配" if ok else "**超时未匹配**", dt))
        return ok

    ok_p = spin_until(lambda: pose_sub.get_publisher_count() >= 1, "位姿发布者")
    ok_v = spin_until(lambda: pub.get_subscription_count() >= 1, "车端 vsafe 订阅者")
    ok_k = spin_until(lambda: pub_key.get_subscription_count() >= 1, "车端 key 订阅者")
    return ok_p and ok_v and ok_k


ux = SPEED * math.cos(math.radians(TARGET))      # 世界速度 (cm/s)
uy = SPEED * math.sin(math.radians(TARGET))

cur = (0.0, 0.0, 0.0)


def hold(dur):
    t_end = time.monotonic() + dur
    t_tick = time.monotonic()
    t_enter = time.monotonic()
    while time.monotonic() < t_end:
        t = Twist()
        t.linear.x, t.linear.y, t.angular.z = cur
        pub.publish(t)
        if time.monotonic() >= t_enter:          # 定期重发 ENTER:
            c = Char(); c.data = 10              # 桥若处于"禁用"态会忽略 vsafe(车不动),
            pub_key.publish(c)                   # 全程重发可自愈(见指南 §7 第 12 条)
            t_enter = time.monotonic() + 0.5
        while time.monotonic() < t_tick + 0.048:
            rclpy.spin_once(node, timeout_sec=0.001)
        t_tick += 0.05
        if t_tick < time.monotonic():
            t_tick = time.monotonic()


def body_cmd():
    """按 agent 公式算出当前应发的车体系指令。"""
    if last[0] is None:
        return (0.0, 0.0, 0.0)
    ya = math.radians(YS * last[0][2] + OFFSET)  # ψ = yaw_sign·板yaw + offset
    c, s = math.cos(ya), math.sin(ya)
    wu0, wu1 = CORR * ux, uy
    return (c * wu0 + s * wu1, -s * wu0 + c * wu1, 0.0)


print("car%d 目标方位 %.1f°  correctpi3=%+.0f  yaw_sign=%+.0f  offset=%+.1f"
      % (CAR, TARGET, CORR, YS, OFFSET))
matched = wait_match()
hold(1.5)                                        # 静置:等位姿流稳定
if npose[0] < 20:
    print("⚠ 位姿样本很少(%d),检查 natnet 与该车是否被跟踪" % npose[0])
    rclpy.shutdown()
    sys.exit(2)
tag = "W_tgt%+.0f_corr%+.0f_off%+.1f_ys%+.0f" % (TARGET, CORR, OFFSET, YS)
t0 = time.monotonic()
log("S %s vx=%.0f vy=%.0f w=0.0 BEGIN" % (tag, ux, uy))
t_end = t0 + DUR
while time.monotonic() < t_end:                  # 每拍按最新板 yaw 重算(与 agent 相同)
    cur = body_cmd()
    t = Twist()
    t.linear.x, t.linear.y, t.angular.z = cur
    pub.publish(t)
    t_tick = time.monotonic() + 0.05
    while time.monotonic() < t_tick:
        rclpy.spin_once(node, timeout_sec=0.001)
log("S %s end" % tag)
cur = (0.0, 0.0, 0.0)
hold(0.8)
log("S ALLDONE")
logf.close()

# ---- 就地分析 ----
samples = []
for line in open(LOG):
    p = line.split()
    if len(p) > 8 and p[1] == "P":
        qx, qy, qz, qw = map(float, p[5:9])
        yaw = math.degrees(math.atan2(2 * (qw * qy + qz * qx),
                                      1 - 2 * (qx * qx + qy * qy)))
        samples.append((float(p[0]), float(p[2]), -float(p[4]), yaw))
t_b = [float(l.split()[0]) for l in open(LOG) if " BEGIN" in l]
t_e = [float(l.split()[0]) for l in open(LOG) if l.split()[-1] == "end"]
if not (t_b and t_e):
    print("⚠ 日志缺 BEGIN/end 标记")
    rclpy.shutdown()
    sys.exit(1)
seg = [q for q in samples if t_b[-1] <= q[0] <= t_e[-1]]
if len(seg) < 8:
    print("⚠ 段内样本太少(%d),无法评估" % len(seg))
    rclpy.shutdown()
    sys.exit(1)

# 起步延迟:从段首到"累计位移 > 1 cm"的时间(DDS 发现慢/桥未使能会在段中才起步)
t_start, moved = None, 0.0
for q in seg:
    moved = max(moved, math.hypot(q[1] - seg[0][1], q[2] - seg[0][2]))
    if moved > 0.01:
        t_start = q[0] - t_b[-1]
        break
win = [q for q in seg if q[0] >= max(t_b[-1] + 0.40, (t_b[-1] + (t_start or 0.0)) + 0.15)
       and q[0] <= t_e[-1] - 0.08]
print("段时长 %.2f s, 段内样本 %d, 起步延迟 %s s"
      % (DUR, len(seg), ("%.2f" % t_start) if t_start is not None else "未起步"))
if len(win) < 9:
    phi0, len0, _ = fit_dir(seg) if len(seg) >= 4 else (0.0, 0.0, 0.0)
    print("❌ 有效窗口太短(%d 样本, 总位移 %.1f cm): 车起步过晚或没动。"
          "本次结果作废 —— 重跑;若反复出现,查车端 chassis_bridge/电池/电机电源。"
          % (len(win), len0 * 100))
    print("日志: %s (%d 样本)" % (LOG, npose[0]))
    rclpy.shutdown()
    sys.exit(2)
phi, length, rms = fit_dir(win)
eps = norm180(phi - TARGET)
if length < 0.02:            # 发了非零指令却几乎没位移 = 车根本没动
    print("❌ 车没动(位移 %.1f cm)!本次结果作废。请检查: 电机电源/电池、"
          "车端 chassis_bridge 是否在跑、/dev/ttyUSB0、桥是否被 BACKSPACE 禁用"
          % (length * 100))
    print("日志: %s (%d 样本)" % (LOG, npose[0]))
    rclpy.shutdown()
    sys.exit(2)
if t_start is not None and t_start > 0.6:
    print("⚠ 起步延迟 %.2f s 偏大(DDS 发现慢)——已把分析窗口后移到起步之后" % t_start)
print("目标方位 %.1f°  实测走向 %.2f°  误差 ε = %+.2f°  (走向 %.1f cm, 直线度 %.2f cm)"
      % (TARGET, phi, eps, length * 100, rms))
fix = eps if CORR > 0 else -eps
new_off = norm180(OFFSET + fix)
print("→ 建议参数: correctpi3=%+.0f  yaw_sign=%+.0f  heading_offset_deg=%+.1f"
      "   (由 %+.1f %s ε)"
      % (CORR, YS, new_off, OFFSET, "+=" if CORR > 0 else "−="))
print("   验收: |ε| ≤ 3° 视为合格(指南: <5° 不影响到达)")
if not matched:
    print("⚠ 本次 DDS 未全部匹配,建议重跑确认")
print("日志: %s (%d 样本)" % (LOG, npose[0]))
rclpy.shutdown()
