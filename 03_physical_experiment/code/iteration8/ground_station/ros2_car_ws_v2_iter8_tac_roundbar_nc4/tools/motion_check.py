#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
motion_check.py — 准备阶段「动作自检」:确认每台车真的会执行指令(六车/四车通用)

为什么需要它(2026-09-15 现场定位的根因)
--------------------------------------------------------------------------
车端有两个**互相独立**的使能闸门,第二个完全不出声:

  1) car_agent 的 kb_rev_flag_     — ↑/ENTER 开、BACKSPACE 关;使能/参数都会打日志 ⇒ 看得见
  2) chassis_bridge 的 kb_rev_flag_ — **只被 ENTER(10) 开**,BACKSPACE(127) 关,初值 true;
                                    一行日志都不打(chassis_bridge.cpp:164-171)

闸门 2 关着时,现场看到的现象是:agent 一切正常 —— 照常收参数、照常跑对偶迭代、
carN.txt 照常一行行写、照常按轮次发 /carN_vsafe(地面站录到的 vsafe 就是满速非零值),
**只有底盘收不到东西,车一动不动**;等用户反应过来补按一次 ENTER(十几秒~两分钟后),
它又"自己好了"。⇒ 这就是"每次实验开始都有一两台车不动、等一会才连上"的真身。

所以本脚本不看日志的"结论",只认**物理动作**:让每台车朝场地中心挪一小段
(默认 10 cm;闭环 Kp=0.4 ⇒ 起始速度 ≈4 cm/s,很慢),看 OptiTrack 实测位姿是否真的动了。

流程
----
  1) 阻塞式位姿检查:每台车都要有位姿流(缺一台 = 采样屏障 ⇒ **全队一辆都不会动**)。
  2) 起一个**临时 goal_host**(与正式演示同一个二进制 ⇒ 实验参数逐位相同),
     只覆盖 goal_groups = "各车当前位置 + move 米(朝场地中心)";四组写成同一份,
     这样即使有残留键盘误按方向键,目标也不会变。
     ⇒ 起完先 echo 一次 /Target_pose 核对目标已生效(**核对不过就绝不发使能**)。
  2b) ★ 本工作区(ros2_car_ws_v2_iter4_tac_fixed = 固定周期节拍版)**还要再起一个临时
     tick_host**: 车端 agent 在这里是「收到一次 /Sync_tick 算一个周期」, 没有节拍 ⇒ 一个周期
     都不开 ⇒ 不发 /carN_vsafe ⇒ **六台车一辆都不会动**(桥的 0.4 s watchdog 停车)。
     正式演示里这个节点由 distributed_demo.launch.py 起;自检时演示没在跑,所以必须自己起。
     ⚠ 多一个节拍源对别套程序**没有副作用**: 原版/步长版的 agent 根本不订阅 /Sync_tick
       (它们订阅的是 /uk_message* 那些), 所以本脚本对三套程序都安全。
  3) 发 ENTER(10) 使能(连发 3 次 —— 单发按键确实会漏送到某一台)。
  4) 最多等 timeout 秒,逐台看位移;中途还有车没动就再补发 ENTER(可补的都能补回来)。
     ⚠ 节拍版下"某台车不动"的排查多一层: agent 日志里没有「第一拍」行 = 它没收到节拍。
  5) 发 BACKSPACE(127) 全停、杀临时 goal_host/tick_host、打印逐台结论与建议。

退出码: 0=全都动了(可以开始实验) / 2=位姿缺失(先修 Motive) / 3=有车不动(现场排查)

用法(一般由 exp.sh 调用,也可手动跑):
  python3 tools/motion_check.py                       # 六车
  python3 tools/motion_check.py --n 4                 # 四车
  python3 tools/motion_check.py --pose-only           # 只做只读位姿检查(不动车、不发键)
"""
import argparse
import math
import os
import signal
import subprocess
import sys
import time


def _reexec_with_system_python():
    """用户的 .venv 会抢在 PATH 前面 ⇒ `python3` 变成 .venv/bin/python3, 里面没有 PyYAML
    (而 rclpy 需要它) ⇒ 直接跑会 ModuleNotFoundError: No module named 'yaml'。
    这里检测到就自动换回 /usr/bin/python3 重跑自己(环境变量原样带过去)。"""
    try:
        import yaml  # noqa: F401
        return
    except ImportError:
        pass
    sys_py = "/usr/bin/python3"
    try:
        if os.path.realpath(sys_py) == os.path.realpath(sys.executable):
            return                     # 换不了(就是它), 让后面的 import rclpy 自己报错
    except OSError:
        return
    env = dict(os.environ)
    env.pop("VIRTUAL_ENV", None)
    env["PATH"] = "/usr/bin:" + env.get("PATH", "")
    os.execve(sys_py, [sys_py] + sys.argv, env)


_reexec_with_system_python()

import rclpy
from geometry_msgs.msg import PoseArray, PoseStamped
from rclpy.node import Node
from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Char, Int64

POSE_TOPIC = "/syx_car_%d/pose_stamped"
KEY_TOPIC = "/Car/key"
TARGET_TOPIC = "/Target_pose"
GOAL_LOG = "/tmp/motion_check_goal_host.log"
TICK_LOG = "/tmp/motion_check_tick_host.log"   # 临时节拍源(本工作区=节拍版, 见文件头 2b)
TICK_TOPIC = "/Sync_tick"
WS_ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))   # tools/ 的上一级

K_ENTER = 10
K_BACKSPACE = 127


def rel_qos(depth=4):
    return QoSProfile(depth=depth, reliability=ReliabilityPolicy.BEST_EFFORT,
                      history=HistoryPolicy.KEEP_LAST)


class MotionCheck(Node):
    def __init__(self, n_cars):
        super().__init__("motion_check")
        self.n = n_cars
        self.pose = {}       # i -> (x_w, y_w, yaw_deg, natnet_z)
        self.cnt = {i: 0 for i in range(1, n_cars + 1)}
        self.target = None   # 最近一条 /Target_pose
        self.tick = None     # 最近一条 /Sync_tick(节拍版: 用来确认节拍源真的在发)
        self.tick_count = 0  # 收到的节拍条数
        self.tick_valid = None   # 最近一条节拍里"位姿有效"的车数(快照版才有意义)
        self.tick_cyc = -1       # 最近一条节拍的周期号

        for i in range(1, n_cars + 1):
            self.create_subscription(PoseStamped, POSE_TOPIC % i,
                                     self._mk_pose_cb(i), rel_qos())
        # ★ /Target_pose 是 PoseArray(不是 PoseStamped!)—— 类型写错时 DDS 端点根本不匹配,
        #   一条都收不到而且**不报任何错**, 会伪装成"goal_host 没起来"。
        self.create_subscription(PoseArray, TARGET_TOPIC,
                                 self._on_target, rel_qos())
        # 节拍源观测(本工作区=节拍版): 只用来确认"临时 tick_host 真的在发"
        #   ⚠ 本工作区的节拍载荷是**位置快照**(geometry_msgs/PoseArray), 不是 Int64 序号 ——
        #     类型写错同样是「端点不匹配、一条都收不到且不报错」,
        #     会伪装成「节拍源没起来」。
        self.create_subscription(PoseArray, TICK_TOPIC, self._on_tick, rel_qos())
        # 与 keyboard.cpp 完全一致: KeepLast(1) + RELIABLE + VOLATILE
        self.key_pub = self.create_publisher(
            Char, KEY_TOPIC,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                       history=HistoryPolicy.KEEP_LAST))
        self._pose_sec = 1.0

    # ---- 回调 ----
    def _mk_pose_cb(self, i):
        def cb(m):
            p, q = m.pose.position, m.pose.orientation
            yaw = math.degrees(math.atan2(2 * (q.w * q.y + q.z * q.x),
                                          1 - 2 * (q.x * q.x + q.y * q.y)))
            # 世界 x = natnet x, 世界 y = -natnet z(同 natnetToWorld);
            # ★ 本场地 Motive 是 **Y 朝上** ⇒ 高度 = natnet y(实测地面车 0.06~0.11 m),
            #   natnet z 是水平轴(六台车实测 ±1.6 m) —— 别拿 z 当高度。
            self.pose[i] = (p.x, -p.z, yaw, p.y)
            self.cnt[i] += 1
        return cb

    def _on_tick(self, msg):
        # ★ 本工作区的节拍载荷是 **PoseArray(位置快照)**, 不是 Int64 —— **没有 .data**:
        #   poses[0] = 周期号/车数/Δt/布局版本; poses[1..N] = 六车**同一拍**的世界系位置
        #   (orientation.w: 1.0 = 本拍有效, 0.0 = 该车这一拍没位姿)。
        #   这里只把"收到节拍"当作节拍源在发的证据, 不看内容; 顺手数一下本拍有几台车位置有效
        #   —— 某台车位置无效 ⇒ 它拒不开周期(车不动但**不报错**), 是排查「某台车不动」的
        #   第一手线索, 所以打印出来。
        self.tick = msg
        self.tick_count += 1
        try:
            self.tick_valid = sum(1 for p in msg.poses[1:] if p.orientation.w > 0.5)
            self.tick_cyc = int(msg.poses[0].position.x) if msg.poses else -1
        except Exception:
            self.tick_valid = -1

    def _on_target(self, msg):
        self.target = msg

    # ---- 工具 ----
    def spin_for(self, dur):
        t_end = time.monotonic() + dur
        while time.monotonic() < t_end:
            rclpy.spin_once(self, timeout_sec=0.05)

    def send_key(self, code, times=3, gap=0.25):
        m = Char()
        m.data = code
        for _ in range(times):
            self.key_pub.publish(m)
            self.spin_for(gap)


def pose_table(node):
    print("车    频率(Hz)   世界x(m)   世界y(m)   板yaw(°)   高度(m)")
    bad = []
    for i in range(1, node.n + 1):
        if node.pose.get(i) is None:
            print("car%d      ——         ——         ——        ——        ——   ✗ 无数据" % i)
            bad.append(i)
            continue
        x, y, yaw, h = node.pose[i]
        hz = node.cnt[i] / max(node._pose_sec, 1e-6)
        print("car%d  %8.1f  %8.3f  %8.3f  %8.2f  %8.3f" % (i, hz, x, y, yaw, h))
        if hz < 4.0:
            bad.append(i)
    return bad


def check_poses(node, sec):
    """阻塞式位姿检查。返回 (坏车号列表, 高度离群车号列表)。"""
    node._pose_sec = sec
    node.spin_for(sec)
    bad = pose_table(node)
    # 高度离群(疑似被端起来/放到桌面): 本场地 Motive Y 朝上 ⇒ 高度 = natnet y。
    # 地面上的车实测 0.06~0.11 m(彼此能差 5 cm), 所以阈值取"比中位数高 15 cm 以上"。
    hs = sorted(v[3] for v in node.pose.values())
    med = hs[len(hs) // 2] if hs else 0.0
    high = [i for i in range(1, node.n + 1)
            if node.pose.get(i) is not None and node.pose[i][3] - med > 0.15]
    return bad, high


def restart_bridges(cars):
    """自动修复: 重启这几台的串口桥(闸门复位成开、串口重新打开)。返回是否全部成功。"""
    print("  ⇒ 自动修复: 重启 %s 的串口桥(闸门复位 + 重新打开串口)…"
          % " ".join("car%d" % i for i in cars))
    try:
        r = subprocess.run(["bash", "tools/car_side_ctl.sh", "restart-bridges"] +
                           [str(i) for i in cars],
                           cwd=WS_ROOT, capture_output=True, text=True, timeout=120)
    except Exception as e:
        print("    ✗ 重启失败: %s" % e)
        return False
    for ln in (r.stdout or "").strip().splitlines():
        print("    | " + ln)
    return r.returncode == 0


def read_latched_params(car_id):
    """读 carN 的 agent 日志里锁存下来的那份实验参数(只是打印出来给人核对)。"""
    cmd = ("grep -h '收到实验参数' ~/logfile/agent%d.log 2>/dev/null | tail -1" % car_id)
    try:
        out = subprocess.run(
            ["sshpass", "-p", "6", "ssh", "-o", "StrictHostKeyChecking=no",
             "-o", "ConnectTimeout=5", "car%d@192.168.1.%d" % (car_id, 70 + car_id), cmd],
            capture_output=True, text=True, timeout=12).stdout.strip()
        return out.split("]:")[-1].strip() if out else ""
    except Exception:
        return ""


def main():
    ap = argparse.ArgumentParser(description="六车/四车动作自检")
    ap.add_argument("--n", type=int, default=6, help="参与车数(4 或 6)")
    ap.add_argument("--move", type=float, default=0.10, help="自检目标位移(米)")
    ap.add_argument("--need", type=float, default=0.05, help="判定'真的动了'的位移阈值(米)")
    ap.add_argument("--timeout", type=float, default=30.0,
                    help="动作自检最长等待(秒; 含中途自动重启桥的 ~10 s)")
    ap.add_argument("--pose-sec", type=float, default=2.5, help="位姿检查采样时长(秒)")
    ap.add_argument("--pose-only", action="store_true",
                    help="只做只读位姿检查(不起 goal_host / 不发键 / 车不动)")
    ap.add_argument("--tick-period", type=float, default=0.1,
                    help="临时节拍源的 Δt(秒, 默认 0.1)。本工作区是节拍版 ⇒ 自检必须一起起 "
                         "tick_host, 否则车端一个周期都不开、六台车一辆都不会动(见文件头 2b)。"
                         "只想验证别的东西、确认已有节拍源在跑时, 用 --no-tick 关掉它。")
    ap.add_argument("--no-tick", action="store_true",
                    help="不起临时节拍源(演示/别的 tick_host 已经在跑时才用)")
    args = ap.parse_args()

    rclpy.init()
    node = MotionCheck(args.n)
    gh = None
    tick = None
    enabled = False      # 只有真的发过使能, 收尾才允许发 BACKSPACE(否则会误关桥的闸门)
    try:
        # ---------- 1. 位姿阻塞检查 ----------
        print("── 1/3 位姿阻塞检查(%.1f s,阻塞式:任何一台没数据就不往下走)──" % args.pose_sec)
        bad, high = check_poses(node, args.pose_sec)
        if bad:
            print()
            print("✗ 这些车没有位姿流: %s" % " ".join("car%d" % i for i in bad))
            print("  ⇒ 采样屏障是全队共享的: 只要有一台收不到位姿,**六台一辆都不会动**,")
            print("    而且日志里不会报错。先去 Motive 里看它是否被稳定跟踪(刚体名 syx car N),")
            print("    或那台车是不是没上电 / 掉线,修好后重跑 exp.sh。")
            return 2
        if high:
            print()
            print("✗ 这些车的高度比其它车高 >15 cm(疑似被端起来/放在桌面): %s"
                  % " ".join("car%d" % i for i in high))
            print("  ⇒ 自检会让车真的挪 10 cm,所以先把它按平时实验那样放到地面,再重跑 exp.sh。")
            return 2
        print("  ✓ 六台都有位姿流" if args.n == 6 else "  ✓ 四台都有位姿流")
        if args.pose_only:
            return 0

        # ---------- 2. 临时 goal_host:目标 = 各车当前位姿 + move 米(朝场地中心) ----------
        starts = {i: (node.pose[i][0], node.pose[i][1]) for i in range(1, args.n + 1)}
        targets = {}
        for i in range(1, args.n + 1):
            x, y = starts[i]
            d = math.hypot(x, y)
            ux, uy = (-x / d, -y / d) if d > 0.5 else (1.0, 0.0)   # 朝场地中心(已在中心则朝 +x)
            targets[i] = (x + args.move * ux, y + args.move * uy)

        flat = []
        for _ in range(4):                     # 四组写成同一份: 残留键盘误按方向键也不会改目标
            for i in range(1, args.n + 1):
                flat += ["%.4f" % targets[i][0], "%.4f" % targets[i][1]]

        print()
        print("── 2/3 起临时 goal_host(只覆盖 goal_groups,其余参数用本工作区 goal_host 自己的默认值)──")
        print("  目标 = 各车当前位置朝场地中心 %.0f cm(很慢: 起始约 4 cm/s)" % (args.move * 100))
        cmd = ["ros2", "run", "ground_station", "goal_host", "--ros-args",
               "-p", "n_cars:=%d" % args.n,
               "-p", "goal_groups:=[%s]" % ",".join(flat)]
        # start_new_session: 让 goal_host 自成进程组 —— 收尾按**进程组**杀。否则只杀掉
        # `ros2 run` 那层 python 包装, 真正的二进制会变成孤儿继续广播目标。
        gh = subprocess.Popen(cmd, stdout=open(GOAL_LOG, "w"),
                              stderr=subprocess.STDOUT, start_new_session=True)

        # ---- 2b. 临时节拍源(见文件头 2b): 本工作区=节拍版, 没有 /Sync_tick 车一辆都不会动 ----
        if not args.no_tick:
            if args.tick_period <= 0.0 or args.tick_period > 0.25:
                print("  ✗ --tick-period=%.3f 不合理(必须 >0 且 ≤0.25, 底盘桥 watchdog 0.4 s)"
                      % args.tick_period)
                return 3
            print("  同时起临时节拍源 tick_host(Δt=%.3f s → %s): 节拍版车端「收到一次节拍算一个"
                  "周期」," % (args.tick_period, TICK_TOPIC))
            print("  没有节拍 ⇒ 一个周期都不开 ⇒ 六台车一辆都不会动(不是 agent 坏了)。")
            tick = subprocess.Popen(
                ["ros2", "run", "ground_station", "tick_host", "--ros-args",
                 "-p", "period:=%.4f" % args.tick_period, "-p", "burst:=1"],
                stdout=open(TICK_LOG, "w"), stderr=subprocess.STDOUT, start_new_session=True)
            # 等它真的开始发(有界等待): 收到 ≥1 条 /Sync_tick 才算数
            t_tick = time.monotonic() + 10.0
            n_tick = 0
            while time.monotonic() < t_tick:
                node.spin_for(0.2)
                if node.tick_count != n_tick:
                    n_tick = node.tick_count
                    break
            if n_tick:
                extra = ""
                if node.tick_valid is not None and node.tick_valid >= 0:
                    extra = ("  [周期号 %d, 本拍位姿有效 %d/%d 台"
                             % (node.tick_cyc, node.tick_valid, node.n))
                    if node.tick_valid < node.n:
                        extra += " ⚠ 位姿无效的车拒不开周期(车不动但不报错)"
                    extra += "]"
                print("  ✓ 节拍已在发(已收到 %d 条 %s)%s" % (n_tick, TICK_TOPIC, extra))
            else:
                print("  ⚠ 10 s 内没收到 %s —— 节拍源可能没起来(看 %s);" % (TICK_TOPIC, TICK_LOG))
                print("    继续往下走, 但后面「车不动」很可能是这个原因, 不是车的问题。")

        # ★ 安全前提: 必须确认广播出来的目标就是本次自检目标 —— 否则目标表没被覆盖
        #   (参数解析失败会退回默认表 = 车会朝**真实目标**跑 3~4 m!),那就绝不发使能。
        #   ⚠ 不能盲等固定 2 s:`ros2 run` 包装 + 节点初始化 + DDS 发现合计会超过 2 s,
        #     等太短会把"还没开始发"误判成"目标没生效"。改成**有界等待**:
        #       · 还没收到 → 继续等(最多 WAIT_TARGET 秒);
        #       · 收到但和目标不符 → 立刻中止(参数没生效 / 有别的 goal_host 在跑)。
        WAIT_TARGET = 15.0
        t_wait = time.monotonic() + WAIT_TARGET
        ok = False
        while time.monotonic() < t_wait:
            node.spin_for(0.2)
            t = node.target
            if t is None or len(t.poses) != args.n:
                continue
            ok = (abs(t.poses[0].position.x - targets[1][0]) < 1e-3 and
                  abs(t.poses[0].position.y - targets[1][1]) < 1e-3)
            break
        if not ok:
            got = ("等了 %.0f s 一条 /Target_pose 都没收到" % WAIT_TARGET
                   if node.target is None else
                   "收到的目标是 car1=(%.3f, %.3f)"
                   % (node.target.poses[0].position.x, node.target.poses[0].position.y))
            print("  ✗ 临时 goal_host 的目标没生效(%s),已中止 —— 不发使能、车不动。" % got)
            print("    这一条绝不能省: 目标表没被覆盖时, 车会朝**真实目标**跑 3~4 m。")
            npub = node.count_publishers(TARGET_TOPIC)
            if npub > 1:
                print("    ⚠ /Target_pose 上有 %d 个发布者 —— 有别的 goal_host 还在跑"
                      "(上次演示遗留?), 先停掉它再重跑。" % npub)
            print("    日志: %s" % GOAL_LOG)
            return 3
        print("  ✓ 目标已生效(car1 目标 = %.3f, %.3f;/Target_pose 发布者 %d 个)"
              % (targets[1][0], targets[1][1], node.count_publishers(TARGET_TOPIC)))

        # ---------- 3. 使能 + 看物理位移 ----------
        print()
        print("── 3/3 动作自检(判定: 位移 ≥ %.0f cm;最多等 %.0f s)──"
              % (args.need * 100, args.timeout))
        t_end = time.monotonic() + 10.0
        while time.monotonic() < t_end and node.key_pub.get_subscription_count() < 2:
            rclpy.spin_once(node, timeout_sec=0.1)
        print("  /Car/key 已匹配订阅者 %d 个(六车正常 = 6 agent + 6 桥 + 本脚本的 goal_host = 13)"
              % node.key_pub.get_subscription_count())
        node.send_key(K_ENTER, 3, 0.25)        # 连发 3 次: 单发真的会漏
        enabled = True

        moved = {i: 0.0 for i in range(1, args.n + 1)}
        t0 = time.monotonic()
        next_report = t0 + 2.0
        next_retry = t0 + 5.0
        repaired = False                      # 是否已经给卡住的车重启过桥
        while True:
            node.spin_for(0.2)
            for i in range(1, args.n + 1):
                if node.pose.get(i) is not None:
                    x, y = node.pose[i][0], node.pose[i][1]
                    d = math.hypot(x - starts[i][0], y - starts[i][1])
                    moved[i] = max(moved[i], d)
            el = time.monotonic() - t0
            if all(moved[i] >= args.need for i in range(1, args.n + 1)):
                break
            if el > args.timeout:
                break
            # ★ 持续重试(每 3 s 一次), 不是只补 1~2 次: 实测"单个按键会整条漏送到某一台",
            #   而且可能连着好几次都漏(2026-09-15 实测: 5 次 ENTER 有两台的桥一次都没收到,
            #   同一时刻六台 agent 却都在 8 ms 内使能了)。补发是唯一能把它们捞回来的手段。
            if time.monotonic() >= next_retry:
                next_retry = time.monotonic() + 3.0
                stuck = [i for i in range(1, args.n + 1) if moved[i] < args.need]
                if el > 8.0 and not repaired:
                    # ★ 自动修复: 光补发按键救不回来的时候, 重启这几台的桥。
                    #   桥是"静默 + 粘滞 + 只能靠重启复位"的那一层: 重启既把闸门复位成开,
                    #   也重新打开串口 ⇒ 把它自己那一路卡住的原因(闸门/串口)一起清掉。
                    repaired = True
                    print("  t=%4.1fs 这些车一直不动: %s ⇒ 补发按键无效, 改为重启它们的串口桥"
                          % (el, " ".join("car%d" % i for i in stuck)))
                    restart_bridges(stuck)
                    node.send_key(K_ENTER, 3, 0.3)   # 桥换了新进程, 再补一次使能
                else:
                    print("  t=%4.1fs 还有没动的: %s ⇒ 再补发一次 ENTER(键会整条漏送到某一台)"
                          % (el, " ".join("car%d" % i for i in stuck)))
                    node.send_key(K_ENTER, 2, 0.25)
            if time.monotonic() >= next_report:
                next_report += 2.0
                print("  t=%4.1fs 位移(cm): %s" % (
                    el, "  ".join("c%d %4.1f" % (i, moved[i] * 100)
                                  for i in range(1, args.n + 1))))

        node.send_key(K_BACKSPACE, 3, 0.15)    # 全停(桥的闸门也会被这一下关掉 ⇒ exp.sh 会再复位)
        el = time.monotonic() - t0

        # ---------- 汇总 ----------
        print()
        print("──────── 动作自检结果(%.1f s)────────" % el)
        print("车    起点(世界x, y)         位移(cm)   判定")
        fail = []
        for i in range(1, args.n + 1):
            good = moved[i] >= args.need
            if not good:
                fail.append(i)
            print("car%d  (%8.3f, %8.3f)   %8.1f   %s"
                  % (i, starts[i][0], starts[i][1], moved[i] * 100, "✓ 动了" if good else "✗ 没动"))
        latched = read_latched_params(1)
        if latched:
            print()
            print("车端锁存的实验参数(car1): %s" % latched)
        if fail:
            print()
            print("✗ 这些车在这一刻**收不到/不执行**指令: %s"
                  % " ".join("car%d" % i for i in fail))
            print("  ⇒ 现在就去查,别急着做实验:")
            if not args.no_tick:
                print("     ★ 本工作区是**固定周期节拍版**: 车端「收到一次节拍算一个周期」⇒ 多了一层"
                      "要先排除的:")
                print("       · 上面 2b 打印的是 '✓ 节拍已在发' 还是 '⚠ 10 s 内没收到'?")
                print("       · 现在有没有**别的** tick_host 在抢(正式演示还在跑?): pgrep -af '[t]ick_host'")
                print("       · 车端 ~/logfile/agent%d.log 里有没有「第一拍」行 —— 没有 = 这台车一个节拍"
                      "都没收到," % fail[0])
                print("         它就没开过周期、不会发 vsafe(桥 watchdog 停车), 与 agent/桥/串口都无关。")
            print("     1) 车上 ~/logfile/bridge%d.log 有没有 'Serial port /dev/ttyUSB0 opened';没有 ⇒ 桥没起来" % fail[0])
            print("     2) 车端进程在不在:  bash tools/car_side_ctl.sh status")
            print("     3) 场地里有没有东西卡住它的轮子 / 它是不是被线缆拽住")
            if repaired:
                print("     4) 本脚本**已经自动重启过它们 %d 次桥**(闸门与串口都换新了)但仍不动"
                      % 1)
                print("        ⇒ agent、桥、串口都排除了: 大概率是这一台车本身(板子/电机/供电/线材)。")
            else:
                print("     4) 上面都正常 ⇒ 用 bash tools/car_side_ctl.sh restart-bridges %s 复位桥后重跑 exp.sh"
                      % " ".join(str(i) for i in fail))
            return 3
        print()
        print("✓ 六台都真的动了 ⇒ 接下来按 ↑/ENTER 使能,不会再有车'等一会才连上'。"
              if args.n == 6 else "✓ 四台都真的动了 ⇒ 接下来按 ↑/ENTER 使能。")
        print("  (自检把每台车朝场地中心挪了 ~%.0f cm。第一次按 ↑ 时它们会自己回到「上」组的位置。)"
              % (args.need * 100))
        return 0
    finally:
        if enabled:      # 只在真的发过使能时才发 BACKSPACE: 位姿检查失败/--pose-only 时
            try:         # 绝不能碰 /Car/key(那一发会把桥的闸门关掉)
                node.send_key(K_BACKSPACE, 2, 0.1)
            except Exception:
                pass
        # ⚠ 收尾必须两个临时节点都杀干净: 留下的 goal_host 会继续广播目标,
        #   留下的 tick_host 会继续发节拍(正式演示里就会出现**两个**节拍源 —— 序号不同、
        #   互相打架 ⇒ 车端"收到一次节拍算一个周期"会把周期切碎)。两个都按进程组杀。
        if gh is not None or tick is not None:
            # ★ 必须按**进程组**杀: 进程 pid 只是 `ros2 run` 的 python 包装, 单杀它会把
            #   真正的节点留成孤儿继续跑(实测过)。
            def _killpg(proc, sig):
                try:
                    os.killpg(os.getpgid(proc.pid), sig)
                    return True
                except Exception:
                    return False
            for proc in (gh, tick):
                if proc is None:
                    continue
                try:
                    if _killpg(proc, signal.SIGINT):
                        proc.wait(timeout=4)    # 正常退出路径(ROS 节点收到 SIGINT 会优雅收工)
                except Exception:
                    if _killpg(proc, signal.SIGKILL):
                        try:
                            proc.wait(timeout=2)
                        except Exception:
                            pass
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    sys.exit(main())
