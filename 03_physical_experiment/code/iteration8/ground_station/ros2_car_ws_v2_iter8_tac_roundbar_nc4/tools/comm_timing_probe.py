#!/usr/bin/env python3
"""comm_timing_probe.py — 量化「每一步 uk 交换」的时间构成(纯只读, 不影响车)。

为什么要它:
  车端 carN.txt 只记整轮周期(dt)。要缩短它, 必须知道整轮里每一步 19 ms 花在哪:
  是网络传播、还是六车没对齐、还是某台车拖后腿。这个脚本在地面站同时订阅六车的
  /uk_message1..6, 用同一个进程的单调时钟给每条消息打到达时刻 —— 于是可以算出:
    ① 轮内步间隔    = 同一台车相邻两个 k 的到达时间差(≈ 车端 dt/5)
    ② 同步散布      = 同一个 k 的六车到达时刻 max-min(小 ⇒ 六车真的同刻发出)
    ③ 每车相对偏移  = 各车到达时刻相对当步最早的差(谁总是最后到 = 谁在拖后腿)
  uk 的 position.z 就是 k_self(car_agent 用它标轮内步号), 所以能直接按步分组。
  (本工作区 ros2_car_ws_v2_step 把 /uk_message 从 Vector3 换成了 Pose —— position.x/y=u、
   position.z=k、orientation.x=|G_i|²。原版 ros2_car_ws_v2 仍是 Vector3, 用原版的探针请去原版 tools/。)

用法(演示跑起来、按了方向键使能之后, 另开一个终端):
    source /home/ground/桌面/小车修改/ros2_car_ws_v2/tools/_demo_env.sh   # 或用您自己的环境
    python3 tools/comm_timing_probe.py            # 默认测 30 s
    python3 tools/comm_timing_probe.py -d 60      # 测 60 s
    python3 tools/comm_timing_probe.py --csv /tmp/steps.csv   # 顺便存原始数据

⚠ 只订阅、不发布任何东西, 对车与算法零影响; 但它是一个 DDS 订阅者, 会带来少量发现流量。
"""
import argparse
import statistics as st
import sys
import time
from collections import defaultdict, deque

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import Pose
except ImportError as e:
    print(f"导入 rclpy 失败: {e}\n"
          f"请先 source ROS 环境, 并确保用 /usr/bin/python3(不是 .venv 里的):\n"
          f"  unset VIRTUAL_ENV; export PATH=/usr/bin:$PATH", file=sys.stderr)
    raise


def pct(v, p):
    if not v:
        return float('nan')
    v = sorted(v)
    k = (len(v) - 1) * p
    f = int(k)
    c = min(f + 1, len(v) - 1)
    return v[f] + (v[c] - v[f]) * (k - f)


class Probe(Node):
    def __init__(self, cars, csv_path=None):
        super().__init__('comm_timing_probe')
        self.events = []            # (t, car, k)
        self.csv = open(csv_path, 'w') if csv_path else None
        if self.csv:
            self.csv.write('t_sec,car,k\n')
        qos = QoSProfile(depth=50, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        for c in cars:
            self.create_subscription(
                Pose, f'/uk_message{c}',
                lambda msg, car=c: self.cb(msg, car), qos)
        self.get_logger().info(f"订阅 /uk_message{[*cars]}, 开始计时…")

    def cb(self, msg, car):
        t = time.perf_counter()
        k = int(round(msg.position.z))   # 步长改造版: uk 换成 Pose, k_self 在 position.z
        self.events.append((t, car, k))
        if self.csv:
            self.csv.write(f'{t:.6f},{car},{k}\n')


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('-d', '--duration', type=float, default=30.0, help='采样秒数(默认 30)')
    ap.add_argument('--cars', default='1,2,3,4,5,6')
    ap.add_argument('--csv', default=None, help='把原始 (时刻,车,kself) 存成 csv')
    args = ap.parse_args()
    cars = [int(x) for x in args.cars.split(',')]

    rclpy.init()
    node = Probe(cars, args.csv)
    t0 = time.perf_counter()
    while time.perf_counter() - t0 < args.duration:
        rclpy.spin_once(node, timeout_sec=0.2)
    node.destroy_node()
    rclpy.shutdown()
    if node.csv:
        node.csv.close()

    ev = sorted(node.events)
    if len(ev) < 50:
        print(f"⚠ 只收到 {len(ev)} 条 uk。车没在跑? (要先使能: 键盘终端按 ↑)")
        return 1
    print(f"\n共收到 {len(ev)} 条 uk, 跨度 {ev[-1][0]-ev[0][0]:.1f} s "
          f"(平均 {len(ev)/(ev[-1][0]-ev[0][0]):.0f} 条/s)\n")

    # ① 同一台车相邻两次 uk 的间隔 —— 注意同一 k 会被重发(补丁的停滞重发也带 z=0),
    #    所以按 (car,k) 去重取首次到达。
    first = {}
    for t, car, k in ev:
        first.setdefault((car, k), t)
    per_car_steps = defaultdict(list)
    seq = defaultdict(list)
    for (car, k), t in sorted(first.items(), key=lambda x: x[1]):
        seq[car].append((t, k))
    for car, s in seq.items():
        for (t1, k1), (t2, k2) in zip(s, s[1:]):
            if k2 == k1 + 1:                       # 只在轮内相邻步之间统计
                per_car_steps[car].append(t2 - t1)
    allsteps = [x for v in per_car_steps.values() for x in v]
    if allsteps:
        print("① 相邻两步之间的时间(同一台车, ms):")
        print(f"   全部六车合计  n={len(allsteps)}  P50={pct(allsteps,0.5)*1000:.1f}  "
              f"P90={pct(allsteps,0.9)*1000:.1f}  P95={pct(allsteps,0.95)*1000:.1f}  "
              f"P99={pct(allsteps,0.99)*1000:.1f}  最大={max(allsteps)*1000:.1f}")
        for car in sorted(per_car_steps):
            v = per_car_steps[car]
            print(f"   car{car}: n={len(v):<5} P50={pct(v,0.5)*1000:6.1f}  P95={pct(v,0.95)*1000:6.1f}")

    # ②③ 把同一 k 的六车到达聚成一"步", 看散布
    by_k = defaultdict(list)                        # k -> [(t, car)]
    for t, car, k in sorted(first.items(), key=lambda x: x[1]):
        by_k[k].append((t, car))
    spreads, offsets = [], defaultdict(list)
    for k, lst in by_k.items():
        if len(lst) < 3:                            # 至少 3 台才算一步
            continue
        ts = [t for t, _ in lst]
        spreads.append(max(ts) - min(ts))
        tmin = min(ts)
        for t, car in lst:
            offsets[car].append(t - tmin)
    if spreads:
        print(f"\n② 同一个 k 的六车到达时刻散布(ms): n={len(spreads)}  "
              f"P50={pct(spreads,0.5)*1000:.1f}  P90={pct(spreads,0.9)*1000:.1f}  "
              f"最大={max(spreads)*1000:.1f}")
        print("   (散布小 ⇒ 六车确实同一时刻发出(相位锁定); 散布大 ⇒ 有车拖后腿)")
    if offsets:
        print("\n③ 每台车相对当步最早者的平均偏移(ms):")
        for car in sorted(offsets):
            v = offsets[car]
            print(f"   car{car}: 均值 {st.mean(v)*1000:6.2f}  P90 {pct(v,0.9)*1000:6.2f}  "
                  f"最晚 {max(v)*1000:6.2f}   (n={len(v)})")
    return 0


if __name__ == '__main__':
    sys.exit(main())
