#!/usr/bin/env python3
"""pose_gap_probe.py — 量位姿流的间隔(找"六台车同时卡住"的元凶)

用法:
    python3 tools/pose_gap_probe.py            # 盯 60 s
    python3 tools/pose_gap_probe.py --secs 30

为什么需要它:
    单轮周期的尾部里, 五台六台车**同时**出现几百毫秒的停滞时, 那不是车或 Wi-Fi 的问题 ——
    car_agent 每轮都要等自己的 selfPoseCb 把 update_selfpose_ 清掉才开始下一轮
    (car_agent.cpp:417-424 那道门)。**位姿流一断, 六台车一起等。**
    所以看到成组尖刺, 先来这里看位姿流有没有洞, 再怀疑网络。

判据:
    * 位姿话题标称 ~240 Hz(间隔 ~4 ms)。出现 >100 ms 的洞 = Motive/NatNet 掉帧。
    * 六个话题的洞出现在**同一时刻** ⇒ 源头在地面站(natnet 节点 / Motive / USB), 与车无关。
    * 洞只在某一台车的自己的话题上 ⇒ 那台刚体被遮挡了。
"""
import argparse
import statistics
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import PoseStamped
except ImportError as e:
    sys.exit(f"import 失败({e}) —— 先 source tools/_demo_env.sh 再跑本脚本")


class GapProbe(Node):
    def __init__(self, cars):
        super().__init__('pose_gap_probe_tmp')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.last = {}
        self.gaps = {n: [] for n in cars}     # 间隔(ms)
        self.stamps = {n: [] for n in cars}   # 洞的绝对时刻(用于判断是否同时)
        for n in cars:
            self.create_subscription(
                PoseStamped, f'/syx_car_{n}/pose_stamped',
                lambda m, n=n: self._cb(n), qos)

    def _cb(self, n):
        now = time.time()
        t0 = self.last.get(n)
        self.last[n] = now
        if t0 is None:
            return
        g = (now - t0) * 1000.0
        self.gaps[n].append(g)
        if g > 100.0:
            self.stamps[n].append((now, g))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cars', default='1,2,3,4,5,6')
    ap.add_argument('--secs', type=float, default=60.0)
    ap.add_argument('--thresh', type=float, default=100.0, help='多大的间隔算"洞"(ms)')
    a = ap.parse_args()
    cars = [int(c) for c in a.cars.split(',') if c.strip()]

    rclpy.init()
    node = GapProbe(cars)
    t_end = time.time() + a.secs
    while time.time() < t_end:
        rclpy.spin_once(node, timeout_sec=0.1)
    node.destroy_node()
    rclpy.shutdown()

    print(f"════════ 位姿流间隔探针   盯了 {a.secs:.0f} s ════════")
    print(f"{'话题':<10}{'速率':>9}{'P50':>8}{'P99':>9}{'最大':>10}{'洞(>%.0fms)' % a.thresh:>13}" % ())
    for n in cars:
        g = node.gaps[n]
        if not g:
            print(f"/syx_car_{n:<3}{'没数据':>9}")
            continue
        g2 = sorted(g)
        p50 = g2[len(g2) // 2]
        p99 = g2[min(len(g2) - 1, int(len(g2) * 0.99))]
        holes = [x for x in g if x > a.thresh]
        print(f"/syx_car_{n:<3}{1000.0/statistics.mean(g):>8.1f}Hz{p50:>8.2f}{p99:>9.2f}{g2[-1]:>10.2f}{len(holes):>13}")

    print()
    allholes = sorted([(t, n, g) for n in cars for t, g in node.stamps[n]])
    if not allholes:
        print(f"  ✓ 全程没有 >{a.thresh:.0f} ms 的洞 —— 位姿流是干净的")
        return
    print(f"  洞的明细(共 {len(allholes)} 个), 看是否多台同时:")
    base = allholes[0][0]
    for t, n, g in allholes[:40]:
        print(f"    t+{t-base:7.3f}s   car{n}   {g:8.1f} ms")
    # 同时性: 把时刻按 50 ms 分桶, 同一个桶里有多台车 = 同时发生
    buckets = {}
    for t, n, g in allholes:
        buckets.setdefault(round(t * 20), set()).add(n)
    multi = [b for b in buckets.values() if len(b) >= 3]
    print()
    if multi:
        print(f"  ⚠ 有 {len(multi)} 处 ≥3 台车**同时**出现洞 ⇒ 源头在地面站(natnet/Motive/USB),")
        print(f"    不是车也不是 Wi-Fi。单轮周期的尾部尖刺就是这么来的。")
    else:
        print(f"  ✓ 洞都是单台的 ⇒ 更像那几台刚体被遮挡, 与地面站无关。")


if __name__ == '__main__':
    main()
