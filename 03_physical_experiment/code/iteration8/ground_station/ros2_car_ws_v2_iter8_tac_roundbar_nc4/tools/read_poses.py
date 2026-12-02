#!/usr/bin/env python3
"""read_poses.py — 读六车当前位姿(世界系)并打印 / 输出 JSON

用法:
    source tools/_demo_env.sh 2>/dev/null   # 或直接跑, 见文件末尾的自举
    python3 tools/read_poses.py             # 人看的表格 + 两两最小间距
    python3 tools/read_poses.py --json      # 给脚本吃的 {"x":[...], "y":[...], "yaw":[...]}
    python3 tools/read_poses.py --wait 20   # 最长等 20 s 收齐六车(默认 10)

坐标系(frame_convention.hpp):
    世界 x = pose.position.x
    世界 y = -pose.position.z        ← ⚠ pose.position.y 是 NatNet 竖直轴, 无意义, 别看它
    yaw   = atan2(2(qw*qy + qz*qx), 1 - 2(qx^2 + qy^2))    绕 NatNet +Y 的平面航向

QoS: 订阅必须用 BEST_EFFORT —— 位姿订阅是双车实测后改成的 BEST_EFFORT keep_last 2
     (防可靠性风暴)。用 RELIABLE 订阅在 pub 为 BEST_EFFORT 时直接收不到。
"""
import argparse
import json
import math
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from geometry_msgs.msg import PoseStamped
except ImportError as e:  # 常见原因: 被 .venv 抢了 python3
    sys.exit(f"import 失败({e}) —— 先 source tools/_demo_env.sh 再跑本脚本")


def yaw_of(q) -> float:
    return math.atan2(2.0 * (q.w * q.y + q.z * q.x), 1.0 - 2.0 * (q.x * q.x + q.y * q.y))


class PoseReader(Node):
    def __init__(self, cars, timeout):
        super().__init__('read_poses_tmp')
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT,
                         history=HistoryPolicy.KEEP_LAST)
        self.got = {}
        self.deadline = time.time() + timeout
        for n in cars:
            self.create_subscription(
                PoseStamped, f'/syx_car_{n}/pose_stamped',
                lambda m, n=n: self.got.__setitem__(n, m), qos)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--cars', default='1,2,3,4,5,6')
    ap.add_argument('--timeout', '--wait', dest='timeout', type=float, default=10.0)
    ap.add_argument('--json', action='store_true')
    a = ap.parse_args()
    cars = [int(c) for c in a.cars.split(',') if c.strip()]

    rclpy.init()
    node = PoseReader(cars, a.timeout)
    # ⚠ 必须在**主线程**里 spin_once 轮询, 不能开后台线程 rclpy.spin() ——
    #   后台线程还在 spin 的时候就 destroy_node() 会 `terminate called without an
    #   active exception` 直接核心转储(2026-09-13 实测踩到)。
    while time.time() < node.deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
        if all(n in node.got for n in cars):
            break
    got = {n: node.got[n] for n in cars if n in node.got}
    node.destroy_node()
    rclpy.shutdown()

    if len(got) < len(cars):
        missing = [c for c in cars if c not in got]
        print(f"⚠ 没收到: {missing}  (位姿话题没数据? natnet 起了吗 / 刚体在跟踪吗)", file=sys.stderr)

    pts = {}
    for n in cars:
        if n not in got:
            continue
        m = got[n]
        pts[n] = (m.pose.position.x, -m.pose.position.z, yaw_of(m.pose.orientation))

    if a.json:
        print(json.dumps({'x': [pts[n][0] for n in cars if n in pts],
                          'y': [pts[n][1] for n in cars if n in pts],
                          'yaw': [pts[n][2] for n in cars if n in pts],
                          'cars': [n for n in cars if n in pts]}))
        return

    print(f"{'车':<5}{'世界 x':>10}{'世界 y':>10}{'yaw(°)':>10}")
    for n in cars:
        if n in pts:
            x, y, yw = pts[n]
            print(f"car{n:<2}{x:>10.3f}{y:>10.3f}{math.degrees(yw):>10.2f}")
        else:
            print(f"car{n:<2}{'—':>10}{'—':>10}{'—':>10}")
    if len(pts) >= 2:
        best = None
        ns = sorted(pts)
        for i, p in enumerate(ns):
            for q in ns[i + 1:]:
                d = math.hypot(pts[p][0] - pts[q][0], pts[p][1] - pts[q][1])
                if best is None or d < best[0]:
                    best = (d, p, q)
        print(f"\n两两最小间距: {best[0]:.3f} m  (car{best[1]} - car{best[2]})   "
              f"{'⚠ < Ds=0.6, 算法会判过近' if best[0] < 0.6 else '✓ ≥ Ds=0.6'}")


if __name__ == '__main__':
    main()
