#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""pose_rec.py — 录一辆车的位姿到文件(格式与 calib.py/pulse.py 一致, 可直接喂分析脚本)

用法:
  python3 tools/pose_rec.py <位姿话题> [输出文件]
    python3 tools/pose_rec.py /syx_car_6/pose_stamped /tmp/c6_drive.log
    python3 tools/pose_rec.py /syx_car_6/pose_stamped | tee /tmp/c6_drive.log

每行: `epoch P x y z qx qy qz qw` —— 原始 natnet 坐标(natnet z = −世界 y)。
配 tools/strafe_report.py 看"横向走长距离时南北漂多少"。
Ctrl-C 退出,退出前打印样本数与位姿频率(判断 Motive 漏帧/掉线用)。
"""
import sys
import time

import rclpy
import rclpy.qos as q
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


class PoseRec(Node):
    def __init__(self, topic, out):
        super().__init__("pose_rec")
        self.out = out
        self.n = 0
        self.t0 = None
        self.t_last = None
        # BEST_EFFORT 与 natnet 的高频流匹配(RELIABLE 订阅会被重传/队列拖住,
        # 实测出现过"整段收不到、事后成串补发"; pulse.py 同样用 BEST_EFFORT)
        self.create_subscription(
            PoseStamped, topic, self.cb,
            q.QoSProfile(depth=50, reliability=q.ReliabilityPolicy.BEST_EFFORT))

    def cb(self, m):
        t = time.time()
        p = m.pose.position
        o = m.pose.orientation
        line = "%.4f P %.4f %.4f %.4f %.6f %.6f %.6f %.6f" % (
            t, p.x, p.y, p.z, o.x, o.y, o.z, o.w)
        if self.out:
            self.out.write(line + "\n")
            self.out.flush()
        else:
            print(line, flush=True)
        self.n += 1
        if self.t0 is None:
            self.t0 = t
        self.t_last = t

    def report(self):
        if self.n < 2:
            print("⚠ 只收到 %d 帧位姿 —— 话题对不对? Motive 在推流吗?" % self.n,
                  file=sys.stderr)
            return
        dur = self.t_last - self.t0
        print("共 %d 帧, %.2f s, 平均 %.1f Hz, 最后一帧距今 %.2f s"
              % (self.n, dur, self.n / dur if dur > 0 else 0,
                 time.time() - self.t_last), file=sys.stderr)


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return 1
    topic = sys.argv[1]
    out = open(sys.argv[2], "w") if len(sys.argv) > 2 else None
    rclpy.init()
    node = PoseRec(topic, out)
    print("# 录 %s → %s (Ctrl-C 结束)" % (topic, sys.argv[2] if out else "stdout"),
          file=sys.stderr)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    node.report()
    if out:
        out.close()
    node.destroy_node()
    rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
