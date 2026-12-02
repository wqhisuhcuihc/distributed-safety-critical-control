#!/usr/bin/env python3
"""auto_drive.py — 常驻按键驱动器: 从 stdin 读指令, 往 /Car/key 发键

    printf '10 1.0\\n67 60\\n' | python3 tools/auto_drive.py --expect 12

stdin 每行一条指令, 格式:  <键码> <持续秒数>
    quit / 空行(EOF) 退出

为什么做成**常驻 + stdin** 而不是每次 `send_key.py` 起一个新进程:
    send_key.py 每次都新建一个 DDS participant。跨 Wi-Fi 的 SPDP 发现要让**每台车**都认到
    这个新发布者要几秒, 没认到的车这几帧全丢在 DDS 层(keyCb 根本不会被调用)。一轮演示要发
    "ENTER → 右 → 停 → 左 → …" 十几次键, 每次都赔一遍发现时间又慢又容易漏。
    常驻进程只发现一次, 之后所有按键走同一条已建立的 writer。**这也是"按键整条漏给某一台"
    的主要来源** —— 配套的兜底是自动脚本里的逐车日志核对与补发。

--expect: 等几个订阅端匹配上再开始发。
    真机 = 6(六个 car_agent) + 6(六个 chassis_bridge) = **12**;
    离线仿真 rehearsal(域 42, 无桥) = **7**(6 agent + goal_host)。
    数错了会一直等到 --wait 超时(发还是会发, 但可能漏), 所以脚本里都从参数传。
"""
import argparse
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import Char
except ImportError as e:      # 常见原因: 地面站 shell 里的 .venv 抢了 python3
    sys.exit(f"import 失败({e}) —— 先 unset VIRTUAL_ENV 并 export PATH=\"/usr/bin:$PATH\"")

SEND_HZ = 10.0                # 按键连发频率。既有演示用的就是这个值(见 send_key.py)
UP, DOWN, RIGHT, LEFT, ENTER, BACKSPACE = 65, 66, 67, 68, 10, 127


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--expect', type=int, default=12,
                    help='等几个订阅端匹配上(真机 12 = 6 agent + 6 桥; 仿真 7)')
    ap.add_argument('--wait', type=float, default=20.0, help='最长等发现多久(秒)')
    a = ap.parse_args()

    rclpy.init()
    node = Node('auto_drive_key')
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(Char, '/Car/key', qos)

    t0 = time.time()
    last = -1
    while time.time() - t0 < a.wait:
        rclpy.spin_once(node, timeout_sec=0.1)
        c = pub.get_subscription_count()
        if c != last:
            print(f"  [auto_drive] 匹配订阅端 {c}/{a.expect} …", flush=True)
            last = c
        if c >= a.expect:
            break
    matched = pub.get_subscription_count()
    if matched >= a.expect:
        print(f"  [auto_drive] ✓ 匹配订阅端 {matched}/{a.expect}", flush=True)
    else:
        print(f"  [auto_drive] ⚠ 只匹配到 {matched}/{a.expect}(等了 {a.wait:.0f} s)—— 仍然发, "
              f"但可能有车收不到; 自动脚本的逐车日志核对会兜住", flush=True)
    print("READY", flush=True)

    msg = Char()
    for line in sys.stdin:
        line = line.strip()
        if not line:
            continue
        if line in ('quit', 'q', 'exit'):
            break
        parts = line.split()
        if len(parts) != 2:
            print(f"  [auto_drive] 忽略无法解析的指令: {line!r}", flush=True)
            continue
        try:
            code = int(parts[0]); secs = float(parts[1])
        except ValueError:
            print(f"  [auto_drive] 忽略无法解析的指令: {line!r}", flush=True)
            continue
        msg.data = code
        n = 0
        t_end = time.time() + secs
        while time.time() < t_end:
            pub.publish(msg)
            n += 1
            rclpy.spin_once(node, timeout_sec=0.0)
            time.sleep(1.0 / SEND_HZ)
        print(f"DONE {code} {n}", flush=True)

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
