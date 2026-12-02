#!/usr/bin/env python3
"""send_key.py — 向 /Car/key 发按键(先等 DDS 发现完成, 再发)

用法:
    python3 tools/send_key.py up                  # ↑ 使能(等订阅端匹配齐, 发 3 s)
    python3 tools/send_key.py up --secs 6
    python3 tools/send_key.py stop                # BACKSPACE(停)
    python3 tools/send_key.py left --expect 12    # 桥也在跑时订阅端是 12(6 agent + 6 桥)
    python3 tools/send_key.py 65                  # 也可以直接给键码

键码(car_demo_common/keyboard.h): UP=65 DOWN=66 RIGHT=67 LEFT=68 ENTER=10 BACKSPACE=127
    ⚠ UP 和 ENTER 都会使能; 方向键在 goal_host 那边还兼"选目标组"。

为什么不能用 `ros2 topic pub --times 20 /Car/key ...`:
    那是临时新建一个 DDS participant、只活 2 s。跨 Wi-Fi 的 SPDP 发现要让**每台车**
    都认到这个新发布者, 需要几秒。没认到的车上, 这 20 帧全部丢在 DDS 层 —— 车的
    keyCb 根本不会被调用, 也就是"按了 ↑ 但车没反应"。
    2026-09-13 实测: 同样一条 `ros2 topic pub` ↑, 第一次六台全收到, 第二次只有 car5 收到,
    整场实验白跑(六台里只有一台开轮, 其余五台日志一行没长)。
    本脚本先 spin 等到 get_subscription_count() 涨到 --expect, 确认订阅端都匹配上了再发。
    ⚠ 但这仍**不保证**每台都收到(反方向发现可能滞后), 所以发完必须用"车上
      ~/logfile/carN.txt 行数有没有涨"逐台验 —— 见 round_period_test.sh 的【5/8】。
"""
import argparse
import sys
import time

try:
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
    from std_msgs.msg import Char
except ImportError as e:  # 常见原因: 被 .venv 抢了 python3
    sys.exit(f"import 失败({e}) —— 先 source tools/_demo_env.sh 再跑本脚本")

KEYS = {
    'up': 65, 'down': 66, 'right': 67, 'left': 68,
    'enter': 10, 'stop': 127, 'backspace': 127,
}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('key', help='up/down/left/right/stop, 或直接给键码数字')
    ap.add_argument('--secs', type=float, default=3.0, help='发多久(默认 3 s, 10 Hz)')
    ap.add_argument('--expect', type=int, default=6,
                    help='等几个订阅端匹配上再发(默认 6 = 六台 agent; 桥也在跑时是 12)')
    ap.add_argument('--wait', type=float, default=12.0, help='最长等发现多久(秒)')
    a = ap.parse_args()

    if a.key in KEYS:
        code = KEYS[a.key]
    else:
        try:
            code = int(a.key)
        except ValueError:
            sys.exit(f"不认识的键: {a.key}(可用: {', '.join(KEYS)}, 或键码数字)")
    name = a.key if a.key in KEYS else f"键码 {code}"

    rclpy.init()
    node = Node('send_key_tmp')
    # 与 agent 的 key_sub_(qosReliable(1)) 兼容: RELIABLE/keep_last/volatile
    qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE,
                     history=HistoryPolicy.KEEP_LAST)
    pub = node.create_publisher(Char, '/Car/key', qos)

    # ---- 等发现: 订阅端都匹配上了再发 ----
    last = -1
    t0 = time.time()
    while time.time() - t0 < a.wait:
        rclpy.spin_once(node, timeout_sec=0.1)
        c = pub.get_subscription_count()
        if c != last:
            print(f"  匹配订阅端 {c}/{a.expect} …")
            last = c
        if c >= a.expect:
            break
    matched = pub.get_subscription_count()
    if matched >= a.expect:
        print(f"  ✓ 匹配订阅端 {matched}/{a.expect}")
    else:
        print(f"  ⚠ 只匹配到 {matched}/{a.expect} 个订阅端(等了 {a.wait:.0f} s)—— 还是发,"
              f" 但可能有车收不到")

    # ---- 发 ----
    msg = Char()
    msg.data = code
    n = 0
    t_end = time.time() + a.secs
    while time.time() < t_end:
        pub.publish(msg)
        n += 1
        rclpy.spin_once(node, timeout_sec=0.0)
        time.sleep(0.1)
    print(f"  ✓ 已发 {n} 帧 {name}({code})")

    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
