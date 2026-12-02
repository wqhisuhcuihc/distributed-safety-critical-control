#!/bin/bash
# kb_car6.sh — car6 键盘直驱测试(方向键让 car6 动起来;文件夹说明见同目录 README.md)
# 用法: bash tools/keyboard_test/kb_car6.sh [速度档 cm/s, 默认 20] [--dry-run]
#   --dry-run 只做预检(环境/车端桥/串口/停 agent/DDS 连通)并打印将要执行的命令, 不动车。
set -u
CAR=6
IP=192.168.1.76
USER=car6
MIRROR_X=1.0
MIRROR_Y=1.0        # 正常底盘(car1/car2/car6)
SKEW_DEG=0.0         # 2026-09-13 复测(修好松动的轮子后): β−α 两次测得 +90.95°/+91.19°,
                     # 偏差仅 −0.95°/−1.19°(≤1.5° 合格), 两轴已正交, 不再做补偿。
                     # (旧值 3.9° 系 09-12 轮子故障期间所测; 且当时用的标定脚本对 vy 段
                     #  漏做 180° 归一, 会把正交的正常车算成噪声值 —— 已修, 见 calib_analyze.py)
source "$(dirname "$0")/_kb_common.sh"
kb_main "$@"
