#!/bin/bash
# kb_car1.sh — car1 键盘直驱测试(方向键让 car1 动起来;文件夹说明见同目录 README.md)
# 用法: bash tools/keyboard_test/kb_car1.sh [速度档 cm/s, 默认 20] [--dry-run]
#   --dry-run 只做预检(环境/车端桥/串口/停 agent/DDS 连通)并打印将要执行的命令, 不动车。
set -u
CAR=1
IP=192.168.1.71
USER=car1
MIRROR_X=1.0
MIRROR_Y=1.0        # 正常底盘(car1/car2/car6)
SKEW_DEG=0.0         # 两轴正交, 不做补偿
source "$(dirname "$0")/_kb_common.sh"
kb_main "$@"
