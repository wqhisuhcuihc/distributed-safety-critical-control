#!/bin/bash
# _demo_env.sh — 真机演示栈的环境母本(被 tools/*.sh source, 不要直接执行)
#
# 为什么单独抽出来:
#   ① 地面站的 shell 里有个 .venv 会抢 python3(缺 yaml/rclpy), 只 unset VIRTUAL_ENV 不够,
#      还要把 /usr/bin 提到 PATH 前面;
#   ② 每台机器起 DDS 前必须 export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET;
#   ③ **真机必须跑在域 0**。仿真/自测一律域 42 —— 两边话题名完全相同(/Car/key、
#      /Target_pose、Samples_Car*、/uk_message*、/carN_vsafe), 串了就是"按键开真车"。
#      所以这里显式清掉 ROS_DOMAIN_ID, 并在它原本非空时大声警告。
#   ④ 工作区路径**按本脚本自身位置推导**(工具的 install)。本目录是「论文步长 W⁻¹ 改造」
#      的副本 ros2_car_ws_v2_step, 与只读原版 ros2_car_ws_v2 各自 source 自己的 install ——
#      两个工作区包名相同, **同一个终端里只能 source 一个**, 混用会跑错二进制。

if [ -n "${ROS_DOMAIN_ID:-}" ] && [ "$ROS_DOMAIN_ID" != "0" ]; then
  echo "⚠⚠ 检测到 ROS_DOMAIN_ID=$ROS_DOMAIN_ID (仿真域)。真机工具必须用域 0, 已强制清除。" >&2
  echo "    若您本意是跑离线仿真, 请不要用本目录的真机工具。" >&2
fi
unset ROS_DOMAIN_ID
unset VIRTUAL_ENV
export PATH="/usr/bin:$PATH"
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# ⑤ 地面站侧 DDS 传输固定 UDPv4(2026-09-20 加): kill -9 掉的 ROS 进程会在 /dev/shm 留下
#    具名信号量端口锁(sem.fastrtps_portN_mutex), 而 Fast DDS 的共享内存通道只在**同机**进程
#    之间用 ⇒ 新节点抽到那些端口就永久卡在「建 participant」(一行日志都不打): 现场表现是
#    goal_host / tick_host / 记录器静默不工作、动作自检报「目标没生效」。跨机通信本来就是 UDP
#    ⇒ 本机只留 UDPv4 对实验数据无影响(2026-09-20 整场真机六车实验就是这么跑的)。只影响本机。
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
# ROS 的 setup.bash 里有裸变量引用(AMENT_TRACE_SETUP_FILES 等), 调用方若开了 set -u 会当场炸。
# 临时关掉, source 完再恢复调用方原来的设置。
__had_u=0; case $- in *u*) __had_u=1;; esac
set +u
source /opt/ros/jazzy/setup.bash
WS=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)   # 本文件在 tools/ 下
source "$WS/install/setup.bash"
[ "$__had_u" = 1 ] && set -u
unset __had_u

export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

# 车号 -> IP
IP_OF() { echo "192.168.1.$((70 + $1))"; }

# 车端一条 ssh 的小封装: rsh <车号> <远程命令>
rsh() { timeout 20 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=6 "car$1@$(IP_OF $1)" "$2" 2>/dev/null; }
