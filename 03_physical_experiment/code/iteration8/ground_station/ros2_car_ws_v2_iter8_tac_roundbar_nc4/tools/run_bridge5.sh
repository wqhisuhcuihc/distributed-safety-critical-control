#!/bin/bash
# car5 车端串口桥启动脚本(car_id:=5, 订 /car5_vsafe) — 由用户 car5 执行(非 root!)
# 用法(在 car5 上, 用户 car5):
#   setsid bash ~/run_bridge5.sh </dev/null >/dev/null 2>&1 &
# ⚠ 必须与 car_agent 同用户运行(不能 root): 同机跨用户 FastDDS 收不到 agent 的 vsafe(车不动)。
#   /dev/ttyUSB0 属 root:dialout, 用户需在 dialout 组(groups car5 应含 dialout)。
# 常驻运行, 无需随演示启停; 重启: 先 pkill -f "[c]hassis_bridge" 再起本脚本。
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash
source /home/car5/car_side_ws/install/setup.bash
exec ros2 run chassis_bridge chassis_bridge \
  --ros-args -r __node:=board_serial5 -p car_id:=5 -p port:=/dev/ttyUSB0 \
  > /home/car5/logfile/bridge5.log 2>&1
