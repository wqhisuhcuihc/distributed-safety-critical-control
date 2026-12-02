#!/bin/bash
# car2 车端串口桥启动脚本(car_id:=2, 订 /car2_vsafe) — 由用户 car2 执行(非 root!)
# 用法(在 car2 上, 用户 car2):
#   setsid bash ~/run_bridge2.sh </dev/null >/dev/null 2>&1 &
# ⚠ 必须与 car_agent 同用户运行(不能 root): 同机跨用户 FastDDS 收不到 agent 的 vsafe(车不动)。
#   /dev/ttyUSB0 属 root:dialout, 用户需在 dialout 组(groups car2 应含 dialout)。
# 常驻运行, 无需随演示启停; 重启: 先 pkill -f "[c]hassis_bridge" 再起本脚本。
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash
source /home/car2/car_side_ws/install/setup.bash
exec ros2 run chassis_bridge chassis_bridge \
  --ros-args -r __node:=board_serial2 -p car_id:=2 -p port:=/dev/ttyUSB0 \
  > /home/car2/logfile/bridge2.log 2>&1
