#!/bin/bash
# car1 车端 agent 启动脚本(car_id:=1)
# 用法(在 car1 上, 用户 car1):  setsid bash ~/run_agent1.sh </dev/null >/dev/null 2>&1 &
# 常驻运行; 重启: pkill -f "[d]istributed_car.launch" 后再起。
# 停止运动: 地面站键盘按 BACKSPACE(agent 持续发零); 完全停: 上面的 pkill。
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash
source /home/car1/car_side_ws/install/setup.bash
exec ros2 launch car_demo_bringup distributed_car.launch.py \
  car_id:=1 \
  pose_topic:=/syx_car_1/pose_stamped \
  heading_offset_deg:=-90.0 \
  correctpi3:=1.0 \
  > /home/car1/logfile/agent1.log 2>&1
