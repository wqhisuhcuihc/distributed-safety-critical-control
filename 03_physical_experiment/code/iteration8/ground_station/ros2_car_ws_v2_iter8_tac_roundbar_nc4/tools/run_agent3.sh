#!/bin/bash
# car3 车端 agent 启动脚本(car_id:=3)
# 用法(在 car3 上, 用户 car3):  setsid bash ~/run_agent3.sh </dev/null >/dev/null 2>&1 &
# 常驻运行; 重启: pkill -f "[d]istributed_car.launch" 后再起。
# 停止运动: 地面站键盘按 BACKSPACE(agent 持续发零); 完全停: 上面的 pkill。
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
source /opt/ros/jazzy/setup.bash
source /home/car3/car_side_ws/install/setup.bash
exec ros2 launch car_demo_bringup distributed_car.launch.py \
  car_id:=3 \
  pose_topic:=/syx_car_3/pose_stamped \
  heading_offset_deg:=-90.0 \
  correctpi3:=1.0 \
  > /home/car3/logfile/agent3.log 2>&1
