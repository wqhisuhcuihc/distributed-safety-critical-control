#!/bin/bash
# 一键编译地面站端工作区(ROS2 Jazzy; Release)
set -e
cd "$(dirname "$0")/ros2_car_ws_v2_iter8_tac_roundbar_nc4"
unset VIRTUAL_ENV 2>/dev/null || true
export PATH="/usr/bin:$PATH"
source /opt/ros/jazzy/setup.bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
echo "编译完成。起演示: bash ../start_demo.sh"
