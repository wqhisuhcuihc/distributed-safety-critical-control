#!/usr/bin/env bash
# 一次性离线验收: 统一位置快照版 + Δt(launch 默认值 = 0.1) + 第七批参数 + M=9
# 流程: 起 rehearsal(keyboard:=false) -> ↑ 上 -> ↓ 下 -> ← 左 -> → 右 -> BACKSPACE -> 收工
# 注意: 不能用 set -u —— ROS 的 setup.bash 引用未绑定的 AMENT_TRACE_SETUP_FILES。
WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fixed_snap"
LOG="$HOME/logfile"
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export ROS_DOMAIN_ID=42
source "$WS/install/setup.bash"

# 清场(方括号形式, 绝不用 pkill -f)
for n in car_agent fake_mocap tick_host goal_host record_poses record_vsafes keyboard; do
  pkill -x "$n" 2>/dev/null
done
sleep 1
rm -f "$LOG"/sim_car_poses.txt "$LOG"/sim_vsafe.txt "$LOG"/sim_car[1-6]_cycle.txt "$LOG"/sim_car[1-6]_step.txt

echo "=== 启动 rehearsal(Δt 走 launch 默认值, keyboard 关) ==="
setsid ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false \
  > /tmp/snap_dt01_launch.log 2>&1 &
sleep 18

key() {  # $1=十进制键码  $2=描述
  echo "[$(date +%T)] 发键 $2 (码 $1)"
  timeout 12 ros2 topic pub --rate 10 --times 20 -w 7 /Car/key std_msgs/msg/Char "{data: $1}" \
    > /dev/null 2>&1
}

key 65 "↑ 使能+上"   ; echo "  等 70 s 收敛"; sleep 70
key 66 "↓ 下"        ; echo "  等 85 s 收敛"; sleep 85
key 68 "← 左"        ; echo "  等 85 s 收敛"; sleep 85
key 67 "→ 右"        ; echo "  等 85 s 收敛"; sleep 85

echo "=== 收尾: 停机 ==="
for n in car_agent fake_mocap tick_host goal_host record_poses record_vsafes keyboard; do
  pkill -x "$n" 2>/dev/null
done
sleep 2
echo "=== 测试结束 ==="
