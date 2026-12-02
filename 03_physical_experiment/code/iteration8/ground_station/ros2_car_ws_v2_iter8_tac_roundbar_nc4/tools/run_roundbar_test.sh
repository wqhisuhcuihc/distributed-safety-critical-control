#!/usr/bin/env bash
# run_roundbar_test.sh — 离线验收: ★轮次屏障 + 冻结位置广播(roundbar)
#
#   流程: 起 rehearsal(keyboard:=false, 域 42) → ↑ 使能+上 → (可选)↓/←/→ → BACKSPACE → 收工
#   用法: bash tools/run_roundbar_test.sh              # 全流程(上/下/左/右, 每组停 SETTLE 秒)
#         SETTLE=45 DIRS="65" bash tools/run_roundbar_test.sh    # 短程(只使能+上)
#
#   ⚠ 关键判据(与定时器版不同):
#     · 地面站 tick_host 日志里应当出现 "第 N 拍释放(六车报告 [...])" 且**几乎不出现** "屏障超时";
#     · 每拍释放的间隔 ≈ 六台车里最慢那一轮的耗时(不再是固定 Δt);
#     · 六车对同一条节拍拿到的位置是同一串字节 ⇒ 各车 carN_cycle.txt 同一 cycle 号的 mask 列必须逐位相同。
#   注意: 不能用 set -u —— ROS 的 setup.bash 引用未绑定的 AMENT_TRACE_SETUP_FILES。
WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_roundbar_nc4"
LOG="$HOME/logfile"
SETTLE="${SETTLE:-85}"
DIRS="${DIRS:-65 66 68 67}"      # 65=↑ 66=↓ 68=← 67=→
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

echo "=== 启动 rehearsal(轮次屏障模式, keyboard 关) ==="
setsid ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false \
  > /tmp/roundbar_launch.log 2>&1 &
sleep 18

key() {  # $1=十进制键码  $2=描述
  echo "[$(date +%T)] 发键 $2 (码 $1)"
  timeout 12 ros2 topic pub --rate 10 --times 20 -w 7 /Car/key std_msgs/msg/Char "{data: $1}" \
    > /dev/null 2>&1
}

for k in $DIRS; do
  case "$k" in
    65) d="↑ 使能+上" ;; 66) d="↓ 下" ;; 68) d="← 左" ;; 67) d="→ 右" ;;
    127) d="BACKSPACE 急停" ;; *) d="码 $k" ;;
  esac
  key "$k" "$d"
  if [ "$k" != 127 ]; then echo "  等 ${SETTLE} s"; sleep "$SETTLE"; fi
done

echo "=== 收尾: 停机 ==="
for n in car_agent fake_mocap tick_host goal_host record_poses record_vsafes keyboard; do
  pkill -x "$n" 2>/dev/null
done
sleep 2
echo "=== 测试结束 ==="
