#!/bin/bash
# sim_ab.sh — 离线六车闭环 A/B 驱动(域 42, 假位姿, 不碰真车/串口)
#
#   bash tools/sim_ab.sh <标签> [launch 额外参数…]
#
# 例:
#   bash tools/sim_ab.sh stable                                  # 稳定版默认(S1+S2 全开)
#   bash tools/sim_ab.sh stable_S1only  near_hyst:=0.05 wait_near_only:=false
#   bash tools/sim_ab.sh stable_S2only  near_hyst:=0.0  wait_near_only:=true
#   bash tools/sim_ab.sh orig           near_hyst:=0.0  wait_near_only:=false   # = 快版原行为
#
# 做三件事: 起 rehearsal(keyboard:=false) → 依次发 ↑ / ← → ↑ / ↓(留足收敛时间) → BACKSPACE,
# 然后把 ~/logfile/sim_car{1..6}.txt 另存到 <工作区>/../sim_ab_out/<标签>/ 供分析。
#
# ⚠ 域 42 是**仿真专用**(见 ros2-car-demo-constraints): 真机绝不能用。本脚本把它写死,
#   且启动前显式 unset 真机环境 —— 与「把仿真的 ↑ 喂给真车」这类事故物理隔离。
# ⚠ 跑完必须确认没有残留(fake_mocap / car_agent 能活几小时, 会和新一轮抢同一份 sim 日志,
#   把别的 M 的行混进来)。本脚本收尾会自己核对并在必要时强杀。
set -u
WS=$(cd "$(dirname "$0")/.." && pwd)
TAG=${1:?用法: bash tools/sim_ab.sh <标签> [launch 额外参数…]}; shift
EXTRA=("$@")

OUT="$WS/../sim_ab_out/$TAG"
mkdir -p "$OUT"

unset VIRTUAL_ENV
export PATH="/usr/bin:$PATH"
export ROS_DOMAIN_ID=42
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# ROS 的 setup.bash 里有裸变量引用(AMENT_TRACE_SETUP_FILES 等), 本脚本开着 set -u 会当场炸。
# 临时关掉再 source(与 tools/_demo_env.sh 同一套做法)。
set +u
source /opt/ros/jazzy/setup.bash
source "$WS/install/setup.bash"
set -u

# 起始状态清理(括号形式, 绝不自杀)
pkill -f '[f]ake_mocap' 2>/dev/null
pkill -f '[l]ib/car_agent/car_agent' 2>/dev/null
sleep 1

LOG="$OUT/launch.log"
echo "=== [$TAG] 起 rehearsal 额外参数: ${EXTRA[*]:-（无）} ==="
setsid ros2 launch car_demo_bringup distributed_rehearsal.launch.py \
    keyboard:=false "${EXTRA[@]}" >"$LOG" 2>&1 &
LPID=$!
sleep 8      # 等 fake_mocap / goal_host / 六个 agent 完成 DDS 发现匹配

key() {      # $1=键码 $2=发多久(秒)
  python3 "$WS/tools/send_key.py" "$1" --secs "$2" --expect 7 --wait 15 \
      2>&1 | sed "s/^/    [$TAG] /"
}

echo "=== [$TAG] ↑ 使能(并选"上"组) ==="
key 65 2.5
sleep 26
echo "=== [$TAG] ← 左 ==="
key 68 2.5
sleep 26
echo "=== [$TAG] ↑ 上 ==="
key 65 2.5
sleep 26
echo "=== [$TAG] ↓ 下 ==="
key 66 2.5
sleep 26

echo "=== [$TAG] BACKSPACE 停 ==="
key 127 2.0
sleep 2

# ---- 收尾: 停 launch + 核对无残留 ----
kill -TERM -"$LPID" 2>/dev/null
sleep 2
pkill -f '[d]istributed_rehearsal.launch' 2>/dev/null
pkill -f '[f]ake_mocap' 2>/dev/null
pkill -f '[l]ib/car_agent/car_agent' 2>/dev/null
pkill -f '[g]oal_host' 2>/dev/null
sleep 1
LEFT=$(pgrep -c -f '[f]ake_mocap' 2>/dev/null || true)
[ "${LEFT:-0}" = "0" ] && echo "  ✓ 无残留" || echo "  ⚠ 还有 $LEFT 个 fake_mocap 残留!"

# ---- 另存数据 ----
for n in 1 2 3 4 5 6; do
  for f in "sim_car$n.txt" "sim_car${n}_step.txt" "sim_car${n}_cycle.txt" "sim_car${n}_snap.txt"; do
    [ -f "$HOME/logfile/$f" ] && cp -a "$HOME/logfile/$f" "$OUT/"
  done
done
cp -a "$HOME/logfile/sim_car_poses.txt" "$HOME/logfile/sim_vsafe.txt" "$OUT/" 2>/dev/null

echo
echo "=== [$TAG] 完成; 数据在 $OUT ==="
wc -l "$OUT"/sim_car[1-6].txt 2>/dev/null | tail -8
