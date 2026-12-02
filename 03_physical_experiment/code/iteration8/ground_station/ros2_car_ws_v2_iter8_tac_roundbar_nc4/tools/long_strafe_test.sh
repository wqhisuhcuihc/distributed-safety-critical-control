#!/bin/bash
# ============================================================================
# long_strafe_test.sh — 长距离直行/横移体检(专治"横向走的时候南北乱漂、车头慢慢转")
#
# 用法:
#   bash tools/long_strafe_test.sh [被测车=6] [对照车=2] [速度档 cm/s=20]
#   bash tools/long_strafe_test.sh 6 2 25
#
# 做四件事:
#   1) 先确认 OptiTrack 位姿在推流(没推流就直接退出, 不白跑)
#   2) 停被测车与该车对照的 agent(直驱期间不能和 agent 抢 /carN_vsafe)
#   3) 用 pulse.py 依次跑: 前进 12 s → 后退 12 s → 左移 15 s → 右移 15 s → 再左移 15 s
#      (同一个方向跑两遍, 用来暴露"随机性" —— 正常车两遍应该几乎一样)
#   4) 恢复两台车的 agent, 并打印 strafe_report.py 报告
#
# 报告里重点看三件事:
#   * 垂直(南北)漂移率 cm/m —— 平滑漂移, 就是两轴不正交那一类(可用 skew_deg 补)
#   * 突跳次数与合计位移     —— 突然窜出去, 是打滑/卡滞/编码器一类的机械问题
#   * 车头 yaw 漂移 °/s      —— 走直线时车头自己转, 说明四个轮子出力不对称
#
# 前提: ./install 已编译; 位姿话题 /syx_car{N}/pose_stamped; 两台车串口桥在跑。
# ============================================================================
set -u
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
PASS="${TAC_CAR_PASSWORD:?Set TAC_CAR_PASSWORD before running this script}"
CAR="${1:-6}"
REF="${2:-2}"
SPEED="${3:-20}"

say() { printf '%s\n' "$*"; }
die() { printf '❌ %s\n' "$*" >&2; exit 1; }

cd "$WS" || die "进不去 $WS"
# 本机 shell 里有个 .venv(VIRTUAL_ENV=…/小车修改/.venv)会把 python3 抢走,
# 那个 venv 没有 yaml/rclpy —— 只 unset VIRTUAL_ENV 不够, PATH 也得让 /usr/bin 优先。
unset VIRTUAL_ENV 2>/dev/null || true
export PATH="/usr/bin:$PATH"
set +u
source /opt/ros/jazzy/setup.bash || die "没有 /opt/ros/jazzy"
source "$WS/install/setup.bash" || die "先 colcon build"
set -u
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET

check_pose() {                     # 位姿在推流吗(6 s 内收到一帧就算)
  local c=$1
  timeout 7 ros2 topic echo "/syx_car${c}/pose_stamped" --once >/dev/null 2>&1
}

agent() {                          # agent <车号> stop|start
  local c=$1 op=$2 ip="192.168.1.$((70 + $1))" u="car$1"
  local S="sshpass -p $PASS ssh -o StrictHostKeyChecking=no -o ConnectTimeout=4 $u@$ip"
  if [ "$op" = stop ]; then
    $S 'pkill -f "[d]istributed_car.launch"; sleep 0.3; pkill -f "[c]ar_agent"' </dev/null 2>/dev/null
  else
    $S "setsid bash ~/run_agent$c.sh </dev/null >/dev/null 2>&1 &" </dev/null 2>/dev/null
  fi
}

say "### 长距离体检: 被测 car$CAR, 对照 car$REF, 速度档 ${SPEED} cm/s"
say "1) 检查 OptiTrack 位姿…"
check_pose "$CAR" || die "car$CAR 的位姿没数据 —— Motive 在推流吗(natnet.launch.py 起了吗)?"
say "   位姿正常"

say "2) 停 agent…"
agent "$CAR" stop
agent "$REF" stop
trap 'say "6) 恢复 agent…"; agent "'"$CAR"'" start; agent "'"$REF"'" start' EXIT

for c in "$CAR" "$REF"; do
  log=/tmp/long_car${c}.log
  say "3) car$c 脉冲测试(约 70 s, 车会真跑起来)…"
  python3 tools/pulse.py "$c" "$log" \
    "FWD:${SPEED},0,0,12.0" "BACK:-${SPEED},0,0,12.0" \
    "LEFT:0,${SPEED},0,15.0" "RIGHT:0,-${SPEED},0,15.0" "LEFT2:0,${SPEED},0,15.0" \
    || die "pulse.py 跑失败(看上面的输出)"
  say "   日志 $log"
done

say "4) 报告"
for c in "$CAR" "$REF"; do
  say ""
  say "════════════ car$c ($([ "$c" = "$CAR" ] && echo 被测 || echo 对照)) ════════════"
  python3 tools/strafe_report.py "/tmp/long_car${c}.log"
done
say "完事。对照两车的「突跳次数」和「yaw 漂移 °/s」——被测车明显更大就是车的问题,"
say "不是标定问题(标定问题只会表现为稳定的 cm/m 漂移率)。"
