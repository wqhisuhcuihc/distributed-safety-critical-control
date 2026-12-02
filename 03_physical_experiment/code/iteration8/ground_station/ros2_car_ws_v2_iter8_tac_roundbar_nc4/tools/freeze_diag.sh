#!/bin/bash
# freeze_diag.sh — 六车"按了键没反应/某台不动"时, 一眼判定每台卡在哪一步。
#
# 用话题速率 + 日志末行 k 判定(在地面站跑, 零运动风险, 不需要停任何东西)。
# 2026-09-14 实测的四种状态(uk 用"4 s 内数到几条"测):
#   未使能(按过 BACKSPACE / 还没按 ↑): uk=0, 采样=0, 日志不再长   —— 正常, 按 ↑ 即可开跑
#   使能后正常跑:                      uk 平均 ≈75 Hz(每轮 6 条/100 ms), 采样 ≈200 Hz, 日志持续长
#      (细看: 轮内 k=-1 段 uk=0、采样 200 Hz; k=0 段 uk 就是 200 Hz —— 所以整体 ≈75 Hz)
#   卡在 k=0 (等邻居 uk[0]):           uk ≈200 Hz, 采样 ≈200 Hz, 日志停   —— 这一段原版本来就每拍重发
#   卡在 k>=1 (等邻居 uk[k]):          ？？日志停 + uk=0 ⇒ 原版的永久死锁
#   带"停滞重发"补丁(2026-09-13 起)后, k>=1 的卡死会自愈: 该车 uk 变成 ≈20 Hz 且 z 在 0 与 k 交替。
#
# 恢复: 卡住只能**整队重启**六台 agent(单独重启一台救不回来 —— 它要等卡住的五台重新发采样,
#       而卡住的车在 k>=1 时不再发采样):
#         bash tools/car_side_ctl.sh stop-agents; sleep 2; bash tools/car_side_ctl.sh start-agents
#
# 用法: bash tools/freeze_diag.sh            (本机已 source 过 _demo_env.sh 的环境)
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck source=/dev/null
source "$HERE/_demo_env.sh"
# 速率用"数 4 秒内收到几条"来测 —— 比 `ros2 topic hz` 稳:
#   实测 hz 在高频话题上会一条 "average rate" 都不打印(2026-09-14 在 /syx_car_N/pose_stamped
#   上踩到: hz 什么都打不出来, 而同一话题 echo 5 s 收到 1836 条 = 367 Hz, 帧时间戳也是实时的)。
count() { timeout 4 stdbuf -oL ros2 topic echo "$1" 2>/dev/null | grep -c "$2"; }
for n in 1 2 3 4 5 6; do
  u=$(count "/uk_message$n" '^position:')   # Pose(步长改造版): 每条一段 position:
  s=$(count "/Samples_Car$n" 'position:')   # Pose: 每条一段 position:
  last=$(rsh "$n" "tail -1 ~/logfile/car$n.txt 2>/dev/null | awk '{print \$1\" \"\$2\" \"\$3}'")
  printf "car%d  uk=%-9s 采样=%-9s 日志末行(k ux uy)=%s\n" "$n" \
    "$(awk -v c="$u" 'BEGIN{printf "%.0f Hz", c/4}')" \
    "$(awk -v c="$s" 'BEGIN{printf "%.0f Hz", c/4}')" "$last"
done
echo "--- /Car/key 订阅端数(6=只剩 agent; 12=agent+地面站键盘/桥都在) ---"
ros2 topic info /Car/key 2>/dev/null | sed 's/^/  /'
