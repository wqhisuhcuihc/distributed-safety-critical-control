#!/bin/bash
# stop_demo.sh — 停止实验与数据记录(地面站执行)
#
# 用法:
#   bash tools/stop_demo.sh          # 只停地面站(记录器+goal_host+键盘+launch;车端不动)
#   bash tools/stop_demo.sh all      # 全部停(再加: 地面 natnet + 两车 agent)
#   bash tools/stop_demo.sh backup   # 先备份数据再停(推荐: 记录器重启会 trunc 覆盖!)
#
# 注意:
#   * 括号写法 [r]ecord_pose[s] 是防自杀关键(避免 pkill 匹配到执行本命令的 shell)。
#   * BACKSPACE 只让车停,不停记录 —— 停记录只能杀进程(见下)。
#   * 若只想车停但继续录: 在键盘终端按 BACKSPACE 即可,不用跑本脚本。
#   * 重启演示前数据文件会被覆盖,重要数据先备份(本脚本 backup 参数替你做了)。
set -u
TS=$(date +%m%d_%H%M)
BK=~/logfile/backup_$TS
STOP_ALL=${1:-}

# 备份模式: 把当前数据文件拷走(记录器仍活着,备份完继续走停止流程)
if [ "$STOP_ALL" = "backup" ]; then
  mkdir -p "$BK"
  for f in car_poses_wide.txt record_vsafe.txt; do
    [ -f ~/logfile/$f ] && cp ~/logfile/$f "$BK/" && echo "已备份 $f -> $BK/"
  done
  STOP_ALL=""
fi

echo "--- 停地面站记录器/演示栈 ---"
pkill -f "[r]ecord_pose[s]";  echo "record_poses  已停"
pkill -f "[r]ecord_vsafe[s]"; echo "record_vsafes 已停"
pkill -f "[g]oal_hos[t]";     echo "goal_host     已停"
pkill -f "[k]eyboard";        echo "keyboard      已停(终端窗口可关)"
pkill -f "[d]istributed_demo.launch"; echo "launch        已停"
sleep 1

if [ "$STOP_ALL" = "all" ]; then
  echo "--- 停地面位姿发布 ---"
  pkill -f "[n]atnet_node"; echo "natnet 已停"
  echo "--- 停六车 agent(桥可留,watchdog 自动清零)---"
  DIR=$(cd "$(dirname "$0")" && pwd)
  bash "$DIR/car_side_ctl.sh" stop-agents
fi
echo "--- 收尾完成 ---"
echo "本机数据仍在 ~/logfile/(下次启动记录器会覆盖,如需保留先 cp)"
echo "车端迭代日志: carN@192.168.1.7N:/home/carN/logfile/carN.txt (N=1..6,重启 agent 会覆盖)"
