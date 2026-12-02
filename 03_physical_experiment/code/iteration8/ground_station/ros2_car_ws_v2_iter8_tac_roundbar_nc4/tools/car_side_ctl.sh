#!/bin/bash
# car_side_ctl.sh — 六台车车端进程统一管控(在地面站执行)
#
# 用法:
#   bash tools/car_side_ctl.sh status         # 看六台车 agent/桥 运行状态
#   bash tools/car_side_ctl.sh start-agents   # 启动六台车 agent(演示前)
#   bash tools/car_side_ctl.sh stop-agents    # 停止六台车 agent
#   bash tools/car_side_ctl.sh start-bridges  # 启动六台车串口桥(常驻, 一般不用重复起)
#   bash tools/car_side_ctl.sh stop-bridges   # 停止六台车串口桥
#   bash tools/car_side_ctl.sh restart-bridges # ★停+起+验证串口已打开(把桥的"使能闸门"复位开)
#   bash tools/car_side_ctl.sh start-all      # agent + 桥 全起
#   bash tools/car_side_ctl.sh stop-all       # 全停
#
# ★ 为什么要 restart-bridges(2026-09-15 定位):
#   chassis_bridge 有自己的使能闸门 kb_rev_flag_(初值 true;**只被 ENTER=10 打开**,
#   BACKSPACE=127 关掉,↑ 不管用),而且**一行日志都不打**。它就是"某台车一开始不动、
#   过一两分钟(用户补按一次 ENTER)又自己好了"的原因 —— agent 那边一切正常,只有底盘
#   收不到东西。这个闸门没有任何观测手段 ⇒ 只能**靠重启把它复位成初值(开)**。
#   start-bridges 对"已在跑"的桥是跳过的(跳过),所以它复位不了闸门;要复位必须用本条。
#
# 上面任何一条后面都可以跟车号, 只弄那几台(不写 = 六台全弄):
#   bash tools/car_side_ctl.sh status 2 4     # 只看 car2 car4
#   bash tools/car_side_ctl.sh start-all 2    # 只拉 car2
#
# 说明:
#   * 车端脚本已就位: carN@192.168.1.7N 上 ~/run_agentN.sh、~/run_bridgeN.sh。
#   * agent 日志: 车上 ~/logfile/agentN.log; 桥日志: 车上 ~/logfile/bridgeN.log。
#   * 密码由 SSHPASS 环境变量提供(需要 sshpass)。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"
ACTION=${1:-status}; shift || true
CARS="$*"                          # 命令后面跟的车号; 不写 = 六台全弄
[ -n "$CARS" ] || CARS="1 2 3 4 5 6"

IP_OF() { echo "192.168.1.$((70+$1))"; }

run_on_car() {  # $1=车号 $2=远程命令
  local N=$1 cmd=$2
  timeout 30 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
    "car$N@$(IP_OF $N)" "$cmd" 2>/dev/null
}

car_up() { ping -c1 -W1 "$(IP_OF $1)" >/dev/null 2>&1; }   # 机器开机了没

proc_running() {  # $1=车号 $2=进程模式 → 输出 1/0
  local n
  n=$(run_on_car "$1" "pgrep -cf \"$2\" 2>/dev/null; true")
  [ "${n:-0}" -gt 0 ] 2>/dev/null && echo 1 || echo 0
}

# 车端复位脚本: 停旧桥 → 等它放掉 /dev/ttyUSB0 → 清空桥日志 → 起新桥 → 等日志里出现
# "Serial port ... opened"(桥二进制自己打的唯一一条可判定启动成功的日志) → 回显 OPENED/FAILED
bridge_restart_cmd() {  # $1=车号
  cat <<REMOTE
pkill -f '[c]hassis_bridge'
i=0; while [ \$i -lt 40 ] && pgrep -f '[c]hassis_bridge' >/dev/null; do sleep 0.2; i=\$((i+1)); done
: > ~/logfile/bridge$1.log
setsid bash ~/run_bridge$1.sh </dev/null >/dev/null 2>&1 &
i=0; while [ \$i -lt 40 ] && ! grep -q 'Serial port' ~/logfile/bridge$1.log 2>/dev/null; do sleep 0.25; i=\$((i+1)); done
if grep -q 'Serial port' ~/logfile/bridge$1.log 2>/dev/null; then
  echo OPENED
else
  echo FAILED; tail -2 ~/logfile/bridge$1.log 2>/dev/null
fi
REMOTE
}

restart_bridge_one() {  # $1=车号 → 打印一行结论; 成功返回 0
  local N=$1 log="logfile/bridge$1.log" att out
  for att in 1 2 3; do
    out=$(run_on_car "$N" "$(bridge_restart_cmd "$N")" 2>/dev/null)
    case "$out" in
      *OPENED*)
        if [ "$att" = 1 ]; then
          printf 'car%d 桥已复位(串口 /dev/ttyUSB0 已打开 ✓,闸门=开)\n' "$N"
        else
          printf 'car%d 桥已复位 ✓(第 %d 次才打开,前几次是 tty 没放干净)\n' "$N" "$att"
        fi
        return 0 ;;
    esac
    sleep 0.5
  done
  printf 'car%d ✗ 三次都没打开串口 —— 这车现在**不会动**\n' "$N"
  run_on_car "$N" "tail -3 ~/$log" 2>/dev/null | sed 's/^/      /'
  return 1
}

case "$ACTION" in
  status)
    echo "车号   agent   桥      agent日志"
    for N in $CARS; do
      if ! car_up $N; then printf "car%d   不在线(没开机? 或网络没通)\n" "$N"; continue; fi
      a=$(proc_running $N "[c]ar_agent"); b=$(proc_running $N "[c]hassis_bridge")
      sz=$(run_on_car $N "ls -la ~/logfile/agent$N.log 2>/dev/null | awk '{print \$5}'")
      [ "$a" = 1 ] && a=运行 || a=停
      [ "$b" = 1 ] && b=运行 || b=停
      printf "car%d   %-6s  %-5s  %s\n" "$N" "$a" "$b" "${sz:-无}"
    done
    ;;
  start-agents|start-all)
    for N in $CARS; do
      # 开机后一键拉起: 不在线的说清楚, 已在运行的跳过(免得两个 agent 抢同一个话题)
      car_up $N || { echo "car$N 不在线 —— 先按一下它的电源键, 起来后再跑 start-all"; continue; }
      if [ "$(proc_running $N "[c]ar_agent")" = 1 ]; then echo "car$N agent 已在运行, 跳过"; continue; fi
      run_on_car $N "setsid bash ~/run_agent$N.sh </dev/null >/dev/null 2>&1 & sleep 0.3; echo started" >/dev/null
      echo "car$N agent 已启动"
    done
    [ "$ACTION" = start-all ] && exec bash "$0" start-bridges $CARS
    ;;
  stop-agents|stop-all)
    for N in $CARS; do
      run_on_car $N 'pkill -f "[d]istributed_car.launch"; pkill -f "[c]ar_agent"' >/dev/null
      echo "car$N agent 已停"
    done
    [ "$ACTION" = stop-all ] && exec bash "$0" stop-bridges $CARS
    ;;
  start-bridges)
    for N in $CARS; do
      car_up $N || { echo "car$N 不在线 —— 跳过"; continue; }
      if [ "$(proc_running $N "[c]hassis_bridge")" = 1 ]; then echo "car$N 桥已在运行, 跳过"; continue; fi
      run_on_car $N "setsid bash ~/run_bridge$N.sh </dev/null >/dev/null 2>&1 & sleep 0.3; echo started" >/dev/null
      echo "car$N 桥已启动"
    done
    ;;
  stop-bridges)
    for N in $CARS; do
      run_on_car $N 'pkill -f "[c]hassis_bridge"' >/dev/null
      echo "car$N 桥已停(下次演示记得重起)"
    done
    ;;
  restart-bridges)
    echo "逐台复位串口桥: 停旧桥 → 等它放掉 /dev/ttyUSB0 → 起新桥(闸门初值=开) → 确认串口真打开了"
    TMPD=$(mktemp -d)
    for N in $CARS; do
      car_up $N || { printf 'car%d 不在线 —— 跳过\n' "$N"; continue; }
      ( restart_bridge_one "$N" > "$TMPD/$N.out" 2>&1 ) &
    done
    wait
    BAD=''
    for N in $CARS; do
      [ -f "$TMPD/$N.out" ] || continue
      cat "$TMPD/$N.out"
      grep -q '✓' "$TMPD/$N.out" || BAD="$BAD $N"
    done
    rm -rf "$TMPD"
    if [ -n "$BAD" ]; then
      echo "  ✗ 这些车的桥没起来:$BAD"
      echo "    没有桥 = 那台车永远不动。先修好再继续(重跑本条命令;还不行就上车看 ~/logfile/bridgeN.log)。"
      exit 1
    fi
    ;;
  *)
    echo "未知参数: $ACTION"; grep "^#" "$0" | head -22; exit 1;;
esac
