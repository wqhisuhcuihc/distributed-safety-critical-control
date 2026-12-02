#!/bin/bash
# ============================================================================
# _kb_common.sh — 六车键盘直驱测试的公共实现(不单独运行,由 kb_carN.sh source)
#
# 功能与之前的 keyboard_drive 完全一致: 方向键直驱该车(体坐标系 +x 前进 / +y 左移),
# +/- 调速档, 空格清零, . / , 原地转(本批底盘 vw 无反应属正常), BACKSPACE 急停,
# 松键 0.5 s 死手自动清零。
#
# 每个 kb_carN.sh 只提供本车事实(CAR / IP / USER / MIRROR_Y / SKEW_DEG),其余逻辑都在这里:
#   1) 本机环境: ROS2 + 本工作区 + ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET(跨机 DDS 必须)
#   2) 车端预检: 串口桥在不在(不在就按 run_bridgeN.sh 起,必须普通用户非 root)、串口开没开
#   3) 停该车 agent —— 直驱与 agent 会同时写 /carN_vsafe,指令会互相打架;
#      脚本退出时自动把 agent 恢复(re)启动
#   4) 等本机看到 /carN_vsafe 有车端订阅者(证明 DDS 真连通,避免"按了没反应"的误判)
#   5) 前台启动 keyboard_drive(本终端按方向键,车就动)
#
# 用法: bash kb_carN.sh [速度档 cm/s, 默认 20] [--dry-run]
#   --dry-run: 只做 1)~4) 预检并打印将要执行的命令, 不启动键盘节点(车不会动)
# ============================================================================
set -u

PASS="${TAC_CAR_PASSWORD:?Set TAC_CAR_PASSWORD before running this script}"
WS="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SSH="sshpass -p $PASS ssh -o StrictHostKeyChecking=no -o ConnectTimeout=4 $USER@$IP"
AGENT_WAS_RUNNING=0

say() { printf '%s\n' "$*"; }
die() { printf '❌ %s\n' "$*" >&2; exit 1; }

kb_env() {
  local missing=0
  [ -f /opt/ros/jazzy/setup.bash ] || die "找不到 /opt/ros/jazzy/setup.bash"
  [ -f "$WS/install/setup.bash" ] || die "找不到 $WS/install/setup.bash(先 colcon build)"
  unset VIRTUAL_ENV 2>/dev/null || true
  export PATH="/usr/bin:$PATH"
  set +u                        # ROS 的 setup.bash 引用了未定义变量,与 set -u 不兼容
  source /opt/ros/jazzy/setup.bash
  source "$WS/install/setup.bash"
  set -u
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
  # 本机要不要有 ground_station 包(键盘节点就在里面)
  ros2 pkg prefix ground_station </dev/null >/dev/null 2>&1 || missing=1
  [ "$missing" = 1 ] && die "本工作区里没有 ground_station 包 —— 确认 $WS 是对的(安装/编译过)"
  return 0
}

kb_check_car() {
  $SSH true </dev/null 2>/dev/null || die "连不上 car$CAR($USER@$IP);检查网线/电源/网段 192.168.1.x"
  say "车端连通: $USER@$IP"
}

kb_bridge_check() {
  local st
  st=$($SSH 'pgrep -f "[c]hassis_bridge" >/dev/null && echo RUN || echo STOP' </dev/null 2>/dev/null)
  if [ "$st" != RUN ]; then
    say "车端桥(chassis_bridge)未运行 → 启动 ~/run_bridge$CAR.sh(用户 $USER,非 root)"
    $SSH "setsid bash ~/run_bridge$CAR.sh </dev/null >/dev/null 2>&1 &" </dev/null 2>/dev/null
    sleep 3
    st=$($SSH 'pgrep -f "[c]hassis_bridge" >/dev/null && echo RUN || echo STOP' </dev/null 2>/dev/null)
    [ "$st" = RUN ] || die "桥启动失败: 看 $USER@$IP:~/logfile/bridge$CAR.log"
  fi
  say "车端桥: 运行中"
  if $SSH "tail -n 30 ~/logfile/bridge$CAR.log 2>/dev/null | grep -q 'opened'" </dev/null 2>/dev/null; then
    say "串口: /dev/ttyUSB0 已打开"
  else
    say "⚠ 桥日志里没看到 'opened' —— 检查串口线/底盘电源(车多半不会动)"
  fi
}

kb_stop_agent() {
  if $SSH 'pgrep -f "[c]ar_agent|[d]istributed_car.launch" >/dev/null' </dev/null 2>/dev/null; then
    AGENT_WAS_RUNNING=1
    say "停 car$CAR 的 agent(直驱期间它不能再写 /car${CAR}_vsafe)"
    $SSH 'pkill -f "[d]istributed_car.launch"; sleep 0.3; pkill -f "[c]ar_agent"' </dev/null 2>/dev/null
    sleep 1
    $SSH 'pgrep -f "[c]ar_agent|[d]istributed_car.launch" >/dev/null' </dev/null 2>/dev/null \
      && say "⚠ agent 还活着,若车不动请看 /car${CAR}_vsafe 是否两条发布者"
  else
    say "car$CAR 的 agent 本来就没在跑"
  fi
}

kb_restore() {
  if [ "$AGENT_WAS_RUNNING" = 1 ]; then
    AGENT_WAS_RUNNING=0          # 幂等: INT/TERM/EXIT 多个钩子只恢复一次
    say "恢复 car$CAR 的 agent(未按 ENTER 前它只发零,车不会动)"
    $SSH "setsid bash ~/run_agent$CAR.sh </dev/null >/dev/null 2>&1 &" </dev/null 2>/dev/null
    sleep 1
    say "  agent 日志: 车端 ~/logfile/agent$CAR.log"
  fi
}

kb_wait_sub() {
  local t
  for t in $(seq 1 12); do
    if ros2 topic info "/car${CAR}_vsafe" </dev/null 2>/dev/null | grep -q 'Subscription count: [1-9]'; then
      say "DDS 已连通: /car${CAR}_vsafe 有车端订阅者"
      return 0
    fi
    sleep 1
  done
  say "⚠ 12 s 内没等到 /car${CAR}_vsafe 的车端订阅者 —— 车多半不会动(查桥/网络/DDS)"
  return 1
}

kb_banner() {
  say "============================================================"
  say "car$CAR 键盘直驱测试   (远端 $USER@$IP)"
  if [ "$MIRROR_Y" = "-1.0" ]; then
    say "底盘: 镜像(car3/car4/car5)—— 已设 mirror_y=-1,按 ← 车走自己的左边"
  else
    say "底盘: 正常(car1/car2/car6)"
  fi
  case "${SKEW_DEG:-0.0}" in
    0|0.0|0.00|"")
      say "两轴正交: 不补偿(skew_deg=0)" ;;
    *)
      say "⚠ 两轴不正交补偿: skew_deg=$SKEW_DEG°(按 ←/→ 时自动扣掉前后串扰分量)" ;;
  esac
  say "操作:"
  say "  ↑ ↓ ← →   前 / 后 / 左 / 右    初始速度档 ${LEVEL_FMT} cm/s"
  say "  +  -      提速 / 降速(步 10,上限 100)"
  say "  空格      本车立刻清零          . ,   原地正/反转(本批底盘无反应=正常)"
  say "  ENTER     转发使能事件(按了没反应先按一下它)"
  say "  BACKSPACE 急停(本车清零 + 全员急停)   R  打印当前指令"
  say "安全: 松键 0.5 s 自动清零;Ctrl-C 退出(会自动恢复 car$CAR 的 agent)"
  say "============================================================"
}

kb_main() {
  LEVEL="${1:-20}"
  DRY=0
  [ "${2:-}" = "--dry-run" ] && DRY=1
  say "### car$CAR 键盘直驱测试"
  kb_env
  kb_check_car
  kb_bridge_check

  # 速度档必须是浮点字面量: 节点里该参数是 double,传 "20" 会以
  # InvalidParameterTypeException 直接崩(2026-09-12 实测),所以统一格式化成 20.0
  LEVEL_FMT=$(printf '%.2f' "$LEVEL" 2>/dev/null) || die "速度档必须是数字,例如 20 或 25.5"
  SKEW_FMT=$(printf '%.2f' "${SKEW_DEG:-0.0}" 2>/dev/null) || die "SKEW_DEG 必须是数字(度)"
  # 死手窗口 1 s(不能短于终端按键重复延迟, 否则按住方向键期间也会插零 → 车一冲一顿)
  DEADMAN_FMT=$(printf '%.2f' "${DEADMAN_S:-1.0}" 2>/dev/null) || die "DEADMAN_S 必须是数字(秒)"
  local cmd=(ros2 run ground_station keyboard_drive --ros-args
             -p "car_id:=$CAR" -p "linear_level:=$LEVEL_FMT"
             -p "mirror_x:=$MIRROR_X" -p "mirror_y:=$MIRROR_Y"
             -p "skew_deg:=$SKEW_FMT" -p "deadman_s:=$DEADMAN_FMT")
  if [ "$DRY" = 1 ]; then            # 纯预检: 不停 agent、不启动节点、车不会动
    say "[--dry-run] 将要执行: ${cmd[*]}"
    say "[--dry-run] 预检完成(该车 agent 未被停,车不会动)。"
    say "[--dry-run] 正式运行时脚本会先停该车 agent,退出时自动恢复。"
    return 0
  fi

  # 先挂恢复钩子(EXIT/INT/TERM 都恢复),再停 agent —— 中途出错/被 Ctrl-C/被 timeout 杀
  # 都不会留下"没有 agent"的车
  trap kb_restore EXIT INT TERM HUP
  kb_stop_agent
  kb_wait_sub || true
  kb_banner
  if [ -t 0 ]; then
    "${cmd[@]}"
  else
    say "当前 stdin 不是终端 → 用 gnome-terminal 弹窗运行,按键请到新窗口里按"
    gnome-terminal -- bash -c "$(printf '%q ' "${cmd[@]}"); echo 'keyboard_drive 已退出'; read -r -p '按回车关闭本窗口'"
    sleep 2
  fi
  say "keyboard_drive 退出,车已清零。"
}
