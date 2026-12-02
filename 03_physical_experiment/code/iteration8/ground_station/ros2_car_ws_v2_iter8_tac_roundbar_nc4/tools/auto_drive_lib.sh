#!/bin/bash
# auto_drive_lib.sh — 自动演示引擎(被 tools/auto_{shang,xia,zuo,you}.sh source)
#
# 干什么: 不用手按键盘 —— 自动「ENTER 上电 → 驶向某个方向键对应的目标组 → (可选)再驶向另一组」
#   → 结束时打印每台车的**起点/终点/终点误差**一览。固定起点终点, 全程零人工按键。
#
# 为什么要自动: 手按方向键会引入两个污染源 —— ① 按键时刻与"手离开键盘"的时刻都不可复现;
#   ② 实测尖峰里至少有一两次是操作时误碰/连按造成的(用户原话:"我感觉至少有一两个尖峰是我
#   按键盘导致的")。自动脚本把按键时刻钉死, 实验之间才有可比性。
#
# 关键机制(都是踩过坑才有的):
#   ① **一个常驻 DDS 发布者**(auto_drive.py)发完全部按键。每次新建 participant 都要重赔一遍
#      跨 Wi-Fi 的 SPDP 发现, 而那正是"按了 ↑ 但某台车没反应"的来源。
#   ② **逐车核对日志**后补发 —— 使能成功 = 该车 ~/logfile/carN.txt 在长(使能即 trunc 清空,
#      见 car_agent 的 setEnabled)。哪台没长就再发一遍 ENTER+方向键, 最多补 3 轮。
#   ③ hold 期间**周期性补发** ENTER 与方向键: 两者都是幂等的(goal_host 的 keyCb 里 ENTER 不
#      映射任何组; agent 的 setEnabled 在已使能时不会二次清空日志), 所以补发只有保险, 无副作用。
#
# ⚠ 本文件走**真机环境**(tools/_demo_env.sh: 域 0, 强制清 ROS_DOMAIN_ID)。
#   离线仿真请用 tools/sim_ab.sh(域 42), 两者绝不混用。
set -u

_LIB_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_demo_env.sh
source "$_LIB_DIR/_demo_env.sh"    # 域 0 + /usr/bin 优先的 python3 + rsh/IP_OF 助手

# ---- 键码(car_demo_common/keyboard.h) ----
declare -A KEYCODE=( [shang]=65 [xia]=66 [you]=67 [zuo]=68 )
declare -A KEYNAME=( [shang]='↑ 上' [xia]='↓ 下' [you]='→ 右' [zuo]='← 左' )
KEY_ENTER=10
KEY_STOP=127

die() { echo "✖ $*" >&2; exit 1; }

# 工作区里 goal_host.cpp 的目标表 —— 用来算"终点误差"。**不硬编码**, 从源头解析,
# 这样改了坐标表脚本自动跟着走(表是"用户(x,y)→程序(y,x)对换"存的, 但 carN.txt 里的
# pose_x/pose_y 记的也是程序坐标, 两边同一套 ⇒ 直接比, 不用换)。
goal_of() {   # $1=组名(shang/xia/zuo/you) $2=车号 -> 打印 "x y"
  local grp=$1 car=$2
  python3 - "$grp" "$car" "$_LIB_DIR/../src/ground_station/src/goal_host.cpp" <<'PY'
import re, sys
grp, car, path = sys.argv[1], int(sys.argv[2]), sys.argv[3]
names = {'shang': '上', 'xia': '下', 'zuo': '左', 'you': '右'}
pat = re.compile(r'/\*\s*' + names[grp] + r'\s*\*/\s*\{([^}]*)\}')
m = pat.search(open(path, encoding='utf-8').read())
if not m:
    sys.exit(1)
v = [float(x) for x in m.group(1).replace(',', ' ').split()]
print(v[2 * (car - 1)], v[2 * (car - 1) + 1])
PY
}

# 每台车的 carN.txt: 第一行与最后一行里的 pose_x pose_y(第 4/5 列)
start_end_of() {   # $1=车号 -> "x0 y0 x1 y1"
  rsh "$1" "awk 'NR==1{a=\$4; b=\$5} {c=\$4; d=\$5} END{print a,b,c,d}' ~/logfile/car$1.txt 2>/dev/null" 2>/dev/null
}

# 逐车核对: 使能成功的判据 = carN.txt 在**长**(不是"非空" —— 使能那一刻文件是 0 字节)。
# 并行跑, 六台一轮约 2 s。
_log_probe() {   # $1=车号 -> 写 /tmp/autodrive_probe_$1
  rsh "$1" "s0=\$(stat -c %s ~/logfile/car$1.txt 2>/dev/null || echo 0); sleep 1.5; \
            s1=\$(stat -c %s ~/logfile/car$1.txt 2>/dev/null || echo 0); echo \$s0 \$s1" \
    > "/tmp/autodrive_probe_$1" 2>/dev/null
}

alive_cars() {   # 打印"确认在记日志"的车号; 失败的进 /tmp/autodrive_dead
  local n
  rm -f /tmp/autodrive_probe_* /tmp/autodrive_dead
  for n in 1 2 3 4 5 6; do _log_probe "$n" & done
  wait
  : > /tmp/autodrive_dead
  local ok=""
  for n in 1 2 3 4 5 6; do
    local s0 s1
    read -r s0 s1 < "/tmp/autodrive_probe_$n" 2>/dev/null || { echo "$n" >> /tmp/autodrive_dead; continue; }
    if [ "${s1:-0}" -gt "${s0:-0}" ] 2>/dev/null && [ "${s1:-0}" -gt 0 ] 2>/dev/null; then
      ok="$ok $n"
    else
      echo "$n" >> /tmp/autodrive_dead
    fi
  done
  echo "$ok"
}

# ============================================================================
#  主引擎
# ============================================================================
# 用法(一般由 tools/auto_{shang,xia,zuo,you}.sh 调用):
#   auto_drive_run <第一段组> [--then <第二段组>] [--hold 秒] [--expect N]
#                              [--keep] [--wait-start 秒]
auto_drive_run() {
  local g1=${1:?缺少第一段目标组}; shift
  local g2="" hold=60 expect=12 keep=0 wait_start=5

  while [ $# -gt 0 ]; do
    case "$1" in
      --then)       g2=${2:?--then 后面要跟组名}; shift 2 ;;
      --hold)       hold=${2:?--hold 后面要跟秒数}; shift 2 ;;
      --expect)     expect=${2:?--expect 后面要跟订阅端数}; shift 2 ;;
      --wait-start) wait_start=${2:?}; shift 2 ;;
      --keep)       keep=1; shift ;;
      -h|--help)    echo "用法: $0 <shang|xia|zuo|you> [--then <组>] [--hold 秒] [--expect N] [--keep]"; return 0 ;;
      *)            die "无法识别的参数: $1" ;;
    esac
  done
  [ -n "${KEYCODE[$g1]:-}" ] || die "未知目标组 '$g1'(可用: shang 上 / xia 下 / zuo 左 / you 右)"
  [ -z "$g2" ] || [ -n "${KEYCODE[$g2]:-}" ] || die "未知目标组 '$g2'"

  # ---- 安全须知(每次都打, 别删) ----
  cat <<EOF
================================================================================
 自动演示: ENTER 上电 → 驶向【${KEYNAME[$g1]}】$( [ -n "$g2" ] && echo " → 再驶向【${KEYNAME[$g2]}】" )
   每组停留 ${hold} s(按 Limit=0.07 m/s, 场地对角 ~5 m ⇒ 约 70 s; 不够就 --hold 调大)
   ⚠ 场地必须清空、六车摆在你这个实验约定的起点上、急停手段在手边
   ⚠ 中途 Ctrl-C: 会立刻发 BACKSPACE 停车(不会留下乱跑的车)
================================================================================
EOF

  # ---- 起常驻按键进程 ----
  local FIFO PID
  FIFO=$(mktemp -u /tmp/autodrive_fifo.XXXXXX)
  mkfifo "$FIFO"
  python3 "$_LIB_DIR/auto_drive.py" --expect "$expect" < "$FIFO" &
  PID=$!
  exec 3> "$FIFO"                       # 保持写端打开(否则 python 读到 EOF 就退了)
  rm -f "$FIFO"

  _cleanup() {
    echo
    echo "→ 收尾: 发 BACKSPACE 停车 …"
    printf '%s 1.5\n' "$KEY_STOP" >&3 2>/dev/null || true
    sleep 2
    printf 'quit\n' >&3 2>/dev/null || true
    exec 3>&- 2>/dev/null || true
    kill "$PID" 2>/dev/null || true
  }
  trap '_cleanup; exit 130' INT TERM

  key() { printf '%s %s\n' "$1" "$2" >&3; sleep "$2"; }   # 阻塞到发完

  # ---- ① ENTER 上电 ----
  echo "① ENTER 上电(连发 1.5 s)…"
  key "$KEY_ENTER" 1.5

  # ---- ② 第一段方向键 + 逐车核对 ----
  echo "② 选【${KEYNAME[$g1]}】组(连发 2 s)…"
  key "${KEYCODE[$g1]}" 2.0

  echo "③ 逐车核对(看各车 ~/logfile/carN.txt 有没有在长)…"
  sleep "$wait_start"
  local attempt ok dead
  for attempt in 1 2 3; do
    ok=$(alive_cars)
    dead=$(tr '\n' ' ' < /tmp/autodrive_dead)
    echo "   第 $attempt 轮: 在记日志的车 =${ok:- （无）};未使能 =${dead:- （无）}"
    [ -z "$dead" ] && break
    echo "   → 对未使能的车补发 ENTER + ${KEYNAME[$g1]}(整队重发, 幂等)…"
    key "$KEY_ENTER" 1.0
    key "${KEYCODE[$g1]}" 1.5
    sleep 4
  done
  if [ -n "$(tr -d ' \n' < /tmp/autodrive_dead)" ]; then
    echo "   ⚠⚠ 补发 3 轮后这些车仍然没在记日志: $(tr '\n' ' ' < /tmp/autodrive_dead)"
    echo "      常见原因: 车端 agent 没起 / natnet 没在发该车刚体 / 该车没被笔跟踪"
    echo "      (排查树见 README「按键车不动的排查树」)。本次继续跑, 但结果不可信。"
  fi

  # ---- ④ 停留(期间周期性补发, 两类键都幂等) ----
  # 为什么补发: ① 一整条按键可能在某一台车上丢(Wi-Fi + DDS 发现滞后的老毛病); ② 某台车
  # 可能晚一步才被 natnet 解算出来。补发 ENTER 不会二次清空日志(setEnabled 有 !kb_rev_flag_
  # 门), 补发方向键只是让 goal_host 再广播一次同一组 —— 两者都幂等, 只赚不赔。
  local t=0
  while [ "$t" -lt "$hold" ]; do
    sleep 10; t=$((t + 10))
    if [ "$t" -ge "$hold" ]; then break; fi
    printf '   · 已停留 %s/%s s, 补发一次 ENTER + %s\n' "$t" "$hold" "${KEYNAME[$g1]}"
    key "$KEY_ENTER" 0.5
    key "${KEYCODE[$g1]}" 0.5
  done

  # ---- ⑤ 第二段(可选) ----
  if [ -n "$g2" ]; then
    echo "⑤ 切到【${KEYNAME[$g2]}】组(连发 2 s)…"
    key "${KEYCODE[$g2]}" 2.0
    sleep 4
    local ok2
    ok2=$(alive_cars)
    echo "   在记日志的车 =${ok2:- （无）}"
    local t2=0
    while [ "$t2" -lt "$hold" ]; do
      sleep 10; t2=$((t2 + 10))
      if [ "$t2" -ge "$hold" ]; then break; fi
      printf '   · 已停留 %s/%s s, 补发一次 ENTER + %s\n' "$t2" "$hold" "${KEYNAME[$g2]}"
      key "$KEY_ENTER" 0.5
      key "${KEYCODE[$g2]}" 0.5
    done
    _final_group=$g2
  else
    _final_group=$g1
  fi

  # ---- ⑥ 停车 ----
  if [ "$keep" = 1 ]; then
    echo "⑥ --keep: 不发 BACKSPACE, 六车保持使能停在终点(按 Ctrl-C 或后续脚本停车)"
  else
    echo "⑥ BACKSPACE 停车(六车停在终点)"
    key "$KEY_STOP" 1.5
  fi
  sleep 1
  printf 'quit\n' >&3; exec 3>&-; wait "$PID" 2>/dev/null
  trap - INT TERM

  # ---- ⑦ 起点/终点一览 ----
  _summary "$_final_group"
}

# ---------------------------------------------------------------------------
# 起点/终点一览: 直接读车端 carN.txt 的**第一行与最后一行**(第 4/5 列是 pose_x pose_y)。
# 为什么不读地面站记录器: 记录器有孤儿进程混写同一文件的坑(见 README), 而车端文件
# 一次实验一份(使能即 trunc) ⇒ 首行就是起点、末行就是终点, 天然对应。
# 没使能成功的车文件是空的 ⇒ 这里会显示"无数据", 正好和上面的核对对上。
_summary() {
  local grp=$1
  echo
  echo "=== 起点 → 终点(世界系 m; 目标 = goal_host.cpp 的【${KEYNAME[$grp]}】组) ==="
  printf '  %-6s %-22s %-22s %-22s %s\n' 车 起点 终点 目标 终点误差
  local n a b c d tx ty x0 y0 x1 y1 err
  for n in 1 2 3 4 5 6; do
    read -r x0 y0 x1 y1 < <(start_end_of "$n")
    if [ -z "${x1:-}" ]; then
      printf '  car%-3s %s\n' "$n" "无数据(该车未使能成功 —— 见上面的核对结果)"
      continue
    fi
    tx=$(goal_of "$grp" "$n" | cut -d' ' -f1)
    ty=$(goal_of "$grp" "$n" | cut -d' ' -f2)
    err=$(awk -v a="$x1" -v b="$y1" -v c="$tx" -v d="$ty" \
          'BEGIN{printf "%.3f", sqrt((a-c)^2+(b-d)^2)}')
    printf '  car%-3s (%7.3f,%7.3f)     (%7.3f,%7.3f)     (%7.3f,%7.3f)     %s m\n' \
           "$n" "$x0" "$y0" "$x1" "$y1" "$tx" "$ty" "$err"
  done
  echo
  echo "  · 六车的终点就是这次实验的**固定终点**; 起点由你摆放决定(脚本读的是实际值)"
  echo "  · 收集数据: bash ~/桌面/小车修改/exp.sh 6 --iter8 --tac --stable --collect <标签>"
}
