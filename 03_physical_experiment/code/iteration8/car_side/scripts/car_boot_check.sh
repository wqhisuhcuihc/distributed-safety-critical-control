#!/bin/bash
# ============================================================================
# car_boot_check.sh — 按完电源键之后跑这个: 确认车到底起来没有
#
# 用法(在地面站本机跑):
#   bash tools/car_boot_check.sh                # 查六台, 每台最多等 180 s
#   bash tools/car_boot_check.sh 2              # 只查 car2
#   bash tools/car_boot_check.sh 2 4 6          # 查这几台
#   bash tools/car_boot_check.sh --start        # 确认起来后, 顺手把 agent + 串口桥 拉起
#   bash tools/car_boot_check.sh 2 --start      # 只查 car2 并顺手拉起
#   bash tools/car_boot_check.sh --now          # 只看一眼现状, 不等
#   bash tools/car_boot_check.sh --timeout 300  # 改每台等待上限(秒), 默认 180
#
# 判定分四档, 一眼看出卡在哪一步:
#   ❌ 没上电/还没开机    网络 ping 都不通          → 电源键按了吗?
#   ⏳ 正在开机           能 ping 通, ssh 还没起      → 再等等, 它在开机
#   ⚠  已开机, 程序没起   ssh 通了, 但 agent/桥没跑  → 加 --start, 或跑 car_side_ctl.sh start-all
#   ✅ 完全就绪           agent + 桥 在跑, 串口也在  → 可以直接做实验
#
# 提示: 车端密码由脚本自动输入(sshpass), 您不用敲任何密码。
#       起来之后 DDS 发现还要 ~1 分钟, 那时再跑 car_side_ctl.sh status 才看得全。
# ============================================================================
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PASS="${TAC_CAR_PASSWORD:?Set TAC_CAR_PASSWORD before running this script}"
SUBNET=192.168.1
TIMEOUT=180
START=0
NOW=0
CARS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --start)   START=1; shift ;;
    --now)     NOW=1; shift ;;
    --timeout) TIMEOUT=${2:-}; [ -n "$TIMEOUT" ] || { echo "❌ --timeout 后面要给秒数"; exit 1; }; shift 2 ;;
    -h|--help) sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *[!0-9]*)  echo "❌ 不认识这个参数: $1(车号只能是数字, 比如: $0 2 4)"; exit 1 ;;
    *)         CARS+=("$1"); shift ;;
  esac
done
[ ${#CARS[@]} -gt 0 ] || CARS=(1 2 3 4 5 6)

command -v sshpass >/dev/null 2>&1 || { echo "❌ 缺 sshpass: sudo apt install sshpass"; exit 1; }

ip_of()  { echo "$SUBNET.$((70+$1))"; }
online() { ping -c1 -W1 "$(ip_of "$1")" >/dev/null 2>&1; }
ssh_q()  { sshpass -p "$PASS" ssh -o StrictHostKeyChecking=no -o ConnectTimeout=6 \
             "car$1@$(ip_of "$1")" "$2" </dev/null 2>/dev/null; }

# 一次问清车端三件事: agent 在跑? 桥在跑? 串口在?  → 输出 "a b s" 三个 0/1
probe() {
  local out
  out=$(ssh_q "$1" 'a=0; b=0; s=0
    pgrep -cf "[c]ar_agent"      >/dev/null 2>&1 && a=1
    pgrep -cf "[c]hassis_bridge" >/dev/null 2>&1 && b=1
    [ -e /dev/ttyUSB0 ] && s=1
    echo "$a $b $s"')
  [ -n "$out" ] || return 1
  echo "$out"
}

ready_list=""; warn_list=""; down_list=""; slow_list=""

for N in "${CARS[@]}"; do
  t0=$(date +%s)
  net_s=""; ssh_s=""; shown=0

  # ---- 等它上电、等 ssh 起来(只要 ssh 一通就立刻往下走) ----
  while :; do
    if [ -z "$ssh_s" ]; then
      if online "$N"; then
        [ -n "$net_s" ] || net_s=$(( $(date +%s) - t0 ))
        ssh_q "$N" true && ssh_s=$(( $(date +%s) - t0 ))
      fi
    fi
    [ -n "$ssh_s" ] && break
    [ "$NOW" = 1 ] && break
    el=$(( $(date +%s) - t0 ))
    [ "$el" -ge "$TIMEOUT" ] && break
    if [ -t 1 ]; then
      printf '\r  car%d ⏳ 等待上电 %3d s (网络: %s)      ' "$N" "$el" "${net_s:+通了 ${net_s}s}"
      shown=1
    elif [ $(( el % 15 )) -lt 3 ] && [ "$el" -gt 0 ]; then
      echo "  car$N ⏳ 等待上电 ${el} s…"
    fi
    sleep 3
  done
  [ "$shown" = 1 ] && printf '\r%*s\r' 60 ''

  # ---- 判档 ----
  if [ -z "$net_s" ]; then
    echo "car$N  ❌ 没上电 / 还没开机(网络不通) —— 电源键按了吗? 或者 WiFi 没连上"
    down_list="$down_list $N"
    continue
  fi
  if [ -z "$ssh_s" ]; then
    echo "car$N  ⏳ 网络通了(${net_s} s)但 ssh 一直没起来 —— 等了 ${TIMEOUT} s。再等一会儿重跑本脚本"
    slow_list="$slow_list $N"
    continue
  fi

  p=$(probe "$N") || p="0 0 0"; read -r a b s <<<"$p"

  # ---- --start: 程序没起就顺手拉起 ----
  if [ "$START" = 1 ] && { [ "$a" = 0 ] || [ "$b" = 0 ]; }; then
    bash "$HERE/car_side_ctl.sh" start-all "$N" >/dev/null 2>&1
    sleep 3
    p=$(probe "$N") || p="0 0 0"; read -r a b s <<<"$p"
  fi

  say_a=$([ "$a" = 1 ] && echo "agent 运行" || echo "agent 没跑")
  say_b=$([ "$b" = 1 ] && echo "桥 运行"   || echo "桥 没跑")
  say_s=$([ "$s" = 1 ] && echo "串口在"    || echo "串口不在")

  # 本来就在线的别报"网络 0 s", 那读着别扭; 只报真等过的
  if [ "$net_s" -le 1 ] && [ "$ssh_s" -le 1 ]; then
    when="本来就在线"
  else
    when="开机耗时: 网络 ${net_s} s / ssh 可用 ${ssh_s} s"
  fi

  if [ "$a" = 1 ] && [ "$b" = 1 ]; then
    echo "car$N  ✅ 已开机并就绪($when): $say_a, $say_b, $say_s"
    ready_list="$ready_list $N"
  else
    echo "car$N  ⚠  已开机但程序没起($when): $say_a, $say_b, $say_s"
    echo "        拉起: bash tools/car_side_ctl.sh start-all $N      (或本脚本加 --start)"
    warn_list="$warn_list $N"
  fi
done

# ---- 汇总 ----
echo
echo "──────── 汇总 ────────"
[ -n "$ready_list" ] && echo "✅ 就绪:        ${ready_list# }"
[ -n "$warn_list"  ] && echo "⚠  已开机待拉起: ${warn_list# }"
[ -n "$slow_list"  ] && echo "⏳ ssh 还没起来:  ${slow_list# }"
[ -n "$down_list"  ] && echo "❌ 没开机:      ${down_list# }"
if [ -n "$ready_list" ] && [ -z "$warn_list$slow_list$down_list" ]; then
  echo "全齐了。等约 1 分钟(DDS 发现), 再跑: bash tools/car_side_ctl.sh status"
fi
