#!/bin/bash
# ============================================================================
# car_shutdown_check.sh — 确认车关掉没有(收工前用)
#
# 用法(在地面站本机跑):
#   bash tools/car_shutdown_check.sh              # 查六台是不是都关机了
#   bash tools/car_shutdown_check.sh 2            # 只查 car2 关了没
#   bash tools/car_shutdown_check.sh 2 4          # 查这两台
#   bash tools/car_shutdown_check.sh --wait       # 盯着看, 直到全关掉(发完关机指令后用)
#   bash tools/car_shutdown_check.sh --wait 2     # 盯着 car2 直到它关掉
#   bash tools/car_shutdown_check.sh --timeout 180   # --wait 的等待上限秒数(默认 120)
#
# 判定:
#   ✅ 已关机      ping 不通, 而且网卡也不应答 ARP
#   ❌ 还开着      ssh 能进(并报告 agent / 桥 还在不在跑)
#   ⚠  开着没起完  ping 通但 ssh 不通(正在开机或正在关机的中间态)
#   ⚠  说不准      ping 不通但网卡还应答 ARP, 或另一台车反而 ping 得通 → 过会儿再查
#
# 为什么不能只看 ping 一眼: 车关机和车的 WiFi 掉线, 从地面站看是一模一样的。
#   所以本脚本额外做两件事 ——
#     ① 先探地面站自己的网关 192.168.1.1: 连网关都不通 ⇒ 是您这台机器的网断了, 结论不可信;
#     ② 指定一台"旁观车"(不在本次名单里、且在线的车), 让它从另一条 WiFi 链路再 ping 一次:
#        两个独立视角都不通 ⇒ 基本可以认定是关机, 不是网络抖动。
#
# 耗时: 全查六台(且都已关机)约 20~30 s(每台要反复 ping 确认, 免得一次丢包误判成关机)。
# ============================================================================
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
PASS="${TAC_CAR_PASSWORD:?Set TAC_CAR_PASSWORD before running this script}"
SUBNET=192.168.1
GATEWAY="$SUBNET.1"
TIMEOUT=120
WAIT=0
CARS=()

while [ $# -gt 0 ]; do
  case "$1" in
    --wait)    WAIT=1; shift ;;
    --timeout) TIMEOUT=${2:-}; [ -n "$TIMEOUT" ] || { echo "❌ --timeout 后面要给秒数"; exit 1; }; shift 2 ;;
    -h|--help) sed -n '2,28p' "$0" | sed 's/^# \{0,1\}//'; exit 0 ;;
    *[!0-9]*)  echo "❌ 不认识这个参数: $1(车号只能是数字, 比如: $0 2)"; exit 1 ;;
    *)         CARS+=("$1"); shift ;;
  esac
done
[ ${#CARS[@]} -gt 0 ] || CARS=(1 2 3 4 5 6)

command -v sshpass >/dev/null 2>&1 || { echo "❌ 缺 sshpass: sudo apt install sshpass"; exit 1; }

ip_of()       { echo "$SUBNET.$((70+$1))"; }
quick_alive() { ping -c1 -W1 "$(ip_of "$1")" >/dev/null 2>&1; }

probe_alive() {              # 反复打几次, 全不通才算"不通"
  local i
  for i in 1 2 3; do
    quick_alive "$1" && return 0
    sleep 0.3
  done
  return 1
}

ssh_ok()     { sshpass -p "$PASS" ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 \
                 "car$1@$(ip_of "$1")" true </dev/null 2>/dev/null; }

arp_mac()    { ip neigh show "$(ip_of "$1")" 2>/dev/null | awk '/lladdr/{print $5; exit}'; }

car_procs()  {               # 输出 "agent状态 桥状态"
  sshpass -p "$PASS" ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 "car$1@$(ip_of "$1")" '
    pgrep -cf "[c]ar_agent"      >/dev/null 2>&1 && a=运行 || a=没跑
    pgrep -cf "[c]hassis_bridge" >/dev/null 2>&1 && b=运行 || b=没跑
    echo "$a $b"' </dev/null 2>/dev/null
}

# ---- 先确认地面站自己的网没问题 -------------------------------------------
net_ok=1
ping -c2 -W1 "$GATEWAY" >/dev/null 2>&1 || net_ok=0
if [ "$net_ok" = 1 ]; then
  echo "地面站网络: 网关 $GATEWAY 可达 ✅"
else
  echo "⚠️  地面站网络: 网关 $GATEWAY 都不通 —— 是您这台机器的网断了!"
  echo "    下面所有结论都不可信(车可能开着), 请先修好地面站的网络再查。"
fi
echo

# ---- --wait: 盯着看, 直到都不应答了 ---------------------------------------
if [ "$WAIT" = 1 ]; then
  echo "等待关掉: ${CARS[*]}(最多 ${TIMEOUT} s)…"
  t0=$(date +%s); prev="从未"
  while :; do
    up=""
    for N in "${CARS[@]}"; do quick_alive "$N" && up="$up $N"; done
    el=$(( $(date +%s) - t0 ))
    if [ -z "$up" ]; then echo "   ${el} s: 都不应答了 —— 做最后确认…"; break; fi
    if [ "$el" -ge "$TIMEOUT" ]; then echo "   ${el} s: 超时, 还有${up} 在应答"; break; fi
    [ "$up" != "$prev" ] && echo "   ${el} s: 还在应答:${up}"
    prev="$up"
    sleep 3
  done
  echo
fi

# ---- 找一台"旁观车"做第二视角(不在本次名单里、又在线) ---------------------
WITNESS=""
for n in 1 2 3 4 5 6; do
  case " ${CARS[*]} " in *" $n "*) continue;; esac
  quick_alive "$n" && { WITNESS=$n; break; }
done

# ---- 逐台判定 --------------------------------------------------------------
OFF=(); UP=(); BOOT=(); ODD=()
for N in "${CARS[@]}"; do
  if probe_alive "$N"; then
    if ssh_ok "$N"; then
      p=$(car_procs "$N"); a=${p%% *}; b=${p##* }
      echo "car$N   ❌ 还开着 —— ssh 能进(agent ${a:-?}, 桥 ${b:-?})"
      UP+=("$N")
    else
      echo "car$N   ⚠  开着但系统没起完(ping 通、ssh 不通)—— 开关机的中间态, 过会儿再查"
      BOOT+=("$N")
    fi
    continue
  fi

  mac=$(arp_mac "$N")
  if [ -n "$mac" ]; then
    echo "car$N   ⚠  说不准 —— ping 不通, 但网卡还在应答 ARP($mac): 网络异常或正在关机, 过会儿再查"
    ODD+=("$N"); continue
  fi

  extra=""
  if [ -n "$WITNESS" ]; then
    if sshpass -p "$PASS" ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 \
         "car$WITNESS@$(ip_of "$WITNESS")" "ping -c2 -W1 $(ip_of "$N")" </dev/null >/dev/null 2>&1; then
      echo "car$N   ⚠  说不准 —— 地面站 ping 不通, 但 car$WITNESS 从另一条路 ping 得通它, 它其实开着!"
      ODD+=("$N"); continue
    fi
    extra="   (第二视角: car$WITNESS 也 ping 不通它)"
  fi
  echo "car$N   ✅ 已关机(ping 不通, 网卡不应答)$extra"
  OFF+=("$N")
done

# ---- 汇总 ------------------------------------------------------------------
echo
echo "──────── 汇总 ────────"
[ ${#OFF[@]}  -gt 0 ] && echo "✅ 已关机:  ${OFF[*]}"
[ ${#UP[@]}   -gt 0 ] && echo "❌ 还开着:  ${UP[*]}    →  bash tools/car_power.sh off ${UP[*]}"
[ ${#BOOT[@]} -gt 0 ] && echo "⚠  没起完:  ${BOOT[*]}"
[ ${#ODD[@]}  -gt 0 ] && echo "⚠  说不准:  ${ODD[*]}    →  过 30 s 再跑一次本脚本"
[ "$net_ok" = 0 ]    && echo "⚠  地面站自己的网不通, 以上结论全部不可信!"
echo
if [ ${#UP[@]} -eq 0 ] && [ ${#BOOT[@]} -eq 0 ] && [ ${#ODD[@]} -eq 0 ]; then
  echo "🎉 这 ${#CARS[@]} 台车都已关机, 可以走了。"
elif [ ${#UP[@]} -eq 0 ]; then
  echo "还不能 100% 确定(见上面 ⚠ 的行), 过 30 s 重跑一次本脚本即可。"
fi
