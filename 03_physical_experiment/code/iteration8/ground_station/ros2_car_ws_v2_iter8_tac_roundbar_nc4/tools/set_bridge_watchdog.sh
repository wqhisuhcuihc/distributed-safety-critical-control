#!/bin/bash
# set_bridge_watchdog.sh — 设置六车串口桥的「指令超时清零」窗口(在地面站执行)
#
# 用法:
#   bash tools/set_bridge_watchdog.sh 0.4        # 安全网: 0.4 s(推荐值)
#   bash tools/set_bridge_watchdog.sh 2.0        # 回滚到原版默认
#   bash tools/set_bridge_watchdog.sh 0.4 1 3    # 只弄 car1 car3
#
# ─── 为什么需要这个 ───────────────────────────────────────────────
# 底盘桥的主循环每 20 ms 把【上一条】速度指令重发给底盘; watchdog_timeout 是
# 「多久没收到新的 vsafe 就把指令清零」。原版默认 2.0 s。
#
# 而 car_agent 在【使能状态】下每轮只发一次 vsafe(chassis_bridge 收的间隔 = 单轮
# 大迭代周期 ≈ 158 ms),等待邻居采样的整个期间不发。
#   ⇒ 任何超过 watchdog_timeout 的停滞都会让车【带着旧速度盲跑】那么久。
#
# 2026-09-13 真机实测: 200 Hz 下单轮周期最坏 885 ms(没够到 2 s,所以一直没炸);
# 500 Hz 下 23 轮停滞 ≥1 s、17 轮 2~5 s ⇒ 越过 2 s 窗口,车盲跑 ~1.2 m 撞在一起。
#
# 盲跑距离 = 最高速(Limit_velocity=0.6 m/s) × watchdog_timeout。原版 2.0 s → 1.2 m,
# 比算法自己的安全距离 Ds=0.6 m 还大 —— 这个洞必须堵。
#
# 选 0.4 s 的依据(200 Hz 真机 679 轮实测):
#   P50=155 ms  P90=210 ms  P95=235 ms  P99=305 ms  最坏=885 ms
#   阈值 0.4 s → 误触发 0.29%(2/679, 只表现为某一轮瞬间收一下油), 最坏盲跑 24 cm。
#   阈值 0.3 s → 误触发 1.2%, 偏频繁; 阈值 2.0 s(原版) → 盲跑 1.2 m, 会撞。
#
# ─── 它改了什么 ───────────────────────────────────────────────────
# 只在车端 ~/run_bridgeN.sh 的 `exec ros2 run chassis_bridge` 那行末尾追加
#   -p watchdog_timeout:=<秒>
# 不重编译、不用 root、不动 agent、不动原版 ros2_car_ws。原文件备份为 .bak_wd。
# 重启桥(不是重编译)后生效。
#
# 退出码: 0 = 六台全部核对一致; 1 = 有车没弄成。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

T="${1:-}"; shift || true
CARS="$*"; [ -n "$CARS" ] || CARS="1 2 3 4 5 6"

[ -n "$T" ] || { echo "用法: bash tools/set_bridge_watchdog.sh <秒> [车号...]   (推荐 0.4, 原版 2.0)"; exit 1; }
case "$T" in ''|*[!0-9.]*) echo "只接受数字秒, 收到: $T"; exit 1;; esac
awk -v t="$T" 'BEGIN{exit !(t>0 && t<=10)}' || { echo "秒数应在 (0, 10] 之间, 收到: $T"; exit 1; }

echo "══════════════════════════════════════════════════════"
echo " 设置六车串口桥 watchdog_timeout = ${T} s"
echo " (最坏盲跑距离 ≈ 0.6 m/s × ${T} s = $(awk -v t="$T" 'BEGIN{printf "%.2f", 0.6*t}') m)"
echo "══════════════════════════════════════════════════════"

FAIL=0
for N in $CARS; do
  IP="192.168.1.$((70+N))"
  if ! ping -c1 -W1 "$IP" >/dev/null 2>&1; then
    printf "car%d @%s  ✗ 不在线\n" "$N" "$IP"; FAIL=1; continue
  fi

  res=$(timeout 90 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
        "car$N@$IP" "N=$N T=$T bash -s" 2>/dev/null <<'EOS'
F="$HOME/run_bridge$N.sh"
[ -f "$F" ] || { echo "ERR 缺少 $F"; exit 0; }
# 备份(只备一次, 保留真正的原版)
[ -f "$F.bak_wd" ] || cp -a "$F" "$F.bak_wd"
# 先去掉可能已存在的同名参数(幂等), 再在 `-p port:=` 那行末尾(反斜杠之前)追加
sed -i -E 's| -p watchdog_timeout:=[0-9.]*||g' "$F"
sed -i -E "/-p port:=/ s|(.*)([[:space:]]*\\\\)\$|\1 -p watchdog_timeout:=$T\2|" "$F"
grep -q -- "-p watchdog_timeout:=$T" "$F" || { echo "ERR sed 没写进去, 原文件未动(见 $F.bak_wd)"; exit 0; }
# 语法检查: 写坏了就还原, 绝不让车拿到一个起不来的启动脚本
if ! bash -n "$F" 2>/dev/null; then
  cp -a "$F.bak_wd" "$F"
  echo "ERR 改写后语法检查不过, 已从 $F.bak_wd 还原(桥未动)"; exit 0
fi

# 重启桥(与 agent 同用户, 非 root)
pkill -f "[c]hassis_bridge"
sleep 1.5
if [ "$(pgrep -cf '[c]hassis_bridge')" != "0" ]; then echo "ERR 旧桥没停干净"; exit 0; fi
: > "$HOME/logfile/bridge$N.log"
setsid bash "$F" </dev/null >/dev/null 2>&1 &
sleep 3
alive=$(pgrep -cf '[c]hassis_bridge')
args=$(ps -eo args | grep "[c]hassis_bridge" | grep -v "ros2 run" | head -1)
echo "ALIVE=$alive"
echo "HASWD=$(printf '%s' "$args" | grep -c -- "-p watchdog_timeout:=$T")"
echo "SERIAL=$(grep -c 'Serial port .* opened' "$HOME/logfile/bridge$N.log" 2>/dev/null)"
echo "LOGERR=$(grep -ci 'error\|无法打开' "$HOME/logfile/bridge$N.log" 2>/dev/null)"
EOS
)

  if printf '%s' "$res" | grep -q '^ERR'; then
    printf "car%d @%s  ✗ %s\n" "$N" "$IP" "$(printf '%s' "$res" | head -1 | cut -d' ' -f2-)"
    FAIL=1; continue
  fi
  get() { printf '%s\n' "$res" | sed -n "s/^$1=//p"; }
  if [ "$(get ALIVE)" = "2" ] || [ "$(get ALIVE)" = "1" ]; then
    if [ "$(get HASWD)" = "1" ] && [ "$(get SERIAL)" = "1" ] && [ "$(get LOGERR)" = "0" ]; then
      printf "car%d @%s  ✓ 桥已重启, 参数已生效, 串口已打开\n" "$N" "$IP"
    else
      printf "car%d @%s  ✗ 参数/串口/日志有问题 (HASWD=%s SERIAL=%s LOGERR=%s)\n" \
        "$N" "$IP" "$(get HASWD)" "$(get SERIAL)" "$(get LOGERR)"
      printf "           查: ssh car%d@%s 'cat ~/logfile/bridge%d.log'\n" "$N" "$IP" "$N"
      FAIL=1
    fi
  else
    printf "car%d @%s  ✗ 桥没起来(ALIVE=%s)\n" "$N" "$IP" "$(get ALIVE)"
    FAIL=1
  fi
done

echo "──────────────────────────────────────────────────────"
if [ "$FAIL" = 0 ]; then
  echo "车 $(echo $CARS) 的串口桥 watchdog_timeout = ${T} s 已生效。agent 不用动。"
  echo "回滚: bash tools/set_bridge_watchdog.sh 2.0"
  echo "车端原文件备份在 ~/run_bridgeN.sh.bak_wd(只备份了一次, 是真正的原版)。"
else
  echo "⚠ 有车没弄成功(见上面 ✗)。这些车的盲跑窗口仍是旧的 —— 先弄好再开实验。"
fi
exit $FAIL
