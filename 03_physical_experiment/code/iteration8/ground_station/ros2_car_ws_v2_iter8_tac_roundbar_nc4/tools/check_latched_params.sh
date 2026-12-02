#!/bin/bash
# check_latched_params.sh — 核对六份 car_agent 到底锁存了哪一组实验参数(2026-09-19 加)
#
# 为什么需要它:
#   car_agent 的 **Ds / comm(= /Target_pose 里的 wifi_distance) / K_a / Limit** 只在
#   **"启动后收到第一条 /Target_pose" 时锁存一次, 之后永不更新**
#   (car_agent.cpp targetPoseCb 的 !targetpose_flag_ 分支; 后续消息只更新目标 x/y)。
#   ⇒ 只要起 agent 的时候场上还有**别的 goal_host** 在发 /Target_pose(上一场没停干净的残留,
#     或**别的工作区**的演示还开着), 六份 agent 就会锁到**它的**参数: 本轮换的工作区/参数
#     **全部静默失效** —— 车照走、日志无错、终点也对, 只有参数是上一场的。
#     2026-09-19 实测: R=1.3 那档整场跑成了 R=0.80, 根因就是 06:10 起的 union 演示孤儿 goal_host。
#
# 用法(起完演示、**按 ↑ 使能之前**跑):
#   bash tools/check_latched_params.sh            # 只看六份锁到了什么
#   bash tools/check_latched_params.sh 0.58       # 顺带断言期望的 comm; 不符 ⇒ 退出码 1
#   GS=1 bash tools/check_latched_params.sh 0.58  # 强制按「地面站托管」查本机 ~/logfile/
#
# 判据行(agent 启动后每台只打印一次):
#   Car N 收到实验参数: N=6 MAX_iter=9 Ds=0.72 comm=0.08 t_cal=0.200 K_a=0.4 K_b=0.4 Limit=0.07 tau=0.40
#   ★ 互动半径 **R = Ds + comm**(车端判据 car_agent.cpp:560-561: dist-Ds > comm ⇒ 判"过远、不参与")
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

WANT="${1:-}"
LOGDIR="$HOME/logfile"

# 数据源: 本机有 car_agent 在跑(或 GS=1)⇒ 本机 ~/logfile/; 否则 ssh 去六台车取。
use_local=0
pgrep -f '[c]ar_agent' >/dev/null 2>&1 && use_local=1
[ "${GS:-0}" = 1 ] && use_local=1

src_desc="六台车 ~/logfile/(车端 agent)"
[ "$use_local" = 1 ] && src_desc="本机 $LOGDIR(地面站托管)"

get_line() {  # $1=车号 → 该车「收到实验参数」那一行(没有则空)
  local n="$1"
  if [ "$use_local" = 1 ]; then
    grep -h "Car $n 收到实验参数" "$LOGDIR/agent$n.log" 2>/dev/null | head -1
  else
    timeout 20 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=6 \
      "car$n@192.168.1.$((70+n))" \
      "grep -h 'Car $n 收到实验参数' ~/logfile/agent$n.log 2>/dev/null | head -1" 2>/dev/null
  fi
}

field() { printf '%s' "$1" | sed -n "s/.*$2=\\([0-9.]*\\).*/\\1/p"; }

echo "════════════════════════════════════════════════════════════"
echo " 六份 car_agent 锁存的实验参数 —— 来源: $src_desc"
echo "════════════════════════════════════════════════════════════"
miss=''; bad=''
got=0
for n in 1 2 3 4 5 6; do
  line="$(get_line "$n")"
  if [ -z "$line" ]; then
    printf '  car%d  ✗ 还没有锁存记录(agent 没起 / 起来后还没收到过 /Target_pose)\n' "$n"
    miss="$miss $n"; continue
  fi
  ds="$(field "$line" Ds)"; comm="$(field "$line" comm)"
  r="$(awk -v a="${ds:-0}" -v b="${comm:-0}" 'BEGIN{printf "%.2f", a+b}')"
  printf '  car%d  Ds=%-5s comm=%-6s ⇒ ★R=%-5s (MAX_iter=%s K_a=%s K_b=%s Limit=%s tau=%s)\n' \
    "$n" "${ds:-?}" "${comm:-?}" "$r" \
    "$(field "$line" MAX_iter)" "$(field "$line" K_a)" \
    "$(field "$line" K_b)" "$(field "$line" Limit)" "$(field "$line" tau)"
  got=$((got + 1))
  if [ -n "$WANT" ]; then
    awk -v a="${comm:-x}" -v b="$WANT" 'BEGIN{exit !(a==b)}' || bad="$bad car$n"
  fi
done
echo
if [ -n "$WANT" ]; then
  if [ -n "$bad" ] || [ -n "$miss" ]; then
    echo "  ✗ 与期望的 comm=$WANT 不符(或根本没锁到):$bad$miss"
    echo "    最常见的根因: **起 agent 的时候场上有残留的 goal_host** 在发 /Target_pose ——"
    echo "    锁存只发生一次, 它抢到了就再也不会更新。"
    echo "    ⇒ 重跑准备(第 0b 步清残留 + 第 4 步重启 agent, 再起演示), 然后重新核对。"
    exit 1
  fi
  echo "  ✓ 六份都锁到了 comm=$WANT ⇒ 本轮参数(as Ds/comm/K_a/Limit)确实生效。"
else
  echo "  提示: 给一个期望值可自动断言(不符退出码 1), 例:"
  echo "    bash tools/check_latched_params.sh 0.58    # R=1.30 档"
  echo "    bash tools/check_latched_params.sh 0.08    # R=0.80 档(--fast)"
fi
echo "  ⚠ K_b 不在这条通道上(它没有协议槽, 由车端 ~/kb_override.txt 钉) ⇒ 这里看到的是车端那个值。"
