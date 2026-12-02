#!/bin/bash
# apply_comm_tuning.sh — 通信/调度层面的「零代码」调优: 六台车 + 地面站, 全部可回滚。
#
# 为什么是这三项(2026-09-14 排查所得):
#   ① CPU governor 现在是 powersave(七台全是)。car_agent 主循环是 sleep→spin_some→tick 的 5 ms 节拍,
#      DDS 还有自己的收发线程 —— CPU 降频会直接放大这些调度延迟。真机单轮 95 ms 里, 除去相位锁定的
#      2 tick 网格(10 ms/步), 还有 ~9 ms/步 是"通信 + 调度"开销, 这一项就吃这里。
#   ② UDP socket 缓冲: car3 是系统默认 212992, 其余五台是 4 MB 但**没有持久化**(重启就丢)。
#      同步屏障下最慢的那台决定全队节奏: 缓冲小 ⇒ 突发丢包 ⇒ 重传 ⇒ 全队等它。
#   ③ 运行中的 car_agent 是默认 nice(0), 与桌面/记录器抢 CPU。renice 立即生效, 但**重启后失效**
#      (那需要写进 agent 的启动脚本, 本脚本不动启动脚本)。
#
# 用法:
#   bash tools/apply_comm_tuning.sh            # 应用三项
#   bash tools/apply_comm_tuning.sh --revert   # 回滚
#   bash tools/apply_comm_tuning.sh --status   # 只看现状, 什么都不改
#
# ⚠ governor=performance 会让树莓派更热、更费电(电池供电时续航下降)。实验结束可 --revert。
set -u
HERE=$(cd "$(dirname "$0")" && pwd)
# shellcheck source=/dev/null
source "$HERE/_demo_env.sh"

MODE="${1:---apply}"
SYSCTL_FILE=/etc/sysctl.d/99-ros-buffers.conf

case "$MODE" in
  --apply|--revert|--status) ;;
  *) echo "用法: $0 [--apply|--revert|--status]  (默认 --apply)"; exit 1 ;;
esac

# 远端(或本机)要跑的命令序列。注意: 每行 sudo 前都自带 `echo 6 |`(sudo -S 从 stdin 读密码)。
body() {
  case "$1" in
    --status) cat <<'EOS'
printf "governor=%s rmem_max=%s wmem_max=%s agent_nice=%s qdisc=%s\n" \
  "$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)" \
  "$(cat /proc/sys/net/core/rmem_max)" "$(cat /proc/sys/net/core/wmem_max)" \
  "$(ps -o nice= -C car_agent 2>/dev/null | tr -d ' ' | head -1)" \
  "$(for i in $(ls /sys/class/net | grep -E '^(wl|en)'); do echo -n "$i:$(tc qdisc show dev $i 2>/dev/null | head -1 | awk '{print $2}') "; done)"
EOS
      ;;
    --revert) cat <<'EOS'
echo 6 | sudo -S rm -f /etc/sysctl.d/99-ros-buffers.conf
echo 6 | sudo -S sysctl -q -w net.core.rmem_max=212992 net.core.wmem_max=212992
for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do echo 6 | sudo -S sh -c "echo powersave > $g"; done
for p in $(pgrep -x car_agent); do echo 6 | sudo -S renice -n 0 -p $p >/dev/null 2>&1; done
printf "governor=%s rmem_max=%s agent_nice=%s\n" \
  "$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)" \
  "$(cat /proc/sys/net/core/rmem_max)" "$(ps -o nice= -C car_agent 2>/dev/null | tr -d ' ' | head -1)"
EOS
      ;;
    *) cat <<'EOS'
printf 'net.core.rmem_max=4194304\nnet.core.wmem_max=4194304\n' > /tmp/99-ros-buffers.conf
echo 6 | sudo -S cp /tmp/99-ros-buffers.conf /etc/sysctl.d/99-ros-buffers.conf
echo 6 | sudo -S sysctl -q -w net.core.rmem_max=4194304 net.core.wmem_max=4194304
for g in /sys/devices/system/cpu/cpu*/cpufreq/scaling_governor; do echo 6 | sudo -S sh -c "echo performance > $g"; done
for p in $(pgrep -x car_agent); do echo 6 | sudo -S renice -n -5 -p $p >/dev/null 2>&1; done
printf "governor=%s rmem_max=%s agent_nice=%s\n" \
  "$(cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor 2>/dev/null)" \
  "$(cat /proc/sys/net/core/rmem_max)" "$(ps -o nice= -C car_agent 2>/dev/null | tr -d ' ' | head -1)"
EOS
      ;;
  esac
}

case "$MODE" in
  --status) echo "════ 现状(什么都不改) ════";;
  --revert) echo "════ 回滚 governor / UDP 缓冲 / nice ════";;
  *)        echo "════ 应用: governor→performance, UDP 缓冲 4MB+持久化, agent nice=-5 ════";;
esac

CMD=$(body "$MODE")
echo "── 地面站 ──"
bash -c "$CMD" 2>/dev/null | sed 's/^/  ground: /'
echo "── 六台车 ──"
for n in 1 2 3 4 5 6; do
  out=$(rsh "$n" "$CMD" 2>/dev/null)
  if [ -n "$out" ]; then echo "  car$n: $out"; else echo "  car$n: (无应答 —— 车没开机?)"; fi
done

echo
case "$MODE" in
  --status) echo "想看改动效果就跑: bash tools/round_period_test.sh 调优后 60";;
  --revert) echo "已回滚。";;
  *) echo "复验: bash tools/apply_comm_tuning.sh --status"
     echo "对比: bash tools/round_period_test.sh performance后 60   (与 0913_* 的基线同条件比)"
     echo "⚠ agent 的 nice 重启后会丢; 要持久化需写进 agent 启动脚本(本脚本不动它)。";;
esac
