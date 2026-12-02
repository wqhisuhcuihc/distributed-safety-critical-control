#!/bin/bash
# link_probe.sh — 链路 RTT 探针(换路由器/换 AP 前后做对比用)
#
# 用法:
#   bash tools/link_probe.sh                 # 200 包 @50 Hz(默认)
#   bash tools/link_probe.sh 400 0.01        # 400 包 @100 Hz
#   bash tools/link_probe.sh 200 0.02 nocar2car   # 跳过车↔车那段(快一半)
#
# 测三段, 单位 ms:
#   A. 地面站 → 路由器/AP        —— 地面站自己那条腿
#   B. 地面站 → 六台车           —— 地面站到每台车
#   C. car1 → 其余五台车         —— **车↔AP↔车, 这条才是决定单轮周期的路径**
#
# 为什么单列 C 段:
#   agent 之间的 uk 交换是 车→AP→车, 根本不经过地面站。所以地面站改有线/换网卡
#   对单轮周期没有直接影响, 真正要看的是车到车。判据:
#     单轮周期 ≈ 准备 + 5 ×(一次 uk 交换)  ⇒  交换开销 ≈ 单轮 P50 / 5
#   旧路由器实测: 车到车 RTT P50≈3 ms 而单轮 P50=115 ms(每次交换≈20 ms) —— 差额是
#   DDS 匹配/回调调度/200 Hz tick 对齐, 不是纯网络往返。换 AP 主要该压缩的就是这一块。
#
# 前提: 六台车在线(不要求 agent 在跑, 这只打 ICMP)。
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_demo_env.sh
source "$HERE/_demo_env.sh"

COUNT="${1:-200}"
IVAL="${2:-0.02}"
SKIP_C2C="${3:-}"

AP=192.168.1.1
CARS="1 2 3 4 5 6"

# 打一个点, 输出一行统计
probe() {   # $1=标签 $2=目标IP $3=在车上跑? (空=本机)
  local label="$1" ip="$2" viacar="${3:-}"
  local raw
  if [ -n "$viacar" ]; then
    # 在 car$viacar 上 ping。整段输出拉回本地解析 —— 本地 awk 不会踩远程 $ 展开的坑。
    raw=$(timeout $((COUNT / 50 + 20)) sshpass -e ssh -o StrictHostKeyChecking=no \
              -o ConnectTimeout=6 "car$viacar@$(IP_OF $viacar)" \
              "ping -c $COUNT -i $IVAL -W 1 $ip 2>&1" 2>/dev/null)
  else
    raw=$(ping -c "$COUNT" -i "$IVAL" -W 1 "$ip" 2>&1)
  fi
  # 汇总行形如 "40 packets transmitted, 40 received, 0% packet loss, time 779ms"
  # (行首没有空格, 所以不能用 " N packets transmitted" 这种带前导空格的模式去 sed)
  local sent recv sum
  sum=$(printf '%s\n' "$raw" | grep 'packets transmitted' | tail -1)
  sent=$(printf '%s' "$sum" | awk '{print $1}')
  recv=$(printf '%s' "$sum" | awk '{print $4}')
  printf '%s\n' "$raw" \
    | sed -n 's/.*time=\([0-9.]*\) ms.*/\1/p' \
    | sort -n | awk -v lab="$label" -v s="${sent:-?}" -v r="${recv:-?}" '
        function pct(x){i=int(NR*x/100); if(i<1)i=1; return v[i]}
        {v[NR]=$1; sum+=$1}
        END{
          if (NR==0){ printf "  %-22s  ✗ 无应答\n", lab; exit }
          printf "  %-22s n=%-4s/%-4s  P50=%-7.2f P90=%-7.2f P99=%-7.2f 最坏=%-8.2f 均值=%.2f\n",
                 lab, r, s, pct(50), pct(90), pct(99), v[NR], sum/NR }'
}

echo "════════════════════════════════════════════════════════════════════"
echo " 链路 RTT 探针   ${COUNT} 包 @ $(awk -v i="$IVAL" 'BEGIN{printf "%.0f", 1/i}') Hz   单位 ms"
echo " $(date '+%F %T')"
echo "════════════════════════════════════════════════════════════════════"
echo
echo "── A. 地面站 → AP ─────────────────────────────────────────────────"
probe "地面站→AP($AP)" "$AP"
echo
echo "── B. 地面站 → 六台车 ─────────────────────────────────────────────"
for n in $CARS; do
  ip=$(IP_OF $n)
  if ping -c1 -W1 "$ip" >/dev/null 2>&1; then probe "地面站→car$n" "$ip"
  else printf "  %-22s  ✗ ping 不通(车没开机?)\n" "地面站→car$n"; fi
done
echo
if [ "$SKIP_C2C" = "nocar2car" ]; then
  echo "── C. 车 ↔ 车: 已按要求跳过 ───────────────────────────────────────"
else
  echo "── C. car1 → 其余五台车(车↔AP↔车, 决定单轮周期的那条路) ───────────"
  for n in 2 3 4 5 6; do
    probe "car1→car$n" "$(IP_OF $n)" 1
  done
fi
echo
echo "参考(旧路由器, 省电已关, 2026-09-13): 地面站→车 P50≈3.1 / 最坏≤15.4"
