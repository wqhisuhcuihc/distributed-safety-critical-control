#!/bin/bash
# round_period_test.sh — 单轮周期实测(换路由器 / 改参数后做前后对比用)
#
# 用法:
#   bash tools/round_period_test.sh 新路由器            # 默认跑 60 s, 零运动风险
#   bash tools/round_period_test.sh 新路由器 90         # 跑 90 s
#   bash tools/round_period_test.sh 新路由器 60 --keep-bridges   # 不停桥(车真的能动!)
#
# 测什么:
#   car_agent 每跑完一轮就在车上 ~/logfile/carN.txt 写一行 14 列的记录, 第 14 列 = 该轮
#   周期(秒)。本脚本取六台车这一列, 出 P50/P90/P95/P99/最坏/均值。
#
# 为什么使能/停止都要"逐台确认"(2026-09-13 踩的坑):
#   原来【5/8】只是 `ros2 topic pub --times 20 /Car/key ↑` 就往下走。但那条命令会临时建一个
#   只活 2 s 的 DDS participant; 跨 Wi-Fi 的 SPDP 发现没走完, 有些车根本收不到这 20 帧 ——
#   表现是"按了 ↑ 但只有一台车开轮", 整场 60 s 白跑, 而脚本还傻乎乎地报"跑完了"。
#   现在改成: 发完 ↑ 就逐台看 carN.txt 行数有没有涨, 没涨就重发, 最多 5 轮; 六台都开跑后
#   再等 5 s 进锁步、**重置基线**, 把过渡轮排除在统计外。【7/8】停车同理(还涨 = 没停),
#   三次都停不下来就**保持串口桥停止**退出 —— 绝不让桥在"车还可能使能"的状态下回来。
#
# 为什么默认"停桥":
#   串口桥只是 /carN_vsafe 的订阅者, 不在控制回路里 —— 停掉它, agent 的采样交换、迭代、
#   日志一字不差照跑, 但**没有任何进程写串口, 车物理上不可能动**。于是可以在零运动风险下
#   测任意配置。四组目标也全部填成"六车当前位置"(u_aim≈0), 双重保险。
#   ⚠ 停车构型下六车间距最小约 0.93 m(2026-09-13 实测 car3-car6), 已小于场地尺度,
#     桥停着才敢这么干。
#
# 与本脚本配套的对照基线(旧路由器, 省电已关, 2026-09-13):
#   200 Hz / divisor=1:  P50 115.1  P90 170.1  P95 215.7  P99 295.3  最坏 371.5  均值 128.4
#
# 退出码: 0 = 跑完并出了统计; 1 = 前置检查没过(车没动过, 无副作用)。
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_demo_env.sh
source "$HERE/_demo_env.sh"

LABEL=""; SECS=""; KEEP_BRIDGES=0
while [ $# -gt 0 ]; do
  case "$1" in
    --keep-bridges) KEEP_BRIDGES=1 ;;
    --secs) SECS="$2"; shift ;;
    -h|--help) sed -n '2,32p' "$0"; exit 0 ;;
    *)
      # 位置参数按顺序取: 第 1 个 = 标签, 第 2 个 = 秒数。
      # ⚠ 不能写成 `*) LABEL="$1"` —— 那样 `... 新路由器 60` 的标签会被后面的 60 覆盖
      #   (2026-09-13 实测踩到: 目录名变成了 0913_60)。
      if   [ -z "$LABEL" ]; then LABEL="$1"
      elif [ -z "$SECS" ];  then SECS="$1"
      else echo "多余的参数: $1  (用法: round_period_test.sh <标签> [秒数] [--keep-bridges])"; exit 1
      fi ;;
  esac
  shift
done
SECS="${SECS:-60}"
case "$SECS" in ''|*[!0-9]*) echo "秒数必须是正整数, 收到: $SECS"; exit 1 ;; esac
[ -n "$LABEL" ] || { echo "用法: bash tools/round_period_test.sh <标签> [秒数] [--keep-bridges]"; exit 1; }

CARS="1 2 3 4 5 6"
OUT="$HOME/桌面/实验数据记录/$(date +%m%d)_${LABEL}"
YAML="/tmp/round_goal_$$.yaml"
CLEANED=0

die() { echo; echo "✗ $*"; echo; exit 1; }
hr()  { echo "────────────────────────────────────────────────────────────────"; }

# 读六台 ~/logfile/carN.txt 当前行数(空格分隔, 顺序同 CARS)。ssh 失败一律当 0。
car_counts() {
  local n c out=""
  for n in $CARS; do
    c=$(rsh "$n" "wc -l < ~/logfile/car$n.txt 2>/dev/null || echo 0" | tr -d ' ')
    out="$out ${c:-0}"
  done
  echo "${out# }"
}

# $1=旧行数串 $2=新行数串 → 输出 "涨了行数的台数 没涨的车号..."
# 用途: 使能后判"哪几台真的开跑了"、停止后判"哪几台还在写"(用同一个比较)。
# ⚠ 必须用 awk 而不是 `cut -d' '` —— 两个行数串都**带前导空格**(见下面 BASE 的拼法),
#   cut 会把第 1 段切出来是空串, 于是 `[ "" -gt 2920 ]` 报"需要整数表达式"并把该台车
#   误判成"没开跑"(2026-09-13 实测踩到)。awk 里先去掉首尾空格再 split, 空字段当 0。
count_grew() {
  awk -v a="$1" -v b="$2" 'BEGIN{
    gsub(/^ +| +$/,"",a); gsub(/^ +| +$/,"",b);
    split(a,A," "); split(b,B," ");
    c=0; d="";
    for (i=1;i<=6;i++) { if ((B[i]+0) > (A[i]+0)) c++; else d = d " car" i }
    print c d
  }'
}

# ---- 收尾: 无论怎么退出, 都要停 goal_host 并把桥恢复回去 ----
restore() {
  [ "$CLEANED" = 1 ] && return
  CLEANED=1
  echo; hr; echo " 收尾"
  pkill -f "[g]oal_host" 2>/dev/null && echo "  已停 goal_host" || echo "  goal_host 未在运行"
  rm -f "$YAML"
  if [ "$KEEP_BRIDGES" = 0 ]; then
    echo "  恢复六台串口桥…"
    bash "$HERE/car_side_ctl.sh" start-bridges | sed 's/^/    /'
  fi
  hr
}
trap restore EXIT INT TERM

echo "════════════════════════════════════════════════════════════════════"
echo " 单轮周期实测   标签=$LABEL   时长=${SECS}s   停桥=$([ $KEEP_BRIDGES = 1 ] && echo '否(车能动!)' || echo '是(零运动风险)')"
echo " $(date '+%F %T')"
echo "════════════════════════════════════════════════════════════════════"

# ───────────────────────── 0. 前置检查 ─────────────────────────
echo
echo "【0/8】前置检查"

if pgrep -f "[g]oal_host" >/dev/null 2>&1; then
  die "已经有 goal_host 在跑(演示栈还开着?)。先 'bash tools/stop_demo.sh' 清干净再来, 否则两个 goal_host 会抢 /Target_pose。"
fi
echo "  ✓ 没有别的 goal_host"

for n in $CARS; do
  ping -c1 -W1 "$(IP_OF $n)" >/dev/null 2>&1 || die "car$n 不在线(没开机 / 网络不通)"
  [ "$(rsh "$n" "pgrep -cf '[c]ar_agent'")" -ge 1 ] || die "car$n 上 agent 没在跑 —— 先 'bash tools/car_side_ctl.sh start-agents'"
done
echo "  ✓ 六台车在线且 agent 都在跑"

# 位姿必须在发 —— 没有它就是 Motive 没开, 后面全白搭
POSE=$(python3 "$HERE/read_poses.py" --timeout 8 --json 2>/dev/null)
NPOSE=$(printf '%s' "$POSE" | python3 -c 'import json,sys; print(len(json.load(sys.stdin)["x"]))' 2>/dev/null || echo 0)
if [ "${NPOSE:-0}" != "6" ]; then
  die "只收到 ${NPOSE:-0}/6 台车的位姿。
   Motive 侧: 确认 Windows 那台(现在是 192.168.1.7)上 Motive 已启动、Streaming 已开、
   六个刚体 'syx car 1'..'syx car 6' 都在跟踪; 然后在地面站跑:
       bash tools/start_natnet.sh          (或见 README 里的手工命令)"
fi
echo "  ✓ 六车位姿都在发(natnet 正常)"

# ───────────────────────── 1. 安全隔离 ─────────────────────────
echo
echo "【1/8】安全隔离: 停六台串口桥"
if [ "$KEEP_BRIDGES" = 1 ]; then
  echo "  ⚠ --keep-bridges: 跳过。车真的能动了 —— 请确认场地里没人、六车间距够。"
else
  bash "$HERE/car_side_ctl.sh" stop-bridges | sed 's/^/    /'
  for n in $CARS; do
    [ "$(rsh "$n" "pgrep -cf '[c]hassis_bridge'")" = "0" ] || die "car$n 的桥没停干净 —— 中止(绝不能让它动)。"
  done
  echo "  ✓ 六台桥全部确认已停 ⇒ 车物理上不可能动"
fi

# ───────────────────────── 2. 生成目标(全=当前位置) ─────────────────────────
echo
echo "【2/8】四组目标全部填成六车当前位置(u_aim≈0)"
python3 - "$POSE" "$YAML" <<'PY'
import json, sys
d = json.loads(sys.argv[1])
pair = [v for xy in zip(d['x'], d['y']) for v in xy]      # car1x car1y car2x car2y ...
assert len(pair) == 12, pair
groups = pair * 4                                          # 上/下/左/右 四组同值
with open(sys.argv[2], 'w') as f:
    f.write("goal_host:\n  ros__parameters:\n    n_cars: 6\n    goal_groups: ["
            + ", ".join(f"{v:.4f}" for v in groups) + "]\n")
PY
[ -s "$YAML" ] || die "参数文件生成失败"
sed 's/^/    /' "$YAML"

# ───────────────────────── 3. 记录日志行数基线 ─────────────────────────
echo
echo "【3/8】记录六台车 carN.txt 的当前行数(只统计本次新增的行)"
BASE=""
for n in $CARS; do
  c=$(rsh "$n" "wc -l < ~/logfile/car$n.txt 2>/dev/null || echo 0" | tr -d ' ')
  BASE="$BASE ${c:-0}"
  printf "    car%d 起始行数=%s\n" "$n" "${c:-0}"
done

# ───────────────────────── 4. 起 goal_host ─────────────────────────
echo
echo "【4/8】启动 goal_host"
setsid nohup ros2 run ground_station goal_host --ros-args --params-file "$YAML" \
  > /tmp/round_goal.log 2>&1 < /dev/null &
sleep 4
if ! pgrep -f "[g]oal_host" >/dev/null 2>&1; then
  tail -20 /tmp/round_goal.log | sed 's/^/    /'
  die "goal_host 没起来(日志见上)"
fi
grep -iE "车数|n_cars|组|目标|WARN|ERROR" /tmp/round_goal.log | head -8 | sed 's/^/    /'
echo "  ✓ goal_host 在跑(日志 /tmp/round_goal.log)"

# ───────────────────────── 5. 使能(闭环确认) ─────────────────────────
echo
echo "【5/8】使能六车: 发 ↑ 并逐台确认真的开跑(没开跑就重发)"
ENABLED=0
for att in 1 2 3 4 5; do
  python3 "$HERE/send_key.py" up --secs 3 | sed 's/^/    /'
  sleep 3
  res=$(count_grew "$BASE" "$(car_counts)")
  started=${res%% *}; detail=${res#"$started"}
  echo "    第 $att 次: $started/6 台已开跑${detail:+  (还没动:$detail)}"
  if [ "$started" = 6 ]; then ENABLED=1; break; fi
done
if [ "$ENABLED" != 1 ]; then
  echo "  ✗ 还有车没开跑 —— 先把已经开起来的车停掉, 再收尾"
  for _ in 1 2 3; do python3 "$HERE/send_key.py" stop --secs 3 | sed 's/^/    /'; sleep 1; done
  die "↑ 连发 5 次仍有车没开跑 —— 中止(串口桥全程停着, 车一步没动过, 现场是安全的)。
   查那几台:  bash tools/car_side_ctl.sh status
             车上的 ~/logfile/agentN.log / agent 进程还在不在"
fi
# 六台都开跑之后再等 5 s 进入锁步, 然后**重置基线** —— 把刚才的过渡轮排除在统计之外。
sleep 5
BASE=$(car_counts)
echo "  ✓ 六台全部在跑, 统计基线已重置为:$BASE"

# ───────────────────────── 6. 跑 ─────────────────────────
echo
echo "【6/8】跑 ${SECS} s …"
# 分段睡并报剩余秒数。用 while 递减而不是 seq + 余数补睡 —— 后者在 SECS 不是 10 的
# 整数倍时会多睡(seq 45 -10 1 只有 5 项 = 50 s, 再补 5 s 就成 55 s 了)。
__left=$SECS
while [ "$__left" -gt 0 ]; do
  __step=$(( __left > 10 ? 10 : __left ))
  sleep "$__step"
  __left=$(( __left - __step ))
  printf "    还剩 %2d s\n" "$__left"
done
echo "  ✓ 时间到"

# ───────────────────────── 7. 停(闭环确认) ─────────────────────────
echo
echo "【7/8】停: 发 BACKSPACE 并确认六台真的都停了"
STOPPED=0
for att in 1 2 3; do
  python3 "$HERE/send_key.py" stop --secs 3 | sed 's/^/    /'
  sleep 3
  A=$(car_counts); sleep 3; B=$(car_counts)
  res=$(count_grew "$A" "$B")             # 用同一个比较: 行数还在涨 = 还在跑
  moving=${res%% *}; detail=${res#"$moving"}
  echo "    第 $att 次: 仍在写日志 $moving/6 台${detail:+  ($detail)}"
  if [ "$moving" = 0 ]; then STOPPED=1; break; fi
done
if [ "$STOPPED" != 1 ]; then
  # 关键: 此时**绝不能**恢复串口桥 —— 还有车处于使能态, 桥一回来车就可能动。
  KEEP_BRIDGES=1
  die "BACKSPACE 连发 3 次, 还有车在跑! 串口桥保持停止(车物理上动不了)。
   请手工再发:  python3 tools/send_key.py stop --secs 6
   确认日志不再增长之后, 再自己决定要不要 'bash tools/car_side_ctl.sh start-bridges'。"
fi

# ───────────────────────── 8. 收数据 + 统计 ─────────────────────────
echo
echo "【8/8】收数据并统计"
mkdir -p "$OUT"
i=0
for n in $CARS; do
  i=$((i+1))
  b=$(echo $BASE | cut -d' ' -f$i)
  rsh "$n" "tail -n +$((b+1)) ~/logfile/car$n.txt 2>/dev/null" > "$OUT/car$n.txt"
  printf "    car%d 新增 %s 行\n" "$n" "$(wc -l < "$OUT/car$n.txt")"
done

hr
echo " 结果   $OUT     (基线: 旧路由器 P50=115.1 / P90=170.1 / P99=295.3 / 最坏=371.5)"
hr
tmp=/tmp/_rp_$$.txt; rm -f "$tmp"
for n in $CARS; do
  awk 'NF>=14 && $14<1.0 {print $14}' "$OUT/car$n.txt" \
  | sort -n | awk -v c="car$n" '
      function pct(x){i=int(NR*x/100); if(i<1)i=1; return v[i]}
      {v[NR]=$1; s+=$1}
      END{ printf "  %-6s 轮数=%-5d P50=%-7.1f P90=%-7.1f P99=%-7.1f 最坏=%-7.1f 均值=%.1f\n",
                  c, NR, pct(50)*1000, pct(90)*1000, pct(99)*1000, v[NR]*1000, s/NR*1000 }'
  awk 'NF>=14 && $14<1.0 {print $14}' "$OUT/car$n.txt" >> "$tmp"
done
hr
sort -n "$tmp" | awk '
  function pct(x){i=int(NR*x/100); if(i<1)i=1; return v[i]}
  {v[NR]=$1; s+=$1}
  END{ if (NR==0) { print "  【六台合并】没有有效轮次 —— agent 是不是没使能?"; exit }
       printf "  【六台合并】轮数=%-6d P50=%-7.1f P90=%-7.1f P95=%-7.1f P99=%-7.1f 最坏=%-7.1f 均值=%.1f\n",
              NR, pct(50)*1000, pct(90)*1000, pct(95)*1000, pct(99)*1000, v[NR]*1000, s/NR*1000
       printf "\n  单轮 P50 = %.1f ms  ⇒  5 次 uk 交换每次约 %.1f ms\n", pct(50)*1000, pct(50)*1000/5 }'
rm -f "$tmp"
hr
