#!/bin/bash
# set_sample_period.sh — 切换六车 car_agent 的「采样重发最小间隔」(在地面站执行)
#
# 用法:
#   bash tools/set_sample_period.sh 4.0        # 基线(200 Hz 下 divisor=1, 逐 tick 重发 = 原版)
#   bash tools/set_sample_period.sh 20.0       # 改进项②: 采样重发密度降到 1/4
#   bash tools/set_sample_period.sh 10.0 1 3   # 只弄 car1 car3(默认六台全弄)
#
# 背景:
#   car_agent 的准备阶段会**逐 tick 重发**自身采样, 用来覆盖邻居 sampleCb 在 processing_
#   期间的丢弃和 UDP 丢包 —— 单发不保证送达。原版这个重发频率 = loop_hz, 200 Hz 下就是
#   每秒 200 次/车, 且集中在轮次边界上形成突发。
#   分频比 sample_divisor_ = max(1, lround(loop_hz * sample_period_ms / 1000)):
#       200 Hz + 4.0 ms  -> 0.8 -> 1  (逐 tick, 与原版逐位等价)
#       200 Hz + 20.0 ms -> 4.0 -> 4  (每 4 tick 放行一次)
#   重发频率 ≈ 1000/sample_period_ms 次每秒, 与 loop_hz 解耦。
#
# 做了什么(每台车一条 ssh, 远程跑一段脚本):
#   停 agent -> 清掉旧 agentN.log -> 以 CAR_AGENT_SAMPLE_PERIOD_MS=<ms> 重启 ->
#   等它把参数行写进日志 -> 回读 loop_hz / sample_period_ms / sample_divisor 逐个核对。
#   **串口桥与 natnet 一律不动。**
#
# 为什么必须重启而不是 ros2 param set:
#   sample_divisor_ 是构造时按 loop_hz*sample_period_ms/1000 算出来存起来的, 没有注册
#   参数回调, 运行时改不动(同 set_loop_hz.sh)。
#
# 前置条件: 车端 ~/run_agentN.sh 必须已有 CAR_AGENT_SAMPLE_PERIOD_MS 开关
#   (2026-09-13 已下发六台, 备份 ~/run_agentN.sh.bak_sper)。没有的话本脚本会先补上。
#
# ⚠ 重启 agent 会清空车上 ~/logfile/carN.txt(上一轮的迭代数据), 切之前先 collect_data.sh。
#
# 退出码: 0 = 全部核对一致; 1 = 有车不匹配/连不上/没起来。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

MS="${1:-}"; shift || true
CARS="$*"; [ -n "$CARS" ] || CARS="1 2 3 4 5 6"

[ -n "$MS" ] || { echo "用法: bash tools/set_sample_period.sh <ms> [车号...]   (ms 例: 4.0 / 20.0)"; exit 1; }
# 允许 4 / 4.0 / 20.0 三种写法
case "$MS" in
  *[!0-9.]*|"") echo "只接受非负数字(ms), 收到: $MS"; exit 1;;
esac

IP_OF() { echo "192.168.1.$((70+$1))"; }

echo "══════════════════════════════════════════════════════"
echo " 切换六车采样重发间隔 -> ${MS} ms"
echo "══════════════════════════════════════════════════════"

FAIL=0
for N in $CARS; do
  IP=$(IP_OF $N)
  if ! ping -c1 -W1 "$IP" >/dev/null 2>&1; then
    printf "car%d @%s  ✗ 不在线(没开机 / 网络不通)\n" "$N" "$IP"; FAIL=1; continue
  fi

  res=$(timeout 90 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
        "car$N@$IP" "N=$N MS=$MS bash -s" 2>/dev/null <<'EOS'
F=~/run_agent$N.sh
# 0) 缺开关就先补上(幂等; 只在首次动文件)
if ! grep -q 'CAR_AGENT_SAMPLE_PERIOD_MS' "$F"; then
  cp -a "$F" "$F.bak_sper"
  sed -i 's|^LOOP_HZ="\${CAR_AGENT_LOOP_HZ:-200}"$|&\nSP_MS="${CAR_AGENT_SAMPLE_PERIOD_MS:-4.0}"|' "$F"
  sed -i 's|^\( *\)loop_hz:=\$LOOP_HZ \\$|\1loop_hz:=$LOOP_HZ \\\n\1sample_period_ms:=$SP_MS \\|' "$F"
fi
if ! grep -q 'sample_period_ms:=\$SP_MS' "$F"; then echo "ERR 脚本里没有 sample_period_ms 开关"; exit 0; fi

# 1) 停旧 agent
pkill -f "[d]istributed_car.launch"; pkill -f "[c]ar_agent"
sleep 1.5
if [ "$(pgrep -cf '[c]ar_agent')" != "0" ]; then echo "ERR 旧agent没停干净"; exit 0; fi

# 2) 清日志后用环境变量重启
: > ~/logfile/agent$N.log
CAR_AGENT_SAMPLE_PERIOD_MS="$MS" setsid bash ~/run_agent$N.sh </dev/null >/dev/null 2>&1 &
sleep 0.5
cfg=""
for i in $(seq 1 15); do
  sleep 1
  cfg=$(grep -o 'loop_hz=[0-9]* .*sample_period_ms=[0-9.]* sample_divisor=[0-9]*' \
        ~/logfile/agent$N.log 2>/dev/null | tail -1)
  [ -n "$cfg" ] && [ "$(pgrep -cf '[c]ar_agent')" -ge 1 ] && break
done
echo "ALIVE=$(pgrep -cf '[c]ar_agent')"
echo "CFG=$cfg"
EOS
)

  if printf '%s' "$res" | grep -q '^ERR'; then
    printf "car%d @%s  ✗ %s\n" "$N" "$IP" "$(printf '%s' "$res" | head -1 | cut -d' ' -f2-)"
    FAIL=1; continue
  fi

  alive=$(printf '%s\n' "$res" | sed -n 's/^ALIVE=//p')
  cfg=$(printf '%s\n' "$res"   | sed -n 's/^CFG=//p')
  got_hz=$(printf '%s' "$cfg" | grep -o 'loop_hz=[0-9]*'           | head -1 | cut -d= -f2)
  got_sp=$(printf '%s' "$cfg" | grep -o 'sample_period_ms=[0-9.]*' | head -1 | cut -d= -f2)
  got_dv=$(printf '%s' "$cfg" | grep -o 'sample_divisor=[0-9]*'    | head -1 | cut -d= -f2)

  # 期望分频比 = max(1, lround(loop_hz * ms / 1000)); 用日志里**实际**的 loop_hz 算
  exp_dv=""
  [ -n "${got_hz:-}" ] && exp_dv=$(awk -v h="$got_hz" -v m="$MS" \
      'BEGIN{d=int(h*m/1000+0.5); if(d<1)d=1; print d}')
  # 参数值按数值比较(4 与 4.0 等价)
  sp_ok=$(awk -v a="${got_sp:-x}" -v b="$MS" 'BEGIN{print (a==b)?"1":"0"}' 2>/dev/null)

  if [ "${alive:-0}" = "1" ] && [ "${sp_ok:-0}" = "1" ] && [ "${got_dv:-}" = "${exp_dv:-}" ]; then
    printf "car%d @%s  ✓ loop_hz=%s  sample_period_ms=%s  sample_divisor=%s\n" \
      "$N" "$IP" "$got_hz" "$got_sp" "$got_dv"
  else
    printf "car%d @%s  ✗ 进程=%s  日志: %s   (期望 sample_period_ms=%s divisor=%s)\n" \
      "$N" "$IP" "${alive:-?}" "${cfg:-<空 — agent 没起来>}" "$MS" "${exp_dv:-?}"
    printf "           查: ssh car%d@%s 'tail -20 ~/logfile/agent%d.log'\n" "$N" "$IP" "$N"
    FAIL=1
  fi
done

echo "──────────────────────────────────────────────────────"
if [ "$FAIL" = 0 ]; then
  echo "六车采样重发间隔全部切到 ${MS} ms 并核对一致。桥与 natnet 未动, 无需重起。"
  echo
  echo "下一步:"
  echo "  * agent 刚重启, 使能标志是清零的 —— 到键盘终端重新按一次方向键它才会动"
  echo "    (↑ 同时是「使能 + 选上组」)。"
  echo "  * 跑完: 演示终端 Ctrl+C -> bash tools/collect_data.sh <标签>"
  echo "  * 回基线: bash tools/set_sample_period.sh 4.0"
else
  echo "⚠ 有车没切成功(上面标 ✗ 的)。先把那些车弄好再开始实验 ——"
  echo "  六台必须同参数: 在线 agent 数与会话里的车数不一致时, 剩下的车会一直等不到采样(不动, 但不报错)。"
fi
exit $FAIL
