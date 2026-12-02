#!/bin/bash
# set_loop_hz.sh — 切换六车 car_agent 的主循环频率(在地面站执行)
#
# 用法:
#   bash tools/set_loop_hz.sh 200          # 切回基线(与原版逐位等价)
#   bash tools/set_loop_hz.sh 500          # 改进项④: 提频到 500 Hz
#   bash tools/set_loop_hz.sh 1000         # 不推荐: 真机 car4/5/6 跟不上(实测 943~951 Hz)
#   bash tools/set_loop_hz.sh 500 2 4      # 只弄 car2 car4(默认六台全弄)
#
# 做了什么(每台车一条 ssh, 远程跑一段脚本):
#   停 agent -> 清掉旧 agentN.log -> 以 CAR_AGENT_LOOP_HZ=<hz> 重启 -> 等它把
#   "node started" 写进日志 -> 回读 loop_hz / sample_period_ms / sample_divisor 逐个核对。
#   **串口桥与 natnet 一律不动。**
#
# 为什么必须重启而不是 ros2 param set:
#   car_agent 的 loop_hz 只在构造函数里 declare + 读一次, 没有注册参数回调;
#   sample_divisor_ 更是构造时按 loop_hz*period/1000 算出来存起来的。运行时改不动。
#
# 为什么要把 agentN.log 清掉再起:
#   新 agent 用 `> ~/logfile/agentN.log` 启动, 本来就会 trunc。若不清而新 agent 又没起来,
#   回读到的会是**上一次启动**的那行, 于是"看起来切成功了"其实车根本没跑 —— 正是脚本第一版
#   踩过的坑。清空后: 文件空 = agent 没起来, 一眼可辨。
#   ⚠ 代价是这台车上一轮的启动日志(含标定值)没了; 要留就先 collect_data.sh。
#
# ⚠ 重启 agent 同样会清空车上 ~/logfile/carN.txt —— 那是上一轮的迭代数据。
#   切频率之前**必须先** bash tools/collect_data.sh <标签> 把数据收走, 否则白跑。
#
# 退出码: 0 = 六台全部核对一致; 1 = 有车不匹配/连不上/没起来(汇总里用 ✗ 标出)。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

HZ="${1:-}"; shift || true
CARS="$*"; [ -n "$CARS" ] || CARS="1 2 3 4 5 6"

[ -n "$HZ" ] || { echo "用法: bash tools/set_loop_hz.sh <hz> [车号...]   (hz = 200 / 500 / 1000)"; exit 1; }
case "$HZ" in 200|500|1000) ;; *) echo "只支持 200 / 500 / 1000, 收到: $HZ"; exit 1;; esac

IP_OF() { echo "192.168.1.$((70+$1))"; }
# 采样分频比 = max(1, lround(loop_hz * sample_period_ms / 1000))。
# sample_period_ms 默认 4.0; 若调用者设了 CAR_AGENT_SAMPLE_PERIOD_MS 则一并透传给车端
# (否则本脚本重启 agent 会把 set_sample_period.sh 设过的值悄悄打回 4.0)。
SP_MS="${CAR_AGENT_SAMPLE_PERIOD_MS:-4.0}"
EXP_DIV=$(awk -v h="$HZ" -v m="$SP_MS" 'BEGIN{d=int(h*m/1000+0.5); if(d<1)d=1; print d}')

echo "══════════════════════════════════════════════════════"
echo " 切换六车主循环频率 -> ${HZ} Hz"
echo "   (loop_hz=${HZ}, sample_period_ms=${SP_MS} -> 预期 sample_divisor=${EXP_DIV})"
echo "══════════════════════════════════════════════════════"

FAIL=0
for N in $CARS; do
  IP=$(IP_OF $N)
  if ! ping -c1 -W1 "$IP" >/dev/null 2>&1; then
    printf "car%d @%s  ✗ 不在线(没开机 / 网络不通)\n" "$N" "$IP"; FAIL=1; continue
  fi

  # 一条 ssh 干完: 停旧 -> 清日志 -> 带环境变量起新的 -> 等日志出现 -> 回读
  # N / CAR_AGENT_LOOP_HZ / CAR_AGENT_SAMPLE_PERIOD_MS 通过 ssh 的环境前缀传进去,
  # here-doc 用引号定界(本地不展开)。
  res=$(timeout 90 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
        "car$N@$IP" "N=$N CAR_AGENT_LOOP_HZ=$HZ CAR_AGENT_SAMPLE_PERIOD_MS=$SP_MS bash -s" 2>/dev/null <<'EOS'
pkill -f "[d]istributed_car.launch"; pkill -f "[c]ar_agent"
sleep 1.5
if [ "$(pgrep -cf '[c]ar_agent')" != "0" ]; then echo "ERR 旧agent没停干净"; exit 0; fi
: > ~/logfile/agent$N.log
CAR_AGENT_LOOP_HZ="$CAR_AGENT_LOOP_HZ" CAR_AGENT_SAMPLE_PERIOD_MS="$CAR_AGENT_SAMPLE_PERIOD_MS" \
  setsid bash ~/run_agent$N.sh </dev/null >/dev/null 2>&1 &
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
  got_hz=$(printf '%s' "$cfg" | grep -o 'loop_hz=[0-9]*'             | head -1 | cut -d= -f2)
  got_sp=$(printf '%s' "$cfg" | grep -o 'sample_period_ms=[0-9.]*'   | head -1 | cut -d= -f2)
  got_dv=$(printf '%s' "$cfg" | grep -o 'sample_divisor=[0-9]*'      | head -1 | cut -d= -f2)

  if [ "${alive:-0}" = "1" ] && [ "${got_hz:-}" = "$HZ" ] && [ "${got_dv:-}" = "$EXP_DIV" ]; then
    printf "car%d @%s  ✓ loop_hz=%s  sample_period_ms=%s  sample_divisor=%s\n" \
      "$N" "$IP" "$got_hz" "$got_sp" "$got_dv"
  else
    printf "car%d @%s  ✗ 进程=%s  日志读到: %s   (期望 loop_hz=%s divisor=%s)\n" \
      "$N" "$IP" "${alive:-?}" "${cfg:-<空 — agent 没起来>}" "$HZ" "$EXP_DIV"
    printf "           查: ssh car%d@%s 'tail -20 ~/logfile/agent%d.log'\n" "$N" "$IP" "$N"
    FAIL=1
  fi
done

echo "──────────────────────────────────────────────────────"
if [ "$FAIL" = 0 ]; then
  echo "六车全部切到 ${HZ} Hz 并核对一致。桥与 natnet 未动, 无需重起。"
  echo
  echo "下一步:"
  echo "  * agent 刚重启, 使能标志是清零的 —— 到键盘终端重新按一次方向键它才会动"
  echo "    (↑ 同时是「使能 + 选上组」)。演示栈若已在跑, 不用重起。"
  echo "  * 跑完: 演示终端 Ctrl+C -> bash tools/collect_data.sh <标签>"
  echo "    (车上 carN.txt 会在下次重启 agent 时清空, 先收再切频率)"
else
  echo "⚠ 有车没切成功(上面标 ✗ 的)。先把那些车弄好再开始实验 ——"
  echo "  六台必须同频: 在线 agent 数与会话里的车数不一致时, 剩下的车会一直等不到采样(不动, 但不报错)。"
fi
exit $FAIL
