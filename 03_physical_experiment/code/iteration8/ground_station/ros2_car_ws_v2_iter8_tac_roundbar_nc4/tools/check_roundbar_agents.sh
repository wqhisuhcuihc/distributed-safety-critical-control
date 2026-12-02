#!/bin/bash
# check_roundbar_agents.sh — 逐车核对**起的是不是 _roundbar 那套 agent**(读车端 agentN.log 的启动行)
#
#   用法: bash tools/check_roundbar_agents.sh            # 六车
#         bash tools/check_roundbar_agents.sh 3 4        # 只看指定车号
#
# 为什么必须核: 本档与 --snap 用的是**同一话题、同一消息类型**(/Sync_tick 的 PoseArray 位置快照),
#   车端二进制却不同 ⇒ 起错族**不会报任何错**, 只会静默地少发一个 /round_doneN ——
#   而地面站正等它凑齐六份 ⇒ 表现是"**每一拍都靠 0.5 s 屏障超时兜底**"(车照走, 但一卡一卡),
#   现场很容易误判成"网络不好"。本脚本读的是 **agent 自己打的那行**(真值), 一眼定档。
#
#   判据(真值行 —— 本副本 agent 启动时会打这两行):
#     · ★ 轮次标志位(本副本新增): 每跑满**一整轮**(M 层)向 /round_done<N> 发一条 Int64(轮号)
#     · ★ 等待期 vsafe 心跳(本副本新增): idle_feed=开(默认) / ★关
#   ⇒ 两行都在 = 起对了(前一行还顺带证明发布器真绑到了 /round_done<N>);
#     只有 idle_feed 那行或两行都没有 = 起的是 fixed_snap 或别的族 ⇒ ✗
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"
CARS="${*:-1 2 3 4 5 6}"
echo "=== 车端 agent 启动行: 轮次标志位 / 等待期心跳(真值) ==="
bad=0; n_ok=0; n_off=0
for N in $CARS; do
  IP=192.168.1.$((70 + N))
  line=$(timeout 25 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP \
    "grep -m1 '轮次标志位' ~/logfile/agent$N.log 2>/dev/null; \
     grep -m1 '等待期 vsafe 心跳' ~/logfile/agent$N.log 2>/dev/null" 2>/dev/null | tr '\n' '|')
  if [ -z "$line" ]; then
    printf 'car%s  ? 读不到那两行(agent 没起过? 或起的是别的族) —— 看 ~/logfile/agent%s.log\n' "$N" "$N"
    bad=$((bad + 1)); continue
  fi
  topic=$(printf '%s' "$line" | sed -n 's/.*向 \(\/[^ ]*\) 发一条 Int64.*/\1/p')
  feed=$(printf '%s' "$line"  | sed -n 's/.*idle_feed=\([^ ]*\) .*/\1/p')
  [ -n "$topic" ] || topic='(没有"轮次标志位"那行 —— 不是 _roundbar 二进制!)'
  [ -n "$feed" ]  || feed='(没有"等待期心跳"那行)'
  case "${topic}|${feed}" in
    "/round_done$N|开(默认)") verdict='✅ 轮次屏障版(心跳开)'; n_ok=$((n_ok + 1)) ;;
    "/round_done$N|★关"*)     verdict='▷ 轮次屏障版但心跳关(A/B 腿)'; n_off=$((n_off + 1)) ;;
    "/round_done$N"*)         verdict='? 心跳那行没读到'; bad=$((bad + 1)) ;;
    *)                        verdict='✗ 不是 _roundbar 那套(起错族)'; bad=$((bad + 1)) ;;
  esac
  printf 'car%s  轮次话题=%-14s idle_feed=%-10s %s\n' "$N" "$topic" "$feed" "$verdict"
done
echo
echo "  小结: 轮次屏障版(心跳开) $n_ok 台 / 心跳关 $n_off 台 / 异常或读不到 $bad 台"
if [ "$bad" != 0 ]; then
  echo "  ⇒ ✗ 有车起错族或读不到真值 ⇒ **别按 ↑ 使能**: 先跑 bash tools/switch_car_program.sh roundbar 六台一起切"
  exit 1
fi
echo "  ⇒ ✓ 六台都是 _roundbar 那套(轮次标志位已绑到各自的 /round_doneN)"
exit 0
