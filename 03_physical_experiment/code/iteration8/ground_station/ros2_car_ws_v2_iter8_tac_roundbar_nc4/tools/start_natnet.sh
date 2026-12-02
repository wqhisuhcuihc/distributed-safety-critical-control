#!/bin/bash
# start_natnet.sh — 启动 natnet 并确认本次要用的刚体都在跟踪(在地面站执行)
#
# 用法:  bash tools/start_natnet.sh [刚体数]     # 默认 6 = car1..car6(本六车工作区)
#        bash tools/start_natnet.sh 6            # 六车实验: 要 car1..car6(ID 20~25)
#   ⚠ 本脚本是"先停后起"(每次调用都重启 natnet): 在 Motive 里改过刚体/资产后正需要这样(NatNet
#     的名字↔ID 映射只在启动时取一次), 但它要等 10~40 s。natnet 已经在跑、只是想开演示就别重跑。
#
# ⚠⚠ 千万不要传 server_address:=<IP>。
#   传了会走 SDK 里那条"直连"分支, 用 SDK 默认端口而不是 Motive 的实际端口, 报
#     Unable to connect to server. Error code: 3/6
#   不传时走 NatNet 的**服务器自动发现**(向广播地址发 0x0001, 谁应答就连谁), 能拿到
#   Motive 真实端口, 正常连上。**这正是换路由器 / 换 Motive 电脑 IP 之后什么都不用改的原因。**
#
# 换网络后连不上, 按这个顺序查:
#   ① ping <Motive IP>                                 # 通了才有下一步
#   ② 端口 445 开着 = Windows 在跑(2026-09-13 实测 Motive 电脑 = 192.168.1.7)
#   ③ 本脚本的"1510 探测" —— 有 ASCII "Motive" 回包 = NatNet 服务在
#   ④ 都没有 ⇒ 去 Windows 上启动 Motive、并开 Streaming(Broadcast Frame Data)
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
# shellcheck source=_demo_env.sh
source "$HERE/_demo_env.sh"

LOG=/tmp/natnet_run.log

# ---- 本次要几个刚体: 车 N 对应 Motive 刚体 ID 19+N(car1=20 … car6=25) ----
WANT=${1:-6}
case "$WANT" in ''|*[!0-9]*) WANT=6 ;; esac
IDHI=$((19 + WANT))                                    # 4 -> 23, 6 -> 25
if [ "$IDHI" -ge 25 ]; then IDRE='2[0-5]'; else IDRE="2[0-$((IDHI - 20))]"; fi

echo "════════ natnet 启动 ════════"
if pgrep -f "[n]atnet_node" >/dev/null 2>&1; then
  echo "  已有 natnet 在跑, 先停掉它"; pkill -f "[n]atnet_node"; sleep 1.5
fi

# ---- 先探一下 NatNet 服务在不在(纯只读, 5 秒) ----
python3 - <<'PY'
import socket, time
found = []
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
s.settimeout(2.5)
for dst in ("192.168.1.255", "255.255.255.255"):
    try: s.sendto(b"\x01\x00", (dst, 1510))
    except Exception: pass
t0 = time.time()
while time.time() - t0 < 2.5:
    try:
        d, a = s.recvfrom(8192)
        found.append((a[0], d, "".join(chr(c) if 32 <= c < 127 else "." for c in d)))
    except socket.timeout:
        break
s.close()
if found:
    for ip, raw, txt in found[:2]:
        # NatNet 4.x 的发现应答是个短确认包(实测 Motive 回 4 字节 0x64 00 00 00),
        # 不是老协议那段含 ASCII "Motive" 的服务器信息 —— 所以只判"有没有应答"。
        print(f"  ✓ NatNet 服务在 {ip} 有应答 ({len(raw)} 字节: {raw.hex()} 文本:'{txt}')")
else:
    print("  ✗ 广播 1510 没有应答 —— Motive 侧没在推流(启动 Motive 并开 Streaming)")
PY

echo
echo "  启动 natnet_node(自动发现, 不传任何地址参数)…"
rm -f "$LOG"
setsid nohup ros2 run natnet_client natnet_node > "$LOG" 2>&1 < /dev/null &

ok=0
for i in $(seq 1 14); do
  sleep 3
  if [ "$(grep -cE "RigidBody ID : $IDRE" "$LOG" 2>/dev/null)" -ge "$WANT" ]; then ok=1; break; fi
  if grep -qi "Timed out while trying to discover" "$LOG" 2>/dev/null; then break; fi
done

echo
if [ "$ok" = 1 ]; then
  echo "  ✓ 本次要的 $WANT 个刚体都在(车 N = ID 20~$IDHI):"
  grep -E "RigidBody ID : $IDRE" "$LOG" | sed 's/^/      /'
  echo
  echo "  位姿话题: /syx_car_1/pose_stamped .. /syx_car_${WANT}/pose_stamped"
  echo "  下一步: bash tools/read_poses.py          # 看当前世界坐标"
  echo "          bash tools/round_period_test.sh <标签>"
else
  echo "  ✗ 没拿到本次要的 $WANT 个刚体。日志尾部:"
  tail -12 "$LOG" | sed 's/^/      /'
  echo
  echo "  排查顺序(详见本脚本开头注释):"
  echo "    ① ping 192.168.1.7"
  echo "    ② Windows 上 Motive 是否已启动、Streaming 是否已开(Broadcast Frame Data)"
  echo "    ③ Motive 里 'syx car 1'..'syx car ${WANT}'(ID 20~$IDHI) 是否都在跟踪(不是被遮挡)"
  echo "       ⚠ natnet 对「本帧未被追踪」的刚体**静默跳过**: 话题在、发布者 1 个、但零消息。"
  echo "         只要有一台没位姿, 全队一个都不会动(采样屏障等不齐)。"
fi
