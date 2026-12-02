#!/bin/bash
# ============================================================================
# car_power.sh — 六台车的远程开关机(不用接显示器/键盘)
#
# 用法(在地面站本机跑):
#   bash tools/car_power.sh status            # 六台在线情况(可 ssh 吗)
#   bash tools/car_power.sh off               # 优雅关机(全部)  ← 今天就能用
#   bash tools/car_power.sh off 2 3           # 只关 car2 car3
#   bash tools/car_power.sh reboot            # 重启(全部)
#   bash tools/car_power.sh macs              # 采集六台有线网口 MAC(每台在线时采集一次)
#   bash tools/car_power.sh wake              # 网络唤醒(有线, 需要网线插着 + BIOS 已开 WOL)
#   bash tools/car_power.sh schedule-off 08:30  # 现在关机, 到点自己开机(走 RTC 闹钟)
#   bash tools/car_power.sh setup-wol         # 在车上打开网卡唤醒并做成开机自动生效
#
# 六台车是 M6S(N150)迷你主机: 有线口 enp2s0(现在没插网线), 无线 wlp1s0 在用。
#   * 无线口不支持网络唤醒(WoWLAN 也只能从睡眠唤醒, 从"关机"唤醒要 BIOS 配合)——
#     所以 wake 只能走有线, 得插网线。
#   * 没插网线时开机用两条路: ① 智能插排 + BIOS "上电自启"(最省事, 推荐);
#     ② RTC 定时开机(schedule-off, 零硬件但要 BIOS 支持)。
# ============================================================================
set -u
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WS="$(cd "$HERE/.." && pwd)"
PASS="${TAC_CAR_PASSWORD:?Set TAC_CAR_PASSWORD before running this script}"
MACFILE="${TAC_CAR_MACS_FILE:-$HERE/car_macs.txt}"
SUBNET=192.168.1

say() { printf '%s\n' "$*"; }
die() { printf '❌ %s\n' "$*" >&2; exit 1; }

# 车号 -> 参数(与其它工具一致)
ip_of() { echo "$SUBNET.$((70 + $1))"; }
user_of() { echo "car$1"; }
ssh_of() { echo "sshpass -p $PASS ssh -o StrictHostKeyChecking=no -o ConnectTimeout=5 $(user_of "$1")@$(ip_of "$1")"; }
# 车上的 sudo(使用 TAC_CAR_PASSWORD; -p '' 不打印提示)
sudo_s() { echo "echo $PASS | sudo -S -p '' $*"; }

cars_arg() {                     # 取参数里的车号; 没给就全六台
  if [ $# -gt 0 ]; then echo "$@"; else echo "1 2 3 4 5 6"; fi
}

online() { ping -c1 -W1 "$(ip_of "$1")" >/dev/null 2>&1; }

cmd_status() {
  for n in 1 2 3 4 5 6; do
    if online "$n"; then
      if $(ssh_of "$n") true </dev/null 2>/dev/null; then
        printf "car%d %-15s 在线, ssh 可用\n" "$n" "$(ip_of "$n")"
      else
        printf "car%d %-15s 能 ping 通, 但 ssh 不通(没开机? 或 ssh 服务没起)\n" "$n" "$(ip_of "$n")"
      fi
    else
      printf "car%d %-15s 不在线(=已关机, 或网线/WiFi 断了)\n" "$n" "$(ip_of "$n")"
    fi
  done
}

cmd_off() {                      # 优雅关机
  for n in $(cars_arg "$@"); do
    online "$n" || { say "car$n 不在线, 跳过"; continue; }
    say "关机 car$n …"
    $(ssh_of "$n") "$(sudo_s shutdown -h now)" </dev/null 2>/dev/null
  done
  say "已发出关机指令(10~20 s 后断电; 想立刻确认可以 ping 一下)"
}

cmd_reboot() {
  for n in $(cars_arg "$@"); do
    online "$n" || { say "car$n 不在线, 跳过"; continue; }
    say "重启 car$n …"
    $(ssh_of "$n") "$(sudo_s reboot)" </dev/null 2>/dev/null
  done
}

cmd_macs() {                     # 采集有线网口 MAC(网络唤醒要用)
  mkdir -p "$(dirname "$MACFILE")"
  : > "$MACFILE.tmp"
  for n in 1 2 3 4 5 6; do
    m=""
    if online "$n" && $(ssh_of "$n") true </dev/null 2>/dev/null; then
      m=$($(ssh_of "$n") 'cat /sys/class/net/enp2s0/address 2>/dev/null' </dev/null 2>/dev/null | tr -d '\r\n ')
    fi
    if [ -n "$m" ]; then
      printf "car%d %s\n" "$n" "$m" >> "$MACFILE.tmp"
      printf "car%d %s\n" "$n" "$m"
    else
      grep -E "^car$n " "$MACFILE" 2>/dev/null >> "$MACFILE.tmp"
      say "car$n 取不到(不在线)—— 保留旧值(若有)"
    fi
  done
  mv "$MACFILE.tmp" "$MACFILE"
  say "已写入 $MACFILE(缺的车等它在线时再跑一次 macs)"
}

wol_one() {                      # 纯 python 发 magic packet, 不依赖 wakeonlan 包
  python3 - "$1" "$2" <<'PY'
import socket, sys
mac = sys.argv[1].replace(':', '').replace('-', '').replace('.', '')
if len(mac) != 12:
    sys.exit('MAC 不对: ' + sys.argv[1])
pkt = b'\xff' * 6 + bytes.fromhex(mac) * 16
s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
s.setsockopt(socket.SOL_SOCKET, socket.SO_BROADCAST, 1)
for dst in ('192.168.1.255', '255.255.255.255', sys.argv[2]):
    for _ in range(3):
        s.sendto(pkt, (dst, 9))
        s.sendto(pkt, (dst, 7))
PY
}

cmd_wake() {
  [ -f "$MACFILE" ] || die "没有 MAC 表: $MACFILE —— 先在每台车在线时跑: bash tools/car_power.sh macs, 或设置 TAC_CAR_MACS_FILE"
  for n in $(cars_arg "$@"); do
    m=$(awk -v c="car$n" '$1==c{print $2}' "$MACFILE")
    [ -n "$m" ] || { say "car$n 没有 MAC 记录, 跳过"; continue; }
    if online "$n"; then say "car$n 已经在线, 跳过"; continue; fi
    say "唤醒 car$n ($m) …"
    wol_one "$m" "$(ip_of "$n")" || say "  发包失败"
  done
  say "等 30~60 s 再 status。没醒的话查三点: ① 网线插着吗(现在六台的有线口都是 down)② BIOS 里"
  say "  Wake on LAN / Power On by PCI-E 开了吗 ③ 车上 WOL 标志是不是 g(跑 setup-wol)"
}

cmd_schedule_off() {             # 现在关机, 到点用 RTC 闹钟自己开机
  local hhmm="${1:-}"; shift || true
  [ -n "$hhmm" ] || die "用法: car_power.sh schedule-off HH:MM(例如 08:30; 取下一个该时刻)"
  for n in $(cars_arg "$@"); do
    online "$n" || { say "car$n 不在线, 跳过"; continue; }
    local ep
    ep=$($(ssh_of "$n") "date -d 'today $hhmm' +%s 2>/dev/null || date -d '$hhmm' +%s" </dev/null 2>/dev/null | tr -d '\r')
    [ -n "$ep" ] || { say "car$n 取时间失败, 跳过"; continue; }
    # 今天那个时刻已过就加一天(用车上自己的时钟判断, 免得地面站/车时钟不一致)
    ep=$($(ssh_of "$n") "t=\$(date -d 'today $hhmm' +%s); [ \$t -le \$(date +%s) ] && t=\$(date -d 'tomorrow $hhmm' +%s); echo \$t" </dev/null 2>/dev/null | tr -d '\r')
    say "car$n: 关机, 定时 $(date -d "@$ep" '+%m-%d %H:%M') 自动开机"
    $(ssh_of "$n") "$(sudo_s rtcwake -m off -t $ep)" </dev/null 2>/dev/null
  done
  say "注意: 这条依赖 BIOS 支持 RTC 唤醒(Wake system from S5 / RTC Alarm Power On)。"
  say "      第一次用先在**一台**上试: 定时 3 分钟后开机, 看它会不会自己起来。"
}

cmd_setup_wol() {                # 打开网卡唤醒(重启后仍生效), 并提示 BIOS 设置
  for n in $(cars_arg "$@"); do
    online "$n" || { say "car$n 不在线, 跳过"; continue; }
    say "car$n: 打开 enp2s0 的 magic-packet 唤醒"
    $(ssh_of "$n") "$(sudo_s ethtool -s enp2s0 wol g)" </dev/null 2>/dev/null
    $(ssh_of "$n") "$(sudo_s bash -c 'printf \"[Unit]\nDescription=Enable WoL on enp2s0\nAfter=network.target\n\n[Service]\nType=oneshot\nExecStart=/usr/sbin/ethtool -s enp2s0 wol g\nRemainAfterExit=yes\n\n[Install]\nWantedBy=multi-user.target\n\" > /etc/systemd/system/wol-enp2s0.service && systemctl enable --now wol-enp2s0.service')" </dev/null 2>/dev/null
    say "   现在状态: $($(ssh_of "$n") "echo $PASS | sudo -S -p '' ethtool enp2s0 | grep -i 'wake-on'" </dev/null 2>/dev/null | tr -d '\r')"
  done
  say "还要在 BIOS 里开: Wake on LAN / Power On by PCI-E(=由网卡唤醒), 并且关掉 Deep Sleep/ErP"
  say "这类选项; 然后把网线插上(载波要起来), 断电状态下才能被 magic packet 唤醒。"
}

case "${1:-}" in
  status)       shift; cmd_status ;;
  off|shutdown) shift; cmd_off "$@" ;;
  reboot)       shift; cmd_reboot "$@" ;;
  macs)         shift; cmd_macs ;;
  wake|wol)     shift; cmd_wake "$@" ;;
  schedule-off) shift; cmd_schedule_off "$@" ;;
  setup-wol)    shift; cmd_setup_wol "$@" ;;
  *)
    sed -n '2,20p' "$0" | sed 's/^# \{0,1\}//'
    exit 1 ;;
esac
