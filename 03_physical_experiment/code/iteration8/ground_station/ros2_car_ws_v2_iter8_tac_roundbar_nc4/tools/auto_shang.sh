#!/bin/bash
# auto_shang.sh — 自动驶向【上】组(方向键 ↑ 对应的目标组)
#
#   bash tools/auto_shang.sh                    # ENTER 上电 → 驶向【上】组 → 停
#   bash tools/auto_shang.sh --hold 80          # 每组多留一会儿(默认 60 s)
#   bash tools/auto_shang.sh --then <组>        # 到【上】后再驶向另一组
#   bash tools/auto_shang.sh --keep             # 结束时不停车(保持使能)
#   bash tools/auto_shang.sh --expect 12        # 订阅端数(默认 12 = 6 agent + 6 桥)
#
# 组名: shang 上 / xia 下 / zuo 左 / you 右
# 两个常用连跑: bash tools/auto_you.sh --then zuo    (= 右→左)
#               bash tools/auto_shang.sh --then xia  (= 上→下)
#
# 全程不用手动按键; 结束时打印六车的起点/终点/终点误差。详见 auto_drive_lib.sh 文件头。
set -eu
source "$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)/auto_drive_lib.sh"
case "${1:-}" in
  -h|--help)
    cat <<'EOT'
用法: bash tools/auto_shang.sh [选项]

  ENTER 上电 → 驶向【上】组 → 停下来, 全程不用手动按键。

选项(都可以不给):
  --then <组>       到了【上】之后再驶向另一组(组名: shang 上 / xia 下 / zuo 左 / you 右)
  --hold 秒         每组停留多久(默认 60 s; 按 Limit 0.07 m/s、场地对角 ~5 m ⇒ 约 70 s)
  --expect N        等几个订阅端匹配上再发键(真机默认 12 = 6 agent + 6 桥; 离线仿真 7)
  --keep            结束时**不**发 BACKSPACE(六车保持使能停在终点)
  --wait-start 秒   使能后等多久再逐车核对日志(默认 5)

常用连跑:
  bash tools/auto_you.sh --then zuo      # 右 → 左
  bash tools/auto_shang.sh --then xia    # 上 → 下

结束时打印六车的起点/终点/终点误差(读车端 ~/logfile/carN.txt, 与目标表直接比)。
详见 tools/auto_drive_lib.sh 文件头(为什么要常驻按键进程、为什么逐车核对后补发)。
EOT
    exit 0 ;;
esac
auto_drive_run shang "$@"
