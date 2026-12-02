#!/bin/bash
# set_step_mode.sh — 新版程序内部的 step_mode 开关: paper(论文 W⁻¹) / const(旧常数 τ_λ=0.4)
#
#   bash tools/set_step_mode.sh                     # 只查看当前值(默认看 _step 那套, 不改)
#   bash tools/set_step_mode.sh paper               # 改成论文 W⁻¹(t_k) 步长
#   bash tools/set_step_mode.sh const               # 改成旧常数 τ_λ=0.4(原版行为, 但走新版二进制)
#   bash tools/set_step_mode.sh paper --no-restart  # 只改脚本不重启(下次起生效)
#   bash tools/set_step_mode.sh paper --no-restart --fixed    # ★ 操作【节拍版】那一套(_fixed)
#
# 做法: 改各车 **~/run_agentN<suf>.sh** 里 `step_mode:=` 的值 → 若该车正在跑**这一套**则重启它。
#   默认 <suf> = _step(论文步长版, 工作区 ~/car_side_ws_step); 加 --fixed 则 = _fixed
#   (固定采样周期节拍版, 工作区 ~/car_side_ws_fixed)。
#   ⚠ 只动被选中那一套的脚本; 车上原版 ~/run_agentN.sh / ~/car_side_ws 与**另一套**新版
#     (以及 ~/小车二代码)本脚本一个字都不改。
#   ⚠ 正跑**别的**版本的车上, 本脚本只改脚本文件、**不重启**(绝不能把正在跑的那个 agent
#     给重启了)—— 改动等 `switch_car_program.sh step|fixed` 切过去时自然生效。
#     (判据是 car_agent 二进制的真实路径, 不是 argv 里的字样 —— 见下。)
#   ⚠ 三套程序是互斥的(见 switch_car_program.sh 头部); 而 step_mode 是**新版内部**的开关:
#     想跟原版做 A/B, 用 `switch_car_program.sh orig` 对比 `... step` + `set_step_mode.sh const`
#     (后者等价: 同一套新版、常数步长)即可。
#   ⚠ **六台车必须同值**: 同一条链路两端的步长不同 ⇒ 两端 λ 序列各自跑偏, 迭代不再同步。
#   ⚠ 重启 agent 期间不发 vsafe, 桥 0.4 s watchdog 会清零 ⇒ 车停下; 切换前先按 BACKSPACE。
#   ⚠ 节拍版(_fixed)还有一条**与步长无关**的前提: 车要动, 地面站必须有 tick_host 在发
#     /Sync_tick。本脚本重启 agent 后车仍然不会自己动(没演示就没有节拍源) —— 那不是本脚本的事。
#   ⚠ 2026-09-14 修掉一个老 bug: 替换串 `step_mode=$MODE` 少了冒号 ⇒ 车端脚本变成
#     `step_mode=const`(缺 `:`), ros2 launch 直接以 "malformed launch argument" 退出,
#     现象是"agent 起了但 15 s 看不到节点"。现在替换串是 `step_mode:=$MODE`, 并且改之前
#     会先删掉历史坏行、改完自检行数(必须正好 1 行带冒号的)。
#   ⚠ 本脚本只操作真车, **不要**带 ROS_DOMAIN_ID=42 跑。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

SUF='_step'; WKNAME='car_side_ws_step'; WHO='步长版'
MODE=''
NOSTART=''
for a in "$@"; do
  case "$a" in
    paper|const) MODE="$a" ;;
    --no-restart) NOSTART=1 ;;
    --fixed) SUF='_fixed'; WKNAME='car_side_ws_fixed'; WHO='节拍版' ;;
    *) echo "未知参数: $a"; echo "用法: $0 [paper|const] [--no-restart] [--fixed]"; exit 1 ;;
  esac
done

for N in 1 2 3 4 5 6; do
  IP=192.168.1.$((70 + N))
  echo "########## car$N @ $IP ##########"
  timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=10 car$N@$IP "
    F=\$HOME/run_agent${N}${SUF}.sh
    [ -f \"\$F\" ] || { echo '   缺少 '\$F' —— 先跑 bash tools/deploy_car_side.sh 下发${WHO}(原版脚本 ~/run_agent$N.sh 与另一套脚本都不受影响)'; exit 1; }
    cur=\$(grep -o 'step_mode:=[A-Za-z]*' \"\$F\" | head -1 | cut -d= -f2)
    [ -n \"\$cur\" ] || cur='(未设置→agent 默认 paper)'
    # 当前跑的是哪一套: 看 car_agent 二进制的**真实路径**(三套前缀互不包含, 一目了然)
    p=\$(ps -eo args | grep '[l]ib/car_agent/car_agent ' | head -1)
    case \"\$p\" in
      *$WKNAME/install*) running_this=1 ;;
      '')                running_this=2 ;;
      *)                 running_this=0 ;;
    esac
    if [ -n '$MODE' ]; then
      sed -i '/^[[:space:]]*step_mode=[^:]/d' \"\$F\"      # ⚠ 先清历史坏行(缺冒号的那种)
      if grep -q 'step_mode:=' \"\$F\"; then
        sed -i 's/^[[:space:]]*step_mode:=[A-Za-z]*/  step_mode:=$MODE/' \"\$F\"
      else
        sed -i '/heading_offset_deg:=/a\\  step_mode:=$MODE \\\\' \"\$F\"
      fi
      nbad=\$(grep -c '^[[:space:]]*step_mode=' \"\$F\")
      ngood=\$(grep -c '^[[:space:]]*step_mode:=' \"\$F\")
      echo \"   ${WHO}脚本模式: \$cur -> \$(grep -o 'step_mode:=[A-Za-z]*' \"\$F\" | head -1 | cut -d= -f2)\"
      if [ \"\$ngood\" != 1 ] || [ \"\$nbad\" != 1 ]; then
        echo \"   ⚠ 脚本里 step_mode 行数异常(含冒号 \$ngood 行 / 含等号 \$nbad 行): 起 agent 前先看一眼 \$F\"
      fi
      if [ -z '$NOSTART' ] && [ \"\$running_this\" = 1 ]; then
        pkill -f '[d]istributed_car.launch' 2>/dev/null; sleep 1
        setsid bash \"\$F\" </dev/null >/dev/null 2>&1 &
        sleep 3
        n=\$(pgrep -f '[d]istributed_car.launch' | wc -l)
        echo \"   已重启${WHO}: 进程 \$n 个 \$([ \"\$n\" -gt 0 ] && echo OK || echo '⚠ 没起来, 看 ~/logfile/agent$N.log')\"
      elif [ -z '$NOSTART' ] && [ \"\$running_this\" = 0 ]; then
        echo \"   当前跑的是别的程序, **不重启**(改动只落在 ${WHO}脚本里, 切换后生效): \$(echo \$p | cut -c1-58)\"
      fi
    else
      mode='未运行'
      [ \"\$running_this\" = 1 ] && mode='★ 本套(${WHO})正在跑'
      [ \"\$running_this\" = 0 ] && mode=\"别的程序在跑: \$(echo \$p | cut -c1-48)\"
      echo \"   ${WHO}脚本($(basename \$F))模式: \$cur ; 当前: \$mode\"
    fi
  " 2>&1 | sed 's/^/  /'
done
[ -n "$MODE" ] && echo "六车 ${WHO}脚本已设为 step_mode=$MODE (启动日志里可复核 'step_mode=')"
exit 0
