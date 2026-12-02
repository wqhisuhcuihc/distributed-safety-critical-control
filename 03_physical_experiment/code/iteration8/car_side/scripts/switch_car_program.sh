#!/bin/bash
# switch_car_program.sh — 地面站一条命令: 让六台车跑哪一套程序(车上**三套并存**)
#
#   bash tools/switch_car_program.sh            # 只看六车当前在跑哪个 + 当前参数(不改任何东西)
#   bash tools/switch_car_program.sh fixed      # 切【固定采样周期 Δt 全局节拍版】
#   bash tools/switch_car_program.sh fixed_snap # 切【节拍版 + ★统一位置快照】(= 快照版车端)
#   bash tools/switch_car_program.sh roundbar   # 切【★★快照节拍版 + 轮次屏障冻结广播】(= 轮次屏障车端)
#   bash tools/switch_car_program.sh step       # 切【论文步长版】
#   bash tools/switch_car_program.sh orig       # 切回【原版】
#
# 三套程序在车上**并存**, 本脚本只做"停一个 agent、起另一个 agent":
#   - 原版:   ~/car_side_ws        + ~/run_agentN.sh        (常数步长 τ_λ, uk=Vector3, 无防死锁看门狗)
#   - 步长版: ~/car_side_ws_step   + ~/run_agentN_step.sh   (uk=Pose; 内部 step_mode 开关:
#              const = 常数步长 τ_λ / paper = 论文 W⁻¹ 每轮自适应)
#   - 快照版: ~/car_side_ws_fixed_snap + ~/run_agentN_fixed_snap.sh (uk=Pose/BEST_EFFORT;
#             **/Sync_tick 的载荷是 PoseArray 位置快照** —— 同一条消息里带六车**同一拍**的位置,
#             位置只有一个来源、不做任何补偿 ⇒ 六车对"谁和谁相连"的判断逐位相同。
#             ⚠ 与节拍版**话题类型不兼容**(PoseArray vs Int64): 混跑 = 快照版收不到节拍 = 车不动。
#             参数=第七批(Ds 0.72 / wifi 0.08 / K_a=K_b 0.435 / Limit 0.07 / M 9), Δt=0.1。
#   - 节拍版: ~/car_side_ws_fixed  + ~/run_agentN_fixed.sh  (uk=Pose; **采样时刻由地面站
#              tick_host 的 /Sync_tick 统一给出**, 每个节拍 = 一个采样周期: 先下发上一周期算出的
#              μ, 再采位姿开新周期 ⇒ 固定 Δt + 一拍延迟执行。算法本身与步长版逐字相同)
#   ⚠ 显示口径(2026-09-14 改): 不再把步长版一律印成"论文步长"(那是按**工作区路径**硬编码的
#     旧标签, 读不到 step_mode)。现在从 ~/run_agentN_step.sh 读真实 step_mode, 并显示 agent
#     **实际锁存**的 τ_λ(取自 agent 日志的"收到实验参数"行 ⇒ 你改了系数它就会跟着变)。
#   - **串口桥不动**: chassis_bridge 与工作区无关, 一直用车上原有的那份
#     (run_bridgeN.sh 里 source 的是 ~/car_side_ws, 三套程序跑的时候它都一样工作)。
#
# 与 tools/car_side_ctl.sh 的分工: 那个只管"起停 agent/桥"(脚本写死原版 ~/run_agentN.sh),
#   本脚本管"跑哪套程序", 起停的是三套里选中的那套。开关机后要拉起 agent 的日常操作
#   仍可用 car_side_ctl.sh start-all(拉起来的一定是原版; 想要新版就用本脚本 step|fixed)。
#   三套 agent 的进程名都是 car_agent, 所以 car_side_ctl.sh status 对三套都认。
#
# ⚠ **六台必须跑同一个程序**: 三套的 /uk_messageN 不完全兼容 —— 原版是 Vector3, 新版是 Pose;
#   而固定的节拍版还要求邻居的 uk 带**同一个周期号**(orientation.y)。混跑时邻居的 uk 一条也
#   认不了 ⇒ 采样/迭代屏障永不满足 ⇒ 车一动不动(安全, 但现象莫名)。所以本脚本按车循环前会
#   先检测、并在最后核对六台指纹是否一致。
# ⚠ 切换 = 停旧 agent + 起新 agent(约 3 s): 这期间 agent 不发 vsafe, 桥的 watchdog 会清零
#   ⇒ 车停下。切换前请先在地面站按 BACKSPACE, 并确认场地安全。
# ⚠ 切到 fixed 之后: **车动不动取决于地面站有没有 tick_host 在发 /Sync_tick**。节拍源缺席
#   (比如还在跑旧的地面站 launch)= 车一动不动(桥 watchdog 停车), 这不是车端故障。
#   判据: 车端日志 ~/logfile/agentN.log 里每个周期一行、没有"第一拍"行 = 一条节拍都没收到。
set -u
HERE="$(cd "$(dirname "$0")" && pwd)"   # 本工作区 tools/ 绝对路径(下面读 goal_host 的 τ_λ 默认值用)
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

MODE=${1:-status}
case "$MODE" in status|orig|step|fixed|fixed_snap|roundbar) ;; *) echo "用法: $0 [status|orig|step|fixed|fixed_snap|roundbar]"; exit 1;; esac

# 模式 -> 脚本后缀 / 工作区名
case "$MODE" in
  orig)  SUF='';       WSNAME='car_side_ws' ;;
  step)  SUF='_step';  WSNAME='car_side_ws_step' ;;
  fixed) SUF='_fixed'; WSNAME='car_side_ws_fixed' ;;
  fixed_snap) SUF='_fixed_snap'; WSNAME='car_side_ws_fixed_snap' ;;
  roundbar)   SUF='_roundbar';   WSNAME='car_side_ws_roundbar' ;;
              # ★轮次屏障: 与 fixed_snap 同一套快照消费逻辑, 但**节拍由六车轮次标志位触发**
              #   (每跑满一轮往地面站报轮号, 收齐才发下一拍, 且该拍位置**冻结不再更新**)。
              #   ⚠ 与 fixed_snap 话题名/类型兼容但**不通用**: 都是 /Sync_tick(PoseArray),
              #   但轮次屏障的地面站要在同一轮里收齐六份 /round_done; 车端与地面站必须同族。
esac

fingerprint() {   # $1=车号 -> 打印"跑的是哪个程序 + 当前参数"
  # 判据(2026-09-14 修): 看 **car_agent 节点二进制的真实路径** ——
  #   节拍版 = ~/car_side_ws_fixed/install/... , 步长版 = ~/car_side_ws_step/install/... ,
  #   原版 = ~/car_side_ws/install/... , 一目了然(三个前缀互不包含, 不会误匹配)。
  #   ⚠ 曾经用 grep 'step_mode=' 去匹配 launch 命令行, 那是**错的**: launch 的实参写作
  #     step_mode:=paper(冒号等号), 只有日志里才写作 step_mode=paper(等号) ——
  #     于是车在跑新版时永远匹配不到, 一律误报成原版(2026-09-14 六车切换时踩到)。
  # 步长(2026-09-14 加): m = 车端脚本里真实的 step_mode; t = agent 实际锁存的 τ_λ
  #   (agent 只在收到第一条 /Target_pose 时锁存参数 ⇒ 未起过演示时日志里没有这行, 显示 ?)。
  # 节拍(2026-09-16 加): tk = _fixed 脚本里订的节拍话题; 末位 = 该车日志里"第一拍"行的条数
  #   (>0 说明真的收到过 /Sync_tick 并开过周期)。
  timeout 30 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$1@192.168.1.$((70 + $1)) "
    p=\$(ps -eo args | grep '[l]ib/car_agent/car_agent ' | head -1)
    m=\$(grep -m1 '^[[:space:]]*step_mode:=' ~/run_agent'$1'_step.sh 2>/dev/null | sed 's/.*step_mode:=[[:space:]]*//; s/[^A-Za-z].*//')
    tk=\$(grep -m1 'tick_topic:=' ~/run_agent'$1'_fixed.sh 2>/dev/null | sed 's/.*tick_topic:=[[:space:]]*//; s/[^/A-Za-z0-9_].*//')
    t=\$(grep -m1 '收到实验参数' ~/logfile/agent'$1'.log 2>/dev/null | sed -n 's/.*tau=\([0-9][0-9.]*\).*/\1/p')
    [ -n \"\$t\" ] || t='?(未锁存)'
    nfirst=\$(grep -ac '第一拍' ~/logfile/agent'$1'.log 2>/dev/null)
    case \"\$p\" in
      *car_side_ws_roundbar/install*)
        echo \"轮次屏障版[★★快照节拍版 + **轮次屏障冻结广播**: 每跑满 M 层向地面站报轮号(/round_done'$1'), 六车收齐才发下一拍且那一拍位置**冻结**; 位置仍单来源零补偿; 已开周期 \$nfirst 次; uk=Pose/BEST_EFFORT]\" ;;
      *car_side_ws_fixed_snap/install*)
        echo \"快照节拍版[★统一位置快照: 同一条 \${tk:-?} 里带六车**同一拍**的位置, 位置单来源零补偿 ⇒ 连接判断逐位一致; 已开周期 \$nfirst 次; uk=Pose/BEST_EFFORT]\" ;;
      *car_side_ws_fixed/install*)
        echo \"节拍版[固定采样周期 Δt: 每收到一次 \${tk:-?} 算一个周期, 下发推迟一拍; 已开周期 \$nfirst 次; uk=Pose]\" ;;
      *car_side_ws_step/install*)
        if [ \"\$m\" = paper ]; then echo \"步长版[paper 论文 W⁻¹ 每轮自适应, τ_λ 兜底=\$t, uk=Pose]\"
        else echo \"步长版[const 常数步长 τ_λ=\$t, uk=Pose]\"; fi ;;
      *car_side_ws/install*) echo \"原版[常数步长 τ_λ=\$t, uk=Vector3]\" ;;
      '')                    echo '未运行' ;;
      *)                     echo \"未知:\$(echo \$p | cut -c1-60)\" ;;
    esac
  " 2>/dev/null
}

if [ "$MODE" = status ]; then
  echo "=== 六车当前状态(只读) ==="
  for N in 1 2 3 4 5 6; do
    IP=192.168.1.$((70 + N))
    fp=$(fingerprint $N); [ -n "$fp" ] || fp='? (SSH 不通)'
    info=$(timeout 25 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP '
      printf "car_side_ws:%s  _step:%s  _fixed:%s  _fixed_snap:%s  _roundbar:%s  脚本(原/_step/_fixed/_fixed_snap/_roundbar):%s/%s/%s/%s/%s  bridge:%s个  K_b钉=%s" \
        "$([ -d ~/car_side_ws ] && echo 有 || echo 无)" \
        "$([ -d ~/car_side_ws_step ] && echo 有 || echo 无)" \
        "$([ -d ~/car_side_ws_fixed ] && echo 有 || echo 无)" \
        "$([ -d ~/car_side_ws_fixed_snap ] && echo 有 || echo 无)" \
        "$([ -d ~/car_side_ws_roundbar ] && echo 有 || echo 无)" \
        "$([ -f ~/run_agent'$N'.sh ] && echo 有 || echo 无)" \
        "$([ -f ~/run_agent'$N'_step.sh ] && echo 有 || echo 无)" \
        "$([ -f ~/run_agent'$N'_fixed.sh ] && echo 有 || echo 无)" \
        "$([ -f ~/run_agent'$N'_fixed_snap.sh ] && echo 有 || echo 无)" \
        "$([ -f ~/run_agent'$N'_roundbar.sh ] && echo 有 || echo 无)" \
        "$(pgrep -f "[c]hassis_bridge" | wc -l)" \
        "$(sed -n "1p" ~/kb_override.txt 2>/dev/null | tr -d " \t\r" | grep . || echo "（无文件）")"
    ' 2>/dev/null)
    printf 'car%s @ %-14s  %-46s %s\n' "$N" "$IP" "$fp" "${info:-? (SSH 不通)}"
  done
  # ---- 常数步长系数 τ_λ: 上面每台的方括号里是 **agent 实际锁存**的值(真值);
  #      这里再给出地面站**将要下发**的默认值, 两者不一致 = 改了系数但没重启 agent。 ----
  GH="$HERE/../src/ground_station/src/goal_host.cpp"
  TAU_GS='?'
  if [ -f "$GH" ]; then
    TAU_GS=$(grep -m1 'declare_parameter<double>("tau_lambda"' "$GH" | sed 's/.*tau_lambda", *//; s/).*//')
    [ -n "$TAU_GS" ] || TAU_GS='?'
  fi
  echo
  echo "常数步长 τ_λ: 地面站本工作区默认值 = ${TAU_GS}   ($(basename "$(dirname "$HERE")")/src/ground_station/src/goal_host.cpp)"
  echo "  · const 模式下: 自身步长恒 1.0, 链路步长 = τ_λ; 改系数=改上面那个默认值, 或起动时 -p tau_lambda:=X"
  echo "  · ⚠ 改完必须重启 agent(switch_car_program.sh step)才生效: agent 只在收到第一条 /Target_pose"
  echo "    时锁存参数(car_agent.cpp:499-507), 只重启地面站、不重启 agent 的话车端仍用旧值。"
  echo
  echo "固定采样周期 Δt: 由地面站 tick_host 的 period 决定 —— 真机改 distributed_demo.launch.py 的"
  echo "  tick_period, 离线改 distributed_rehearsal.launch.py 的同名参数(都是 launch 参数, 不用重编译)。"
  echo
  echo "  · 车端「收到一次节拍算一个周期」, 所以 Δt 是采样周期的**上界**(漏一节拍 = 2Δt);"
  echo "    又必须明显小于底盘桥的 0.4 s 看门狗(经验值 ≤ 0.25 s)。"
  echo "  · Δt 够不够跑完 M 层, 看车端 ~/logfile/carN_cycle.txt 的 levels 列(= 每周期实际完成层数,"
  echo "    应等于 M); 本机可跑 python3 tools/cycle_report.py 汇总(见其 -h)。"
  echo
  echo "K_b(= 论文 alpha, 没有协议槽 ⇒ 只能由车端钉): 上面每台车的 「K_b钉=」就是车上的"
  echo "  ~/kb_override.txt —— run_agentN_fixed.sh 启动时读它, 传给 launch 的 k_b_override。"
  echo "  · 改它: bash tools/set_kb_override.sh <值>(写完**必须重启 agent** 才生效, exp.sh 第 4a 步已自动做);"
  echo "    只影响 _fixed 这套; 步长版/原版脚本不读这个文件。"
  echo "  · 真值判据: 使能后车端 ~/logfile/agentN.log 里 '收到实验参数' 那行的 K_b=。"
  echo "切换: bash tools/switch_car_program.sh fixed   (或 step / orig / 不带参数=本状态)"
  exit 0
fi

echo "=== 六车切到【$MODE】($WSNAME) ==="
for N in 1 2 3 4 5 6; do
  IP=192.168.1.$((70 + N))
  echo "########## car$N @ $IP ##########"
  timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP "
    S=\$HOME/run_agent${N}${SUF}.sh
    [ -f \"\$S\" ] || { echo '   ⚠ 缺少 '\$S' —— 先跑 deploy_car_side.sh (原版脚本是 ~/run_agent${N}.sh)'; exit 1; }
    pkill -f '[d]istributed_car.launch' 2>/dev/null; sleep 1
    s=\$(pgrep -f 'lib/car_age[n]t/car_agent --ros-args' | wc -l)
    if [ \"\$s\" != 0 ]; then
      pkill -f 'lib/car_age[n]t/car_agent --ros-args'; sleep 1
      echo \"   清掉 \$s 个残留 car_agent 节点(launch 没带走, 否则会两个 agent 抢同一话题)\"
    fi
    k=\$(pgrep -f '[d]istributed_car.launch' | wc -l)
    if [ \"\$k\" != 0 ]; then echo \"   ⚠ 旧 agent 还有 \$k 个没退, 本次不启动新进程\"; exit 1; fi
    setsid bash \"\$S\" </dev/null >/dev/null 2>&1 &
    sleep 3
    # 起后自检: 等节点真的挂上(轮询 ~15 s), 用**二进制路径**判定跑的是哪套
    # (别再用 grep 'step_mode=' 匹配 argv —— launch 实参是 step_mode:=paper, 匹配不上)
    ok=''
    for i in \$(seq 1 15); do
      sleep 1
      np=\$(ps -eo args | grep '[l]ib/car_agent/car_agent ' | head -1)
      case \"\$np\" in
        *car_side_ws_fixed_snap/install*|*car_side_ws_roundbar/install*|*car_side_ws_fixed/install*|*car_side_ws_step/install*|*car_side_ws/install*) ok=\$np; break ;;
      esac
    done
    if [ -z \"\$ok\" ]; then
      echo '   ⚠ 起了但没看到 car_agent 节点(15 s) —— 看 ~/logfile/agent'${N}'.log'
      ps -eo args | grep '[d]istributed_car.launch' | cut -c1-80 | sed 's/^/      /'
      exit 1
    fi
    case \"\$ok\" in
      *car_side_ws_roundbar/install*)
        echo '   ✅ 已起: ★★轮次屏障版(统一位置快照 + **节拍由六车轮次标志位触发**)'
        echo '      ⚠ 车要动, 地面站必须是**本工作区**的 tick_host(轮次屏障模式, 订 /round_done1..6);'
        echo '        跑固定 Δt 的旧节拍源 = 屏障永不满足/来源不对 = 车停着不动(不是故障)' ;;
      *car_side_ws_fixed_snap/install*)
        echo '   ✅ 已起: 快照节拍版(统一位置快照 + 固定周期 Δt), 节拍话题 /Sync_tick(PoseArray)'
        echo '      ⚠ 车要动, 地面站必须是**本工作区**的 tick_host(发 PoseArray 快照);'
        echo '        跑旧地面站(发 Int64)= 车端收不到节拍 = 车停着不动(不是故障)' ;;
      *car_side_ws_fixed/install*)
        tk=\$(grep -m1 'tick_topic:=' \"\$S\" | sed 's/.*tick_topic:=[[:space:]]*//; s/[^/A-Za-z0-9_].*//')
        echo \"   ✅ 已起: 节拍版(固定采样周期 Δt), 订的节拍话题 \${tk:-/Sync_tick}\"
        echo '      ⚠ 车要动, 地面站必须有 tick_host 在发这条节拍; 没有 = 车停着不动(不是故障)' ;;
      *car_side_ws_step/install*)
        m=\$(grep -m1 '^[[:space:]]*step_mode:=' \"\$S\" 2>/dev/null | sed 's/.*step_mode:=[[:space:]]*//; s/[^A-Za-z].*//')
        echo \"   ✅ 已起: 步长版, step_mode=\${m:-?} (\$([ \"\$m\" = paper ] && echo '论文 W⁻¹ 每轮自适应' || echo '常数步长, 系数 τ_λ 见下方指纹复核'), uk=Pose)\" ;;
      *)  echo '   ✅ 已起: 原版(常数步长, uk=Vector3)' ;;
    esac
    echo \"   节点 pid \$(ps -eo pid,args | grep '[l]ib/car_agent/car_agent ' | head -1 | awk '{print \$1}'); bridge \$(pgrep -f '[c]hassis_bridge' | wc -l) 个(未动)\"
  " 2>&1 | sed 's/^/  /'
done

echo
echo "=== 指纹复核(同一次实验里所有车必须一致) ==="
for N in 1 2 3 4 5 6; do printf 'car%s: %s\n' "$N" "$(fingerprint $N)"; done
