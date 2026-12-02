#!/bin/bash
# set_kb_override.sh — 把 **K_b(= 论文 alpha)** 写到六台车上, 不改代码、不重编译、不重新下发工作区
#
#   bash tools/set_kb_override.sh                          # 只读: 六车当前钉的 K_b + 两个脚本族是否读它
#   bash tools/set_kb_override.sh 0.52                     # 写 0.52 到六车 ~/kb_override.txt(不重启)
#   bash tools/set_kb_override.sh 0.52 --restart step      # 写完顺手重启「固定迭代次数版」agent
#   bash tools/set_kb_override.sh 0.52 --restart fixed     # 写完顺手重启「固定节拍版」agent
#   bash tools/set_kb_override.sh 0.52 --restart            # 不带族名 ⇒ 用本工作区支持的那一套
#
# 为什么需要它(K_b 为什么特殊):
#   /Target_pose 协议里的参数槽只有 {lambda, tau, Ds, wifi} 与 {K_a, Maxiter, Limit, 0} ——
#   **K_b 没有槽**。论文的 alpha 在代码里是分开的两支系数: dist>Ds 支用 K_a(地面站下发),
#   dist<Ds 支用 K_b。所以 K_b 只能由**车端 launch 的 k_b_override 参数**钉住; 不钉的话
#   agent 会自动取 Maxiter 槽值(= 迭代层数 5/6/7/11...), 那是错的。
#   以前改它必须重编 + 重新下发整个车端工作区; 现在车端 ~/run_agentN_{step,fixed}.sh 启动时读
#   车上的 ~/kb_override.txt 传进去 ⇒ **改一个文件就行**(本脚本干的就是这件事)。
#
# ⚠⚠ 两个脚本族**共用同一个 ~/kb_override.txt**, 谁最后跑就留下谁的值 ⇒
#     换实验场景时**每次都必须重写它**(exp.sh 的第 4a 步就是干这件事; 漏了的话上一批的
#     alpha 会静默泄漏给下一次实验, 而日志里只看得到 "K_b=0.5" 这种 %.1f 的含糊值)。
#     `--restart` 只重启**一个**族; 另一个族要等它自己被 switch 起来时才读这个文件。
#
# 生效时机(重要):
#   run_agentN_*.sh 只在**启动那一刻**读这个文件 ⇒ 写完**必须重启 agent** 才生效。
#   顺序: 本脚本 → switch_car_program.sh {step|fixed}(exp.sh 的第 4 步就是这么排的)。
#   验证: 使能六车后, 车端 ~/logfile/agentN.log 里 "收到实验参数" 那行的 K_b= 就是真值
#         (agent 只在收到第一条 /Target_pose 时锁存; ⚠ 日志用 %.1f 打印, 0.52 会显示成 0.5)。
#
# 覆盖范围: **_step(固定迭代次数版)与 _fixed(固定节拍版)两套都读这个文件**;
#   原版 ~/run_agentN.sh 不读(它的 K_b 由原版 launch 的默认值决定) ⇒ 原版实验不受本脚本影响。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"
HERE="$(cd "$(dirname "$0")" && pwd)"
WS="$(cd "$HERE/.." && pwd)"

RESTART=0
FAMILY=''
POS=()
for a in "$@"; do
  case "$a" in
    --restart)   RESTART=1 ;;
    --restart=*) RESTART=1; FAMILY="${a#--restart=}" ;;
    -h|--help)   sed -n '1,32p' "$0"; exit 0 ;;
    *)           POS+=("$a") ;;
  esac
done
# 位置参数: <值> [step|fixed] —— 第二个只有配了 --restart 才有意义(写作 `0.52 --restart step`)。
VAL="${POS[0]:-}"
if [ "${#POS[@]}" -gt 1 ]; then
  if [ "$RESTART" != 1 ]; then
    echo "✗ 多了参数 '${POS[1]}' —— 族名只在 --restart 之后才有意义(例: 0.52 --restart step)。"
    exit 1
  fi
  [ -z "$FAMILY" ] && FAMILY="${POS[1]}"
fi
if [ "${#POS[@]}" -gt 2 ]; then echo "✗ 参数太多: $*"; exit 1; fi

# ---- 本工作区的 switch_car_program.sh 认哪些族 ⇒ 决定 --restart 的默认 ----
SW="$HERE/switch_car_program.sh"
HAS_STEP=0; HAS_FIXED=0
if [ -f "$SW" ]; then
  grep -qE '^[[:space:]]*[^#]*status\|step\)|status\|orig\|step\)' "$SW" && HAS_STEP=1
  grep -qE 'status\|[a-z|]*fixed' "$SW" && HAS_FIXED=1
fi
if [ "$RESTART" = 1 ] && [ -z "$FAMILY" ]; then
  if   [ "$HAS_FIXED" = 1 ]; then FAMILY=fixed
  elif [ "$HAS_STEP"  = 1 ]; then FAMILY=step
  fi
fi
case "$FAMILY" in
  ''|step|fixed) ;;
  *) echo "✗ --restart 只接受 step 或 fixed, 收到 '$FAMILY'"; exit 1 ;;
esac

CARS="1 2 3 4 5 6"

# ---- 校验给的值(小数; 允许 -1 = "回到自动 = Maxiter 槽", 与 launch 参数同语义) ----
if [ -n "$VAL" ]; then
  if [ "$(awk -v v="$VAL" 'BEGIN{
        if (v ~ /^-?[0-9]*\.?[0-9]+$/ && v+0 > -2 && v+0 < 10) print 1; else print 0 }')" != 1 ]; then
    echo "✗ K_b 只接受 (0,10) 内的小数(例 0.52), 或 -1 = 回到「自动 = Maxiter 槽」。收到 '$VAL'。"
    exit 1
  fi
fi

# 车端那段远程脚本: 逐族报 "读文件/旧脚本不读"。$1 = 车号。
#   ⚠ 用 grep -c 判"脚本里提没提 kb_override.txt", 用 grep -o 'KB=[0-9.]+' 抠烘焙的兜底值。
REMOTE_STATE='
  for suf in step fixed; do
    s=$HOME/run_agent'"'"'$1'"'"'_$suf.sh
    [ -f "$s" ] || { printf "  %-5s: (没有这个脚本)" "$suf"; continue; }
    if grep -q kb_override.txt "$s"; then
      d=$(grep -o "KB=[0-9][0-9.]*" "$s" | head -1 | cut -d= -f2)
      printf "  %-5s: 读文件(烘焙兜底 %s)" "$suf" "${d:-?}"
    else
      printf "  %-5s: ⚠ 旧脚本(不读文件 ⇒ 用 launch 默认值)" "$suf"
    fi
  done
  printf "\n"
'

# ---- 只读模式: 打印六车现状 ----
if [ -z "$VAL" ]; then
  echo "=== 六车当前钉的 K_b(只读) ==="
  echo "    数据源 = 车上的 ~/kb_override.txt; 缺文件时该车的启动脚本用自己烘焙的兜底值。"
  echo
  for N in $CARS; do
    IP=192.168.1.$((70 + N))
    out=$(timeout 30 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP "
      f=\$(sed -n '1p' ~/kb_override.txt 2>/dev/null | tr -d ' \t\r')
      l=\$(grep -m1 '收到实验参数' ~/logfile/agent${N}.log 2>/dev/null | sed -n 's/.*K_b=\([0-9][0-9.]*\).*/\1/p')
      echo \"  文件 = \${f:-（无）}     agent 实际锁存 = \${l:-?(未锁存/未起演示)}\"
      $REMOTE_STATE
    " 2>/dev/null)
    if [ -z "$out" ]; then echo "car$N  ✗ SSH 不通/超时"; else echo "car$N @ $IP"; echo "$out"; fi
  done
  echo
  echo "本工作区($(basename "$WS"))车端 launch 的兜底默认值(文件缺失/非法时才用它):"
  grep -m1 "k_b_override', default_value" "$WS/src/car_demo_bringup/launch/distributed_car.launch.py" \
    | sed "s/.*default_value='\([^']*\)'.*/  k_b_override 默认 = \1/"
  echo "写入: bash tools/set_kb_override.sh <值> [--restart [step|fixed]]"
  exit 0
fi

# ---- 写入六车 ----
echo "=== 把 K_b = $VAL 写到六车 ~/kb_override.txt ==="
fail=0
for N in $CARS; do
  IP=192.168.1.$((70 + N))
  out=$(timeout 30 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 car$N@$IP "
    mkdir -p ~/logfile
    printf '%s\n' '$VAL' > ~/kb_override.txt
    echo \"  写回 = \$(sed -n '1p' ~/kb_override.txt)\"
    $REMOTE_STATE
  " 2>/dev/null)
  if [ -z "$out" ]; then
    echo "car$N @ $IP  ✗ SSH 不通/超时"; fail=1
  else
    echo "car$N @ $IP"; echo "$out"
    case "$out" in *'⚠ 旧脚本'*) fail=1 ;; esac
  fi
done

if [ "$fail" != 0 ]; then
  echo
  echo "⚠ 有车没写成, 或有车上还留着**旧脚本**(那套启动脚本不读 kb_override.txt ⇒ 这次的值对它无效)。"
  echo "  确认脚本版本(每台车, 两族都要 ≥ 1):"
  echo "      grep -c kb_override.txt ~/run_agent<N>_step.sh ~/run_agent<N>_fixed.sh"
  echo "  换脚本: 本机跑对应工作区的 tools/gen_car_scripts.sh, 然后**只 scp 那 6 个小脚本**"
  echo "          (不必重发工作区 —— 工作区里 launch 早就声明了 k_b_override, 缺的只是启动脚本传参)"
  exit 1
fi

if [ "$RESTART" = 1 ]; then
  if [ -z "$FAMILY" ]; then
    echo
    echo "⚠ --restart 但本工作区的 switch_car_program.sh 既没有 step 也没有 fixed 分支 ⇒ 没重启。"
    echo "  手动重启: bash $SW <step|fixed|orig>"
    exit 1
  fi
  if [ "$FAMILY" = fixed ] && [ "$HAS_FIXED" != 1 ]; then
    echo
    echo "✗ 本工作区($(basename "$WS"))的 switch_car_program.sh 不支持 fixed 分支(它是「固定迭代次数」族)。"
    echo "  要重启节拍版请到节拍版工作区里跑: ros2_car_ws_v2_iter*_tac_fixed/tools/set_kb_override.sh"
    exit 1
  fi
  echo
  echo "=== --restart $FAMILY: 重启 $FAMILY 那套 agent(车会因桥的 0.4 s watchdog 先停下)==="
  bash "$SW" "$FAMILY"
else
  echo
  echo "✓ 六车都写好了。**还没有生效** —— agent 只在启动那一刻读这个文件。"
  echo "  下一步(二选一):"
  echo "    · 按 exp.sh 的流程走(它第 4a 步就干这件事, 紧接着第 4 步重启 agent):"
  echo "        bash ~/桌面/小车修改/exp.sh 6 <本变体的入口>   # 入口名看本工作区 README, 或 exp.sh 的用法串"
  echo "    · 或现在就重启: bash tools/set_kb_override.sh $VAL --restart ${FAMILY:-step}"
  echo "  验证(使能之后): 车端 ~/logfile/agentN.log 里 '收到实验参数' 那行的 K_b= 应为 $VAL"
  echo "                  (⚠ 日志 %.1f 打印, 0.52 显示成 0.5 —— 别当成没写进去)。"
fi
