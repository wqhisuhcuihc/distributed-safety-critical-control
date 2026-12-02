#!/bin/bash
# collect_data.sh — 把一次实验的全部数据汇集到桌面的「实验数据记录」文件夹(在地面站执行)
#
# 用法:
#   bash tools/collect_data.sh              # 存到 ~/桌面/实验数据记录/0913_1620/
#   bash tools/collect_data.sh 左组         # 加个标签 -> .../0913_1620_左组/
#
# 收集内容:
#   地面站 ~/logfile/  : car_poses_wide.txt(六车位姿轨迹)、record_vsafe.txt(六车速度指令)
#   每台车 /home/carN/logfile/ : carN.txt(迭代日志, 含每轮大迭代周期)、agentN.log(启动日志/标定参数)
#                              carN_step.txt(逐时刻动态步长)
#                              **carN_cycle.txt(本工作区新增: 每个采样周期一行, 含实际跑完的层数)**
#   另自动生成 README.txt: 逐条说明每份文件的格式与本次数据的行数/时长
#   另自动生成 动态步长与连接关系.txt: 六台车 carN_step.txt 的汇总文档(见下)
#
# ⚠ 本副本(ros2_car_ws_v2_iter4_tac_fixed) = 迭代4次(M=5 ⇒ 每轮 k=0..4 共 5 行 mu) + 论文 W⁻¹(t_k)
#   动态步长 + **固定采样周期 Δt 全局节拍**(车端收到地面站 tick_host 的 /Sync_tick 才算一个周期,
#   下发推迟一拍)。carN_step.txt 只在这种步长下才写(const 步长的场景没有这份文件, 收集时静默跳过);
#   **carN_cycle.txt 只有节拍版才写**(其它工作区的车端没有这个文件, 同样静默跳过)。
#
# 使用要点:
#   * 记录器还在跑也能收(拿到的是当前已落盘的内容), 但最后一行可能是半行 —— 想要完整数据,
#     先到跑 distributed_demo.launch.py 的终端按 Ctrl+C(或 bash tools/stop_demo.sh)再跑本脚本。
#   * 车上的 carN.txt 在 agent 启动时、以及**每次使能(键盘 ↑ / ENTER)的那一刻**都会被清空(trunc):
#     它只装「最近一次使能以来」的迭代(一次实验一份)。按 BACKSPACE 停后文件不再增长。做完实验及时收。
#   * 本脚本只读 + 复制, 不删除也不改动任何原始数据。
set -u
export SSHPASS="${SSHPASS:?Set SSHPASS before running this script}"

TAG="${1:-}"
TS=$(date +%m%d_%H%M)
BASE="$HOME/桌面/实验数据记录"
DEST="$BASE/${TS}${TAG:+_${TAG}}"
LOG="$HOME/logfile"

mkdir -p "$DEST" || { echo "!! 无法创建目录: $DEST"; exit 1; }

echo "══════════════════════════════════════════════════════"
echo " 实验数据收集 -> $DEST"
echo "══════════════════════════════════════════════════════"

# ---------- 0. 记录器是否还在写 ----------
if pgrep -f "[r]ecord_pose[s]" >/dev/null 2>&1 || pgrep -f "[r]ecord_vsafe[s]" >/dev/null 2>&1; then
  echo "⚠ 记录器仍在运行: 收到的文件是当前已落盘内容, 最后一行可能不完整。"
  echo "  想拿到完整数据, 请先在演示终端按 Ctrl+C(或 bash tools/stop_demo.sh)再重新收集。"
  echo
fi

# ---------- 1. 地面站数据 ----------
echo "── 地面站数据 (~/logfile/) ──"
for f in car_poses_wide.txt record_vsafe.txt; do
  if [ -f "$LOG/$f" ]; then
    cp "$LOG/$f" "$DEST/$f"
    printf "  %-20s %9s 字节  %6s 行   (最后写入 %s)\n" \
      "$f" "$(stat -c%s "$LOG/$f")" "$(wc -l < "$LOG/$f")" "$(stat -c%y "$LOG/$f" | cut -c1-16)"
  else
    printf "  %-20s ✗ 不存在, 跳过\n" "$f"
  fi
done
echo

# ---------- 2. 六台车的数据 ----------
echo "── 六台车数据 (每台 /home/carN/logfile/) ──"
got=0
stepgot=0
cyclegot=0
for n in 1 2 3 4 5 6; do
  ip="192.168.1.$((70+n))"
  if timeout 180 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
       "car$n@$ip" "cat ~/logfile/car$n.txt" > "$DEST/car$n.txt" 2>/dev/null && [ -s "$DEST/car$n.txt" ]; then
    printf "  car%d.txt   %9s 字节  %7s 行\n" "$n" "$(stat -c%s "$DEST/car$n.txt")" "$(wc -l < "$DEST/car$n.txt")"
    got=$((got+1))
  else
    rm -f "$DEST/car$n.txt"
    printf "  car%d.txt   ✗ 取不到(car%d 没开机 / 网络不通 / agent 从未跑过)\n" "$n" "$n"
  fi
  # 动态步长轨迹(本副本新增; 论文 W⁻¹ 步长下才有这份文件 ⇒ const 步长的车取不到是正常的)
  if timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
       "car$n@$ip" "cat ~/logfile/car${n}_step.txt" > "$DEST/car${n}_step.txt" 2>/dev/null \
       && [ -s "$DEST/car${n}_step.txt" ]; then
    printf "  car%d_step.txt %6s 字节  %7s 行   (逐时刻动态步长 + 相连接的车号)\n" \
      "$n" "$(stat -c%s "$DEST/car${n}_step.txt")" "$(wc -l < "$DEST/car${n}_step.txt")"
    stepgot=$((stepgot+1))
  else
    rm -f "$DEST/car${n}_step.txt"
  fi
  # 采样周期轨迹(★ 本工作区新增; 只有节拍版的车端才写这份文件)
  if timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
       "car$n@$ip" "cat ~/logfile/car${n}_cycle.txt" > "$DEST/car${n}_cycle.txt" 2>/dev/null \
       && [ -s "$DEST/car${n}_cycle.txt" ]; then
    printf "  car%d_cycle.txt %5s 字节  %7s 行   (每个采样周期一行: 实际跑完的层数/耗时)\n" \
      "$n" "$(stat -c%s "$DEST/car${n}_cycle.txt")" "$(wc -l < "$DEST/car${n}_cycle.txt")"
    cyclegot=$((cyclegot+1))
  else
    rm -f "$DEST/car${n}_cycle.txt"
  fi
  # agent 启动日志(小文件, 里面有本车的 correctpi3/yaw_sign/heading_offset 标定值)
  if timeout 60 sshpass -e ssh -o StrictHostKeyChecking=no -o ConnectTimeout=8 \
       "car$n@$ip" "cat ~/logfile/agent$n.log" > "$DEST/agent$n.log" 2>/dev/null && [ -s "$DEST/agent$n.log" ]; then
    :
  else
    rm -f "$DEST/agent$n.log"
  fi
done
echo "  (agent1~6.log 一并收下, 含各车标定参数)"
echo "  成功取回 $got / 6 台车的迭代日志"
if [ "$stepgot" -gt 0 ]; then
  echo "  成功取回 $stepgot / 6 台车的动态步长轨迹 (carN_step.txt)"
else
  echo "  动态步长轨迹: 六台都没有这份文件 —— 说明本次跑的是 const 步长(那种情况本来就不写),"
  echo "                或者车端还是老二进制(要跑本副本得先 pack+deploy 下发)。"
fi
if [ "$cyclegot" -gt 0 ]; then
  echo "  成功取回 $cyclegot / 6 台车的采样周期轨迹 (carN_cycle.txt) —— 这是 Δt 够不够的唯一判据"
  if (unset VIRTUAL_ENV; PATH="/usr/bin:$PATH" python3 tools/cycle_report.py "$DEST") ; then
    :
  else
    echo "    ⚠ 汇总失败, 可稍后手动跑: python3 tools/cycle_report.py $DEST"
  fi
else
  echo "  采样周期轨迹: 六台都没有这份文件 —— 说明本次跑的不是节拍版(别的程序本来就不写这份)。"
fi
echo

# ---------- 2b. 汇总成一份文档(本副本新增) ----------
if [ "$stepgot" -gt 0 ]; then
  echo "── 汇总动态步长与连接关系(本副本新增) ──"
  if (unset VIRTUAL_ENV; PATH="/usr/bin:$PATH" python3 tools/step_trace_report.py "$DEST") ; then
    echo "  (逐时刻明细在文档「【二】」节; 只想看统计可加 --no-detail 重跑)"
  else
    echo "  ⚠ 汇总失败 —— 原始 carN_step.txt 已经收在目录里, 可稍后手动跑:"
    echo "      python3 tools/step_trace_report.py $DEST"
  fi
  echo
fi

# ---------- 3. 生成 README ----------
POSE="$DEST/car_poses_wide.txt"
VSAFE="$DEST/record_vsafe.txt"
{
  echo "实验数据 — 收集于 $(date '+%Y-%m-%d %H:%M:%S')${TAG:+   标签: $TAG}"
  echo "════════════════════════════════════════════════════════════════"
  echo
  echo "【car_poses_wide.txt】六车位姿轨迹   (来源: 地面站记录器)"
  echo "  采样 10 Hz, 一行一个时刻。制表符分隔:"
  echo "    %TimeSeq_s  Car1_X Car1_Y  Car2_X Car2_Y  ... Car6_X Car6_Y"
  if [ -f "$POSE" ]; then
    echo "  本次: $(wc -l < "$POSE") 行; 首行 t=$(sed -n '2p' "$POSE" | cut -f1)s, 末行 t=$(tail -1 "$POSE" | cut -f1)s"
  fi
  echo "  ⚠ CarN_Y 列实际写的是 -pose.position.z (老代码遗留的坐标约定), 不是位姿的 y 直接抄写。"
  echo "  ⚠ 最后一行可能是半行(按 Ctrl+C 时恰好写到一半), 分析时丢弃最后一行。"
  echo
  echo "【record_vsafe.txt】六车安全速度指令   (来源: 地面站记录器)"
  echo "  采样 10 Hz, 一行一个时刻。制表符分隔:"
  echo "    %TimeSeq_s  Car1_vx Car1_vy  Car2_vx Car2_vy  ... Car6_vx Car6_vy   (单位 cm/s)"
  if [ -f "$VSAFE" ]; then
    echo "  本次: $(wc -l < "$VSAFE") 行; 末行 t=$(tail -1 "$VSAFE" | cut -f1)s"
  fi
  echo "  ⚠ 同样可能末行不完整。"
  echo
  echo "【car1.txt ~ car6.txt】各车 agent 的迭代日志   (来源: 每台车 /home/carN/logfile/carN.txt)"
  echo "  空格分隔, 每次迭代更新写一行:"
  echo "    k_self  u_aim_x u_aim_y  pose_x pose_y  u_x u_y  lambda1 ... lambda6  [dt] [|G|²] [τ_self] [τ_link×6]"
  echo "  其中 k_self 是当前对偶迭代轮次(0..Maxiter); 每轮的最后一步 k_self = Maxiter-1 = 4 时,"
  echo "  行尾会多出: dt(第 14 列) + |G_i|²(第 15 列) + τ_self(第 16 列) +"
  echo "  到 car1..car6 的链路步长(第 17..22 列, 本车列与不活跃链路为 0)。"
  echo "  dt = 该轮大迭代的周期(秒) = 上一轮结束到这一轮结束的时间。"
  echo "  (本工作区 ros2_car_ws_v2_iter4_tac 是「迭代4次(M=5) + 论文步长 W⁻¹」版: |G_i|² 是步长分母、τ_self = 2/|G_i|²"
  echo "   是速度盒步长、τ_link(i,j) = 2/(|G_i|²+|G_j|²); 原版 ros2_car_ws_v2 的日志没有这几列。"
  echo "   2026-09-14 12:49 之前的车端二进制只有 |G_i|² 那一列, 所以批次里也可能只有 15 列。)"
  echo "  提取大迭代周期(dt 恒为第 14 列):"
  echo "    awk 'NF>=14{print \$14}' car1.txt            # 逐轮列出"
  echo "    awk 'NF>=14{print \$14}' car1.txt | sort -n  # 排序后看分布"
  echo "    python3 tools/round_period_stats.py --since-gap ~/桌面/实验数据记录/<批次>"
  echo "  看步长本身:"
  echo "    python3 tools/step_size_report.py ~/桌面/实验数据记录/<批次>          # 统计"
  echo "    python3 tools/step_size_report.py --table ~/桌面/实验数据记录/<批次>  # 逐轮表"
  echo "  ⚠ 这份文件 = 「最近一次使能(键盘 ↑ / ENTER)以来」的迭代, 一次实验一份 ——"
  echo "    每次使能的那一刻本文件会被清空(trunc)重记(agent 启动时也会清一次):"
  echo "      按 ↑ 使能 → 清空从头记; 中途换目标组(↑↓←→)不会清; 按 BACKSPACE 停后文件**不再增长**;"
  echo "      下次再按 ↑/ENTER 又是一次「清空 + 重记」。所以不会跨实验累积。"
  echo "    (2026-09-15 之前的车端二进制没有这个清空动作, 会在一个文件里堆「上次实验 + 演示前空转」。)"
  echo "  ⚠⚠ 但行数 ≠ 位姿记录的行数, 两者差 1~2 个数量级是正常的: 车端是「每次对偶迭代一行、"
  echo "    每轮 5 行(k_self=0..4)、使能期间不停写」, 实测 ~75~140 ms/轮 ⇒ 约 35~65 行/秒/车;"
  echo "    地面站 car_poses_wide.txt 是 10 Hz 快照、一行装下全部车(实测一次 27 s 的演示:"
  echo "    车端 ~1800 行 vs 地面站 268 行)。要按时间取演示段(而非整份)就累加 dt:"
  echo "      tail -n \$(tac car1.txt | awk 'NF>=14{s+=\$14; if(s>=27){print NR; exit}}') car1.txt"
  echo
  echo "【car1_cycle.txt ~ car6_cycle.txt】★★ 本副本(固定采样周期 Δt 节拍版)最核心的新数据"
  echo "  每个**采样周期**一行(一次实验一份, 每次使能清空重记; 未使能/被守卫按住时不写行):"
  echo "    cycle  t_start  t_end  dur_ms  levels  active  u0  u1"
  echo "      cycle   周期序号(= 地面站 tick_host 发的那条 /Sync_tick 的序号, 全局同一个值)"
  echo "              ⚠ **跳号 = 这台车漏收了那一拍**(它那一拍按「收到一次算一个周期」变成 2Δt)"
  echo "      t_start/t_end/dur_ms  本车这一周期的起止 ROS 时刻与耗时(毫秒)"
  echo "      levels  ★ 本周期**实际跑完的对偶迭代层数**(k 走到几)。判据: **应 = M(=5)**"
  echo "              长期 < M ⇒ Δt 不够跑完 M 层(加长 tick_period 再来一次);"
  echo "              偶尔 < M 是正常的(丢了一条邻居 uk ⇒ 那一层等不到就停住, 下一拍重来)"
  echo "      active  建 QP 时判为需要避碰的邻居数(互动半径内)"
  echo "      u0/u1   本周期结束时手上那对速度(cm/s? 不, 是 m/s 原始量, 与 carN.txt 的 u 同源)"
  echo "  ⇒ 一句话:**levels 列就是「Δt 够不够」的答案**, 不用再去啃 carN.txt 的 dt 分布。"
  echo "  汇总: python3 tools/cycle_report.py <本目录>   (每台车的 layers 直方图 + 漏拍统计)"
  echo
  echo "【car1_step.txt ~ car6_step.txt + 动态步长与连接关系.txt】★ 本副本新增"
  echo "  本副本(ros2_car_ws_v2_iter4_tac, M=5 ⇒ 每轮 k=0..4 共 5 行)把对偶步长从**固定 0.4** 换成论文 W⁻¹(t_k) 动态步长:"
  echo "    每条链路 (i,j) 的步长 = 2/(|G_i|²+|G_j|²)   (论文 controller2)"
  echo "    速度盒约束的步长     = 2/|G_i|²             (论文 controller3)"
  echo "  这两件事以前只有「车端自己知道」, 现在由**每台车的 agent 自己**逐时刻记一份 carN_step.txt:"
  echo "    空格分隔, 一行 = 该车对偶迭代的一个时刻(= 每轮 max_iter 行, 与 carN.txt 的 k 对齐):"
  echo "      round k t_ros |Gi|^2 tau_self tau_link(car1) tau_link(car2) ... (一车一列, 列序=车号)"
  echo "        round/k 轮次序号与轮内迭代步号   t_ros ROS 时间(秒)   |Gi|^2 本车 |G_i(t_k)|²"
  echo "        tau_self 速度盒步长 2/|Gi|²       tau_link(j) 到 car j 的链路步长 2/(|Gi|²+|Gj|²)"
  echo "    0 = 本车自己那一列, 或该链路这一刻不活跃(距离−Ds>comm, 步长没被用到);"
  echo "    步长恒 > 0 ⇒ 看哪几列非零就知道这一刻哪几对车相连(想用连边信息可直接从这些列推)。"
  echo "  ⚠ τ_link 恰好 = 0.4000 时有两种可能: (a) 动态值本来就是 0.4(|Gi|²+|Gj|²=5.0, 如 3+2);"
  echo "    (b) 那一刻**邻居广播的 |G_j|² 还没到**, linkStep() 按既有回退退回原常数 τ_λ=0.4"
  echo "        (多见于刚使能的头几轮、或轮次没对齐时)。区分: 拿同一时刻邻居那台车自己那行的"
  echo "        |Gi|² 算 2/(两者之和) 一比即知(汇总文档【二】节把同一拍六台车列在一起)。"
  echo "  ⚠ 文件头几行是 '#' 开头的表头; 分析时跳过它们。同样**每次使能清空重记**(一次实验一份)。"
  echo
  echo "  动态步长与连接关系.txt = 六台车的 carN_step.txt 汇总成的一份文档(本脚本自动生成):"
  echo "    第一节概览: 每台车的时刻数/轮数/非零链路步长的时刻数、链路步长与速度盒步长的取值范围;"
  echo "    第二节明细: 六台车 merge 的逐时刻表(按 轮次→迭代步→车号 排序), 每行 = 一台车一个时刻的"
  echo "                全部动态步长(|Gi|²、τ_self、到各车的 τ_link)。"
  echo "    重跑汇总: python3 tools/step_trace_report.py <本目录>          (加 --no-detail 只要概览)"
  echo "  对照: 以前(常数步长)链路步长恒为 τ_λ=0.4、速度盒步长恒为 1; 现在这些值逐时刻自动算。"
  echo
  echo "【agent1.log ~ agent6.log】各车 agent 的启动日志"
  echo "  含本车的标定参数( correctpi3 / yaw_sign / heading_offset_deg )与收到的实验参数(N/Ds/comm/...)。"
  echo "  排查「某台车为什么没动」时先看这个。"
  echo
  echo "════════════════════════════════════════════════════════════════"
  echo "附: 各文件大小"
  ( cd "$DEST" && ls -la *.txt *.log 2>/dev/null | awk '{printf "  %10s  %s\n", $5, $9}' )
} > "$DEST/README.txt"

echo "── 完成 ──"
echo "  目录: $DEST"
ls -la "$DEST" | tail -n +2 | awk '{printf "    %10s  %s\n", $5, $9}'
echo
echo "  README.txt 里写了每份文件的格式(含大迭代周期怎么提取), 下次看数据先读它。"
echo "  原始数据未被改动, ~/logfile/ 与车上的文件都原样保留。"
