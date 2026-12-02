#!/bin/bash
# gen_car_scripts.sh — 生成六台车的 run_agent{N}_$FAM.sh(「固定采样周期 Δt 节拍版」启动脚本)
# 用法: bash gen_car_scripts.sh   (输出到 ../car_deploy_cache_$FAM/scripts/)
#
#   ⚠ 生成的是 **run_agentN_$FAM.sh**(source ~/car_side_ws_$FAM), 与车上原有的
#     ~/run_agentN.sh(source ~/car_side_ws, 原版)、~/run_agentN_step.sh(论文步长版)
#     **互不干扰**; 本脚本不生成也不下发 run_bridgeN.sh —— 串口桥与工作区无关, 车上的
#     那份继续用(它 source 的是原版工作区)。
#   ★ 相对步长版的差别只有一条: agent 还订阅地面站的 /Sync_tick(固定周期节拍), 所以脚本里
#     多锁一个 tick_topic、run 起来后**必须**同时有 tick_host 在发节拍, 否则车端一个周期
#     都不开(表现: 使能后车一动不动, agent 日志无 "第一拍" 行)。
#   STEP_MODE=paper|const 可覆盖对偶步长模式(默认 paper=论文 W⁻¹); 车已在跑时用
#   tools/set_step_mode.sh 现场切换, 不必重跑本脚本。
#
# 表: 车号 -> 刚体位姿话题 / correctpi3 / yaw_sign / heading_offset_deg(标定值)
#   ⚠ 刚体名必须来自实测(natnet 启动日志 "RigidBody ID : N  Name : X"),不能猜。
#   ⚠ 镜像车(car3/car4/car5,见指南 §3.7)必须 correctpi3=-1 **且** yaw_sign=-1;
#     只用 correctpi3=-1 + 合成 offset 是"仅在标定当时朝向下成立"的应急解。
set -u
WS=$(cd "$(dirname "$0")/.." && pwd)
FAM=${FAM:-fixed}
OUT="$WS/../car_deploy_cache_$FAM/scripts"
mkdir -p "$OUT"
OUT=$(cd "$OUT" && pwd)

# ---- K_b(论文 alpha)兜底默认值 ----
#   ⚠ K_b 在 /Target_pose 协议里**没有槽位**(唯一空着的是 poses[1].orientation.w), 不钉这个参数时
#     agent 会自动取 K_b = Maxiter 槽值(= 迭代层数 9 / 11 / 16...), 那是错的。
#   真值优先级: 车上的 ~/kb_override.txt  >  本脚本烘焙的 KB_DEFAULT。
#   现场改值(不用重跑本脚本、不用重编译、不用重新下发工作区):
#       bash tools/set_kb_override.sh <值> [--restart]      # 写六车 + 重启 agent
#   ⚠ 改完必须重启 agent 才生效(agent 只在启动时锁存一次)。
#   ⚠ **~/_step 与 ~/_fixed 两族共用同一个 kb_override.txt** ⇒ 换场景必须重写(exp.sh 第 4a 步自动做)。
#   本副本 = 第九批(2026-11-10): alpha = K_a = K_b = 0.285。
KB_DEFAULT=${KB_DEFAULT:-0.285}
case "$KB_DEFAULT" in ''|*[!0-9.-]*) echo "KB_DEFAULT 必须是数值, 收到 '$KB_DEFAULT'"; exit 1;; esac

# ---- 对偶步长模式(六车同值!): paper = 论文 W⁻¹(t_k) | const = 旧常数 τ_λ=0.4 ----
STEP_MODE=${STEP_MODE:-paper}
case "$STEP_MODE" in paper|const) ;; *) echo "STEP_MODE 只能是 paper 或 const, 收到 '$STEP_MODE'"; exit 1;; esac

# ---- 车号 -> 位姿话题 ----
declare -A POSE_TOPIC=(
  [1]='/syx_car_1/pose_stamped'
  [2]='/syx_car_2/pose_stamped'
  [3]='/syx_car_3/pose_stamped'
  [4]='/syx_car_4/pose_stamped'
  [5]='/syx_car_5/pose_stamped'
  [6]='/syx_car_6/pose_stamped'
)
# ---- 车号 -> correctpi3 / yaw_sign (镜像车 -1/-1, 正常车 +1/+1) ----
#   car3/car4/car5: +vy 偏车头 -90°(向右) = 镜像底盘; car1/car2/car6: 正常。
declare -A CORRECTPI3=( [1]='1.0' [2]='1.0' [3]='-1.0' [4]='-1.0' [5]='-1.0' [6]='1.0' )
declare -A YAW_SIGN=(   [1]='1.0' [2]='1.0' [3]='-1.0' [4]='-1.0' [5]='-1.0' [6]='1.0' )
# ---- 车号 -> heading_offset_deg ----
#   2026-09-12 六车全部重新标定(闭环验收 tools/axis_check.py,|ε| ≤ 2.3°):
#     正常车: offset += ε 收敛; 镜像车: offset -= ε 收敛(见工具头部说明)
#   car3-6 的旧值(-90.0 占位)已作废; car1/car2 旧值 -90.0/-92.4 亦已重标。
#   镜像车的 offset 是"朝向无关常数"(yaw_sign=-1 时), 用新方案闭环验收取均值:
#     car3 -88.0(3次: -88.20/-88.76/-87.10) car4 -92.0(2次: -91.88/-92.24)
#     car5 92.0(2次: 92.56/91.47) —— 均为 2026-09-12 部署新二进制后的实测
# 2026-11-10(重建刚体后)重新整定 —— 原 2026-09-12 值已作废
#   2026-11-10 重建刚体后重新整定(pulse.py + calib_analyze + axis_check 闭环验收,
#     |ε| ≤ 0.9°): car1 -86.4 / car2 -93.5 / car3 -88.1 / car5 93.0 / car6 -93.1;
#     car4 -86.9(2026-11-10 晚补测: 镜像车, 板yaw 2.08°, α=-91.01°, 闭环 ε=-1.71°;
#       该车双轴不正交 2.33° ⇒ 约 ±2° 的方向相关残差, 属底盘特性; 270° 实测 +2.17°)
declare -A HEADING_OFFSET=(
  [1]='-86.4'   # 2026-11-10 重标
  [2]='-93.5'   # 2026-11-10 重标
  [3]='-88.1'   # 2026-11-10 重标(镜像车)
  [4]='-86.9'   # 2026-11-10 重标(镜像车)
  [5]='93.0'    # 2026-11-10 重标(镜像车)
  [6]='-93.1'   # 2026-11-10 重标
)

for N in 1 2 3 4 5 6; do
  cat > "$OUT/run_agent${N}_$FAM.sh" <<EOF
#!/bin/bash
# car$N 车端 agent 启动脚本 —— **固定采样周期 Δt 全局节拍版**(source ~/car_side_ws_$FAM)
# 与车上原有的 ~/run_agent$N.sh(原版)、~/run_agent${N}_step.sh(步长版)三者互不干扰。
# 用法(在 car$N 上, 用户 car$N):  setsid bash ~/run_agent${N}_$FAM.sh </dev/null >/dev/null 2>&1 &
# 地面站切换(推荐): bash tools/switch_car_program.sh fixed|step|orig|status
# ⚠ 本版**必须有节拍源**: 地面站 distributed_demo.launch.py 里的 tick_host 每 Δt 发 /Sync_tick;
#   没有节拍 ⇒ 车端不采样、不迭代、不下发(底盘桥看门狗停车)。
# 停止运动: 地面站键盘按 BACKSPACE(agent 持续发零); 完全停: pkill -f "[d]istributed_car.launch"。
# 标定参数(2026-09-12, 指南 §3.5/§3.7): correctpi3=${CORRECTPI3[$N]} yaw_sign=${YAW_SIGN[$N]}(镜像车为 -1)
# 对偶步长: step_mode=${STEP_MODE}(paper=论文 W⁻¹(t_k) / const=旧常数 τ_λ)
# K_b(论文 alpha): 优先读车上的 ~/kb_override.txt(现场改值用地面站 tools/set_kb_override.sh),
#   文件不存在/内容非法 ⇒ 用本脚本烘焙的兜底值 ${KB_DEFAULT}(= 0.285, 第九批)
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
KB=\$(sed -n '1p' /home/car$N/kb_override.txt 2>/dev/null | tr -d ' \t\r')
case "\$KB" in
  ''|*[!0-9.-]*) KB=${KB_DEFAULT} ;;
esac
source /opt/ros/jazzy/setup.bash
source /home/car$N/car_side_ws_$FAM/install/setup.bash
exec ros2 launch car_demo_bringup distributed_car.launch.py \\
  car_id:=$N \\
  pose_topic:=${POSE_TOPIC[$N]} \\
  correctpi3:=${CORRECTPI3[$N]} \\
  yaw_sign:=${YAW_SIGN[$N]} \\
  heading_offset_deg:=${HEADING_OFFSET[$N]} \\
  step_mode:=${STEP_MODE} \\
  k_b_override:=\$KB \\
  tick_topic:=/Sync_tick \\
  > /home/car$N/logfile/agent$N.log 2>&1
EOF
  chmod +x "$OUT/run_agent${N}_$FAM.sh"
done
echo "已生成(step_mode=$STEP_MODE, 只生成 _fixed 版 agent 脚本; bridge 脚本沿用车上原有的):"
ls "$OUT"
