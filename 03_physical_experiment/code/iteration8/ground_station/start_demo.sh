#!/bin/bash
# 由 exp.sh 生成(每次准备都会重写) —— 在正确的目录、用正确的环境起【六车·8次对偶更新(M=8)·论文动态步长·★轮次屏障+冻结位置广播车端·论文参数】演示。
# 本次场景: 六车 · 论文 W⁻¹(t_k) 动态步长 · M=8 · ★轮次屏障(六车各报轮号 → 收齐才采新位姿 → 冻结广播) · 参数(D_0 0.6/论文 N_c 3/Ds 0.76/R 0.80/α 0.285/ṽ 0.07/v̄ 0.073/ē 0.003)   (想换场景 ⇒ 重跑  bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4)
# 键盘不在这里: 演示启动后会自己弹出一个「键盘」终端, 方向键在那个窗口里按。
# ⚠ 真机绝不 export ROS_DOMAIN_ID(42 只用于离线仿真)。
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "$HERE/ros2_car_ws_v2_iter8_tac_roundbar_nc4" || exit 1
source /opt/ros/jazzy/setup.bash
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
# ⚠ 与 exp.sh「前置」同一处置(2026-09-20 加): 地面站侧 DDS 只走 UDPv4。
#   少这一行, 演示里的 goal_host / tick_host / 键盘 / 记录器有概率**一行日志都不打**就卡死
#   (/dev/shm 里 kill -9 残留的僵尸端口锁挡住"建 participant"); 车端不受影响。
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
source install/setup.bash

# ⚠⚠ 起演示前必须确认**没有别的 goal_host 在发 /Target_pose**(2026-09-19 加)。
#   car_agent 的 Ds / comm(wifi) / K_a / Limit 只在**启动后收到第一条 /Target_pose**时锁存一次,
#   之后永不更新(car_agent.cpp targetPoseCb 的 !targetpose_flag_ 分支)⇒ 残留的 goal_host
#   (上一场没停干净, 或**别的工作区**的演示还开着)会让六份 agent 锁到它的参数:
#   本轮换的工作区/参数**全部静默失效**, 而车照走、日志无错、终点也对, 根本看不出来。
#   (实测就是这条: R=1.3 那档整场跑成了 R=0.80, 根因是 06:10 起的 union 演示孤儿 goal_host。)
if pgrep -f '[g]oal_host' >/dev/null 2>&1; then
  echo "✗ 已经有 goal_host 在跑 —— 多半是上一场残留(或别的工作区的演示还没停):"
  pgrep -af '[g]oal_host' | sed 's/^/    /'
  echo "  它会让六份 agent 锁到**它的**实验参数 ⇒ 本轮参数全部失效。"
  echo "  ⇒ 先重跑准备(第 0b 步会清残留):  bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4"
  echo "     或手动 kill 上面列出的那些 pid。"
  exit 1
fi

echo "=== 六车·8次对偶更新(M=8)·论文动态步长·★轮次屏障+冻结位置广播车端·论文参数 演示(六车 · 论文 W⁻¹(t_k) 动态步长 · M=8 · ★轮次屏障(六车各报轮号 → 收齐才采新位姿 → 冻结广播) · 参数(D_0 0.6/论文 N_c 3/Ds 0.76/R 0.80/α 0.285/ṽ 0.07/v̄ 0.073/ē 0.003)) —— 键盘在即将弹出的新终端里 ==="
echo "⚠ 参数锁存提醒: 六份 agent 只在启动后收到**第一条** /Target_pose 时锁存 Ds/comm/K_a/Limit ——"
echo "  换工作区/换参数必须重跑准备(那一步会重启 agent), 光重起演示改不动它们。"
if [ -n "0.04" ]; then
  echo "  本场景期望 comm = 0.04(互动半径 R = Ds + comm); 按 ↑ 使能**之前**先核对一遍:"
  echo "    bash tools/check_latched_params.sh 0.04"
fi
# ★ 轮次屏障版: **没有 Δt**(采样时刻 = 六车都报告"本轮跑满"的那一刻)
#   tick_host 默认 barrier:=true: 收齐 /round_done1..6 ⇒ 采位姿 + 发下一拍(之后冻结);
#   其余时间 20 Hz 重发同一条(位置绝不实时更新)。tick_period 只是车端"盲发守卫"用的 Δt 元数据。
exec ros2 launch car_demo_bringup distributed_demo.launch.py
