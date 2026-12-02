#!/bin/bash
# car3 车端 agent 启动脚本 —— **固定采样周期 Δt 全局节拍版**(source ~/car_side_ws_roundbar)
# 与车上原有的 ~/run_agent3.sh(原版)、~/run_agent3_step.sh(步长版)三者互不干扰。
# 用法(在 car3 上, 用户 car3):  setsid bash ~/run_agent3_roundbar.sh </dev/null >/dev/null 2>&1 &
# 地面站切换(推荐): bash tools/switch_car_program.sh fixed|step|orig|status
# ⚠ 本版**必须有节拍源**: 地面站 distributed_demo.launch.py 里的 tick_host 每 Δt 发 /Sync_tick;
#   没有节拍 ⇒ 车端不采样、不迭代、不下发(底盘桥看门狗停车)。
# 停止运动: 地面站键盘按 BACKSPACE(agent 持续发零); 完全停: pkill -f "[d]istributed_car.launch"。
# 标定参数(2026-09-12, 指南 §3.5/§3.7): correctpi3=-1.0 yaw_sign=-1.0(镜像车为 -1)
# 对偶步长: step_mode=paper(paper=论文 W⁻¹(t_k) / const=旧常数 τ_λ)
# K_b(论文 alpha): 优先读车上的 ~/kb_override.txt(现场改值用地面站 tools/set_kb_override.sh),
#   文件不存在/内容非法 ⇒ 用本脚本烘焙的兜底值 0.435(= 0.435, 第七批)
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
KB=$(sed -n '1p' /home/car3/kb_override.txt 2>/dev/null | tr -d ' \t\r')
case "$KB" in
  ''|*[!0-9.-]*) KB=0.435 ;;
esac
source /opt/ros/jazzy/setup.bash
source /home/car3/car_side_ws_roundbar/install/setup.bash
exec ros2 launch car_demo_bringup distributed_car.launch.py \
  car_id:=3 \
  pose_topic:=/syx_car_3/pose_stamped \
  correctpi3:=-1.0 \
  yaw_sign:=-1.0 \
  heading_offset_deg:=-88.1 \
  step_mode:=paper \
  k_b_override:=$KB \
  tick_topic:=/Sync_tick \
  > /home/car3/logfile/agent3.log 2>&1
