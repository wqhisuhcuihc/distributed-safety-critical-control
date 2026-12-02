#!/bin/bash
# ============================================================================
# Six-robot experiment launcher
#
# Usage:
#   bash exp.sh 6 --iter8 --roundbar --nc4
#   bash exp.sh 6 --iter8 --roundbar --nc4 --collect <label>
#   bash exp.sh 6 --iter8 --roundbar --nc4 --dry-run
#
# Formal configuration:
#   N=6, Nc=3, D0=0.60 m, D=0.76 m, R=0.80 m
#   alpha=0.285, v_breve=0.07 m/s, v_bar=0.073 m/s
#   e_bar=0.003, M=8 updates
#
# The launcher starts the chassis bridges, sets the car-side K_b override,
# starts the round-barrier agents, verifies the latched parameters, and
# generates start_demo.sh for the formal workspace.
#
# The token nc4 is a compatibility name and does not set Nc.
# ============================================================================
set -u

NC="${1:-}"
MODE=prep
TAG=''
DRY=0
ITER4=0
ITER5=0
ITER6=0     # --iter6 --tac = 六车·迭代6次(M=7)·论文动态步长·第五批 → ros2_car_ws_v2_iter6_tac
            #   (旗标数字 = 口语迭代次数; M = 数字+1 = 7。)
ITER7=0     # ★ 2026-11-10 加: --iter7 --roundbar = 六车·迭代7次(M=8 层)·轮次屏障·参数组①
            #   → ros2_car_ws_v2_iter7_tac_roundbar(只与 --roundbar 搭配, 无 --tac 独立档)
ITER8=0
ITER9=0      # ★ 2026-09-20 加: --iter9 = 六车·**迭代9次**(M=10)·轮次屏障档(见下面 ROUNDBAR)。
             #   它是 ros2_car_ws_v2_iter8_tac_roundbar 的**逐字副本**, 唯一改动 Maxiter 9 -> 10;
             #   车端零改动零下发(M 是地面站经 /Target_pose 下发的量) ⇒ **只与 --roundbar 搭配**。
ITER10=0
ITER5C=0
ITER15=0
TAC=0
FIXED=0
FAST=0       # ★ 2026-09-16 加: --fast = 六车跑「**快版**」车端二进制(~/car_side_ws_fast)。
             #   只配 `--iter8 --tac`(目前只做了 M=9 这一档的快版副本)。五项改造见
             #   switch_car_program.sh 文件头; 效果: 离线同机 A/B 轮周期 P50 80 → 60 ms(M=9)。
STABLE=0     # ★ 2026-09-17 加: --stable = 六车跑「**稳定版**」车端二进制(~/car_side_ws_stable)。
             #   = 快版的副本 + **两项稳定性改造**(S1 邻域判定滞回 / S2 采样屏障只等耦合邻居),
             #   治「e 突增」与「偶发 >0.1 s」。目标表/参数/地面站与快版**逐字相同** ⇒ 只有
             #   车端一个变量, 可与 --fast 直接横比。详见 switch_car_program.sh 文件头。
             #   同样只配 `--iter8 --tac`。
HANDSHAKE=0  # ★ 2026-09-17 加: --handshake = 六车跑「**握手版**」车端二进制(~/car_side_ws_handshake)。
             #   = 稳定版的副本 + 三项**握手**改造(H1 按距离等新鲜采样 / H2 本轮采样唯一快照 /
             #   H3 采样序号), 治「单边链路」(e 突增的直接原因: 一侧算约束、一侧不算)。目标表/
             #   参数/地面站与 --stable **逐字相同** ⇒ 只有车端一个变量, 可与 --stable 直接横比。
             #   同样只配 `--iter8 --tac`。详见 switch_car_program.sh 文件头与 car_agent.cpp H1/H2/H3。
HS2=0        # ★ 2026-09-17 加: --hs2 = 六车跑「**hs2 版**」车端二进制(~/car_side_ws_hs2)。
             #   = 握手版的副本 + **末段助推**(aim_floor 4 mm/s, 只在离目标 2 cm 内、且 |u_aim| 小于它时生效;
             #   离目标 1 mm 内直接给 0 = 停车带)。**治的是终点误差**: 实测底盘速度死区 ≈1.2~1.5 mm/s,
             #   而 u_aim = Kp·Δp 在 Δp ≈ 死区/Kp ≈ 3~4 mm 处掉进死区 ⇒ 车停在离目标 3~5 mm 处
             #   (右→左实测 car5 = 4.87 mm)。助推把末段速度抬到 3 倍死区以上 ⇒ 终点误差 ≈ 停车带 1 mm。
             #   地面站部分与 --handshake **逐字相同** ⇒ 只有车端一个变量; 同样只配 `--iter8 --tac`。
             #   ⚠ 现场单变量 A/B: 把车端脚本那一行的 aim_floor 改成 0.0(不重编译、不重下发工作区,
             #     aim_floor<=0 ⇒ 整段空操作, 控制路径逐位退回握手版)。
UNION=0      # ★ 2026-09-18 加: --union = 六车跑「**并集握手版**」车端二进制(~/car_side_ws_union)。
             #   = 快版的副本 + **一处**改动: 有效邻居集取**并集** ——
             #       N_i = N_i^自己 ∪ { j : j 的 uk 里声明"我把 i 当邻居" }
             #   「只要有一端判相连, 两端就都按相连处理」⇒ 构造上消灭「单边链路」。
             #   动机: 实测两批数据里 75240/38790 个配对判定只有 7/3 个两端不一致(0.01%),
             #   却造成了**全部** 39/16 个超 e_bar 的点 —— 单边一侧独自吃掉整个相对速度差,
             #   修正量超限速 ⇒ e ≈ 0.5λ* ≈ 0.039 ≫ e_bar 0.003。
             #   地面站部分与 --fast **逐字相同**(目标表/参数/记录器一个字没动) ⇒ 只有车端一个变量,
             #   可与 --fast 直接横比。⚠ 只与 `--iter8 --tac` 搭配(同 --fast 那批, 第六批参数)。
             #   ⚠ 现场单变量 A/B(不重编译/不重下发工作区): 把车端脚本那一行的
             #     link_agree:=union 改成 link_agree:=self + 重启 agent ⇒ **逐位退回 --fast**。
SYNC=0       # ★ 2026-09-19 加: --sync = 六车跑「**同步快照版**」车端二进制(~/car_side_ws_sync)。
             #   = 并集握手版的副本 + **公共快照**(两端只用定号方指定的那一对采样 ⇒ Δd≡0)
             #   + **相位锁**(从车在开轮处稍等定号方本轮的新采样, 只等车号比它小的 ⇒ 无死锁)。
             #   动机(0919 任务说明 §【二】): 两端各自用"自己的位姿 + 手上最新一份邻居采样"
             #   算距离, 实测 Δd 中位 0.03~0.11 mm、P90 ~2 mm、≡0 只占 13~18% ⇒ 判定位在边界
             #   带里两端不一致(活跃链路最大距离被顶到 0.803~0.807)。
             #   地面站部分与 --union **逐字相同**(目标表/参数/记录器一个字没动) ⇒ 只有车端一个变量,
             #   可与 --union 直接横比。⚠ 只与 `--iter8 --tac` 搭配(同 --fast 那批, 第六批参数)。
             #   ⚠ 现场单变量 A/B(不重编译/不重下发工作区): 把车端脚本那一行的
             #     geom_snap:=true 改成 geom_snap:=false + 重启 agent ⇒ **逐位退回 --union**。
SYNC_HYST=0  # ★ 2026-09-19 加: --sync-hyst = --sync 的**同二进制**版本, 但把两个默认关的开关打开:
             #     uk_round_check:=true  任务 B「uk 只接受本轮」(uk 带上发送方轮号, 轮号对不上就不收)
             #     link_hyst_m:=0.01     任务 C「领域滞回」半宽(米): 进入 R−h / 退出 R+h
             #   工作区 ros2_car_ws_v2_iter8_tac_sync_hyst = sync 工作区的**逐字副本**, 唯一改动就是
             #   distributed_car.launch.py 里这两个 DeclareLaunchArgument 的**默认值**(false→true /
             #   0.0→0.01)。**车端零重编译、零重下发**: 车上是同一份 ~/car_side_ws_sync 二进制,
             #   只是换个启动脚本 ~/run_agentN_sync_hyst.sh(里面显式传这两个参数)。
             #   ⇒ 与 --sync 是**严格的单变量 A/B**(同一份二进制, 只差这两行)。
             #   ⚠ 滞回会把「活跃链路最大距离」顶到 R+h = 0.81 m —— 这是滞回**有意**的效果,
             #     **不是缺陷**(边界带上两端判定不再来回抖, 代价是链路在 R+h 才断开)。
             #   ⚠ 与 --sync 一样, 只与 `--iter8 --tac` 搭配; 必须与 --sync 互斥(同一份二进制两种起法)。
SNAP=0       # ★ 2026-09-19 加: --snap = 六车跑「**统一位置快照 + 固定采样周期 Δt 节拍**」
             #   (车端 ~/car_side_ws_fixed_snap, 本工作区 ros2_car_ws_v2_iter8_tac_fixed_snap)。
             #   与 --sync 的目标**相同**(让六车对"谁和谁相连"做出完全一致的判断), 但做法不同:
             #     --sync 是在**车端**做公共快照(两端冻结同一对数 + 相位锁, 仍是各车自己算距离);
             #     --snap 是在**地面站**做: 同一条 /Sync_tick 里直接带着六车**同一拍**的位置,
             #       位置只有一个来源(tick_host 订阅 natnet 位姿)、一个时刻, 车端**不做任何补偿**
             #       (t_cal 前馈关闭、采样屏障关闭) ⇒ 六车收到的**是同一串字节** ⇒ 连接判断逐位相同。
             #   = 固定周期节拍族(时间架构) + 快版通讯机制(算完即发/BEST_EFFORT/stall 30/
             #     tick 内循环/等待期自旋 8000 µs) + 第七批参数(Ds 0.72/wifi 0.08 ⇒ R 0.80 /
             #     K_a=K_b 0.435 / ṽ 0.07 / M 9) + Δt 0.1。
             #   ⚠ 只与 `--iter8` 搭配(它自己就含着 --tac: 不用再打; 也不能与 --fast/--stable/
             #     --handshake/--hs2/--union/--sync 同给 —— 那些是别的车端二进制)。
             #   ⚠ **车端必须是快照版**: 旧版的 /Sync_tick 是 std_msgs/Int64, 与快照的
             #     geometry_msgs/PoseArray **话题类型不匹配** ⇒ 车收不到节拍 ⇒ 原地不动。
RBF=0        # ★ 2026-09-20 加: --rbfast = **轮次屏障的快版**(= --roundbar + 车端"节拍闸门"改动)。
             #   车端 = ~/car_side_ws_roundbar_fast, 地面站 = ros2_car_ws_v2_iter8_tac_roundbar_fast。
             #   与 --roundbar 的**唯一差别**是车端 car_agent 多了改动 9'/12/13(见那份文件头③):
             #     · ★ 空闲期(等下一拍快照)不再是"空烧 spin_wait_us + 吃 5 ms 网格", 而是
             #       **节拍闸门**: /Sync_tick 挂到独立节点 + 专属 executor 上, 空闲期主循环直接
             #       **阻塞在 DDS wait set 上**(零烧 CPU, 节拍到 ~0.1 ms 内唤醒)。轮询式的
             #       事件等待被否掉的原因: 4 核机器上六份 agent 一起轮询会互相抢 CPU, 离线
             #       实测反而更慢(真机每车一个 NUC 没这问题, 但闸门式两头都占)。
             #     · 停滞重发改用单调时钟计时(与循环结构解耦);
             #     · /Samples_CarN 改 BEST_EFFORT(快照架构下没有消费者)。
             #   ⛔ 轮内(等邻居 uk)与 roundbar **逐位相同** —— 真机实测轮内 9 层只要 2.4 ms,
             #      本来就没有可榨的量化; 轮询式改动只会白烧 CPU。
             #   ⛔ 每层交换/屏障判据/算法/参数一个字没动 ⇒ 与 --roundbar 是**单变量 A/B**。
             #   ⚠ 两族的 /Samples_CarN QoS 不同(BEST_EFFORT vs RELIABLE)⇒ 六车必须同族。
             #   跑法: exp.sh 6 --iter8 --roundbar --rbfast   (或直接 exp.sh 6 --iter8 --rbfast)
RB_FAM=roundbar   # --roundbar / --rbfast 的车端族名 + 地面站工作区(下面校验块里按 RBF 定)
RB_WS="$EXP_DIR/ros2_car_ws_v2_iter8_tac_roundbar"
ROUNDBAR=0   # ★ 2026-09-19 加: --roundbar = 六车跑「**轮次屏障 + 冻结位置广播**」
             #   (车端 ~/car_side_ws_roundbar, 地面站 ros2_car_ws_v2_iter8_tac_roundbar)。
             #   它是 --snap 的**兄弟**: 位置来源完全相同 —— 地面站 tick_host 采的六车**同一拍**
             #   位置, 装在一条 PoseArray 里广播, 车端**零补偿**(snapshot:=true)。**唯一差别是
             #   "什么时候采下一拍"**:
             #     --snap  : 固定 Δt 定时器(采样时刻由时钟决定, 与车跑到哪一层无关);
             #     --roundbar: **轮次屏障** —— 每台车跑满一整轮(9 层)就往 /round_done<车号> 发一条
             #       Int64(内容是它的轮号); 地面站**收齐六台对当前这一拍的报告**才采位姿、发下一拍,
             #       然后**冻结**这条消息(其余时间按 20 Hz 重发同一串字节, 位置绝不实时更新)。
             #   ⇒ 用户要的性质: **所有车对位置的数据完全一致** —— 不但数据同源(地面站一份),
             #     而且"这份数据是车队跑到哪一步时给的"也一致(每台车都确定是在自己跑完一轮之后
             #     拿到的), 不存在"某台车还在算第 5 层、位置已经被换掉"。
             #   ⚠ ① 车端必须用 _roundbar 那套(多发布一个轮次标志位话题);
             #     ② 节拍源必须是**本工作区**的 tick_host(它默认 barrier:=true);
             #     ③ 没有 Δt 可调 —— 采样时刻由车队自己的进度决定(见下: "无 Δt"提示)。
             #   ⚠ 只与 `--iter8`(M=9)或 `--iter9`(M=10, 2026-09-20 加的**逐字副本**)搭配
             #     (它自己含着 --tac/--fixed: 不用再打; 也不能与 --fast/--stable/--handshake/
             #      --hs2/--union/--sync/--snap 同给; --rbfast 只有 M=9 那一档)。
NC4=0        # ★ 2026-11-10 加: --nc4 = 「论文最终参数组(N_c=3, 第九批值)」兼容修饰符, **只能与 --iter8 --roundbar 搭配**
             #   → ros2_car_ws_v2_iter8_tac_roundbar_nc4(Maxiter 9 层 = 初始化 + 8 次迭代,
             #   Ds 0.76 / R 0.80 / α 0.285 / ṽ 0.07 / v̄ 0.073 / ē 0.003 / 论文 N_c 3)。
             #   目标表 = 用户 2026-11-11 新表(与 --iter7 --roundbar 逐字相同)。
             #   不带 --nc4 的 --iter8 --roundbar 仍是第七批那一份 ros2_car_ws_v2_iter8_tac_roundbar。
GSHOST=0     # ★ 2026-09-19 加: --gshost = **分布式控制器全部搬到地面站跑**, 车端只留 chassis_bridge。
             #   动机(用户提的新方向): car_agent 本来就是网络透明的 —— 它只订阅本车位姿/目标/按键、
             #   与其它 agent 交换 /Samples_CarN 与 /uk_messageN、发布 /carN_vsafe(车端桥订阅它)。
             #   把六份 agent 全放到地面站 ⇒ 车↔车那部分交换从 WiFi 变成本机回环,
             #   车↔地面站只剩一跳 vsafe。**不改车端代码、不重编译、不重下发工作区。**
             #   ⇒ 第 4 步把车上 agent 全停、4c 步逐字派生本地脚本、6b 步在本机起六份 agent。
             #   ⚠ 车端脚本 run_agentN_<族>.sh 仍是"派生源", 所以必须已经在该族上(第 2 步照常钉)。
             #   ⚠ CPU: 六份 agent 都在本机(实测每份 ~30% 核), 本机与车端都是 4 核 ⇒ 偏紧。
R13=0        # ★ 2026-09-19 加: --r13 = 换到「**互动半径 R 1.30**」的工作区
             #   ros2_car_ws_v2_iter8_tac_fast_r13(= fast 工作区的**逐字副本**, 唯一改动:
             #   wifi_distance 0.08 -> 0.58 ⇒ R = Ds + wifi = 0.72 + 0.58 = **1.30**; 来源档 0.80)。
             #   ⚠ 必须与 --fast 一起给(那一档才有对应的车端): `exp.sh 6 --iter8 --tac --fast --r13`。
             #   车端**零改动、零下发** —— Ds/wifi 是地面站经 /Target_pose 的
             #   poses[0].orientation.z/.w 下发的(car_agent.cpp:560-561 的连边判据) ⇒
             #   车端仍是 ~/car_side_ws_fast(与 --fast 档逐位同一份二进制) ⇒ **只有半径一个变量**。
             #   ⚠ 收完数据做分档/连边统计时, 中心要用 R=1.30 而不是 Ds=0.72/0.80。
KB_VAL=0.185 # 本场景要钉在车端的 K_b(= 论文 alpha)。**每个场景都要写**(第 4a 步, 不分成两组):
             #   默认 0.185 = 车端 launch 的 k_b_override 默认值, 也就是 2026-09-16 之前所有
             #   _step 场景实际用的值(保持老场景行为一字不变); 第五批三个场景覆盖成 0.52。
DT_DEF=''    # 本场景的 Δt 默认值(只有节拍版用得到)
CHK_COMM=''  # ★ 2026-09-19 加: 本场景期望的 comm(= goal_host 的 wifi_distance; **互动半径 R = Ds + comm**)。
             #   非空时 start_demo.sh 会打印一条核对命令(tools/check_latched_params.sh)。
             #   为什么要核对: car_agent 只在**启动后第一条 /Target_pose** 时锁存 Ds/comm/K_a/Limit,
             #   之后永不更新 ⇒ 残留 goal_host 会让本轮参数静默失效(2026-09-19 实测踩到)。
DWELL_HINT='每组留 25~30 s 再按下一个键(上一批实验每组只留 15 s, 末了还差 0.05 m 没收敛)。'  # 结尾提示里那句话; 随 ṽ 变(ṽ 越小车越慢、越要留久), iter15 会覆盖
shift || true
while [ $# -gt 0 ]; do
  case "$1" in
    --collect) MODE=collect
               if [ $# -ge 2 ] && [ "${2#--}" = "$2" ]; then TAG="$2"; shift; fi ;;
    --iter4)   ITER4=1 ;;
    --iter5)   ITER5=1 ;;
    --iter6)   ITER6=1 ;;
    --iter7)   ITER7=1 ;;   # ★ 2026-11-10: 轮次屏障档的 M=8 副本(只与 --roundbar 搭配)
    --iter8)   ITER8=1 ;;
    --iter9)   ITER9=1 ;;   # ★ 2026-09-20: 轮次屏障档的 M=10 副本(只与 --roundbar 搭配)
    --iter10)  ITER10=1 ;;
    --iter5-const) ITER5C=1 ;;
    --iter15)  ITER15=1 ;;
    --tac)     TAC=1 ;;
    --fixed)   FIXED=1 ;;
    --fast)    FAST=1 ;;
    --stable)  STABLE=1 ;;
    --handshake) HANDSHAKE=1 ;;
    --hs2)     HS2=1 ;;
    --union)   UNION=1 ;;
    --sync)    SYNC=1 ;;
    --sync-hyst) SYNC=1; SYNC_HYST=1 ;;   # ★ 同一份车端二进制, 只是启动脚本把两个开关打开(见上面声明)
    --snap)    SNAP=1 ;;
    --roundbar) ROUNDBAR=1 ;;   # ★ 轮次屏障(见上面声明)
    --nc4)     NC4=1 ;;         # ★ 第九批参数修饰符(只配 --iter8 --roundbar; 见上面声明)
   --rbfast)  RBF=1; ROUNDBAR=1 ;;   # ★ 轮次屏障**快版**(= --roundbar + 节拍闸门改动 9'/12/13; 见上面声明)
    --gshost)  GSHOST=1 ;;
    --r13)     R13=1 ;;
    --dry-run) DRY=1 ;;
    *) echo "未知参数: $1"; exit 1 ;;
  esac
  shift
done

case "$NC" in
  4) WS="$HOME/桌面/小车修改/ros2_car_ws_4car_const"; CARS="1 2 3 4";     WHAT="四车"
     SCEN="四车 · 常数步长 · M=5" ;;
  6) WS="$HOME/桌面/小车修改/ros2_car_ws_v2_step";    CARS="1 2 3 4 5 6"; WHAT="六车"
     SCEN="六车 · 常数步长 · M=5" ;;
  *) echo "用法: $0 <4|6> [ --iter4|--iter5|--iter6 --tac | --iter7 --roundbar | --iter8 --tac [--fast [--r13]|--stable|--handshake|--hs2|--union|--sync|--sync-hyst] | --iter8 --snap | --iter8 --roundbar [--rbfast|--nc4] | --iter9 --roundbar | --iter10 --tac|--fixed | --fixed | --iter15 --fixed | --iter5-const ] [--gshost] [--collect [标签]] [--dry-run]"; exit 1 ;;
esac

# ---- 迭代旗标: 数字 = 口语迭代次数(M = 数字+1), 三选一, 且都必须配 --tac ----
ITOPT=''
NITER=$((ITER4 + ITER5 + ITER6 + ITER7 + ITER8 + ITER9 + ITER10))
if [ "$NITER" -gt 1 ]; then
  echo "--iter4 / --iter5 / --iter6 / --iter7 / --iter8 / --iter9 / --iter10 是七个不同的迭代次数"
  echo "(Maxiter 槽 5 / 6 / 7 / 8 / 9 / 10 / 11), 一次只能给一个。"
  exit 1
fi
if [ "$NC4" = 1 ] && { [ "$ITER8" != 1 ] || [ "$ROUNDBAR" != 1 ]; }; then
  echo "✗ --nc4 是「论文最终参数(N_c=3, 历史兼容名)」修饰符, 只能与 --iter8 --roundbar 一起给:"
  echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4"
  echo "  (不带 --nc4 的 --iter8 --roundbar 仍是第七批那份 ros2_car_ws_v2_iter8_tac_roundbar。)"
  exit 1
fi
if [ "$ITER5C" = 1 ] && { [ "$NITER" -gt 0 ] || [ "$TAC" = 1 ] || [ "$FIXED" = 1 ] || [ "$ITER15" = 1 ]; }; then
  echo "--iter5-const 不能与 --iter4/--iter5/--iter6/--tac/--fixed/--iter15 一起给:"
  echo "  它本身就是一套完整场景(六车·**常数步长**·M=6 = 老工作区 ros2_car_ws_v2_iter6)。"
  exit 1
fi
if [ "$FIXED" = 1 ] && { [ "$ITER4" = 1 ] || [ "$ITER5" = 1 ] || [ "$ITER6" = 1 ] || [ "$ITER7" = 1 ] || [ "$ITER8" = 1 ] || [ "$ITER9" = 1 ] || [ "$TAC" = 1 ]; }; then
  echo "--fixed 与 --iter4/--iter5/--iter6/--iter7/--iter8/--iter9/--tac 不能一起给:"
  echo "  --fixed 自己就是一套完整场景(六车·迭代4次·M=5·节拍)。要别的迭代次数:"
  echo "    'exp.sh 6 --iter10 --fixed'(M=11·第五批参数·Δt 0.08)"
  echo "    'exp.sh 6 --iter15 --fixed'(M=16·第五批参数·Δt 0.08)"
  echo "  ⚠ --iter8(M=9) **只有固定迭代次数版**: 用 'exp.sh 6 --iter8 --tac'(没有 Δt)。"
  exit 1
fi
if [ "$FIXED" = 1 ] && [ "$NC" != 6 ]; then
  echo "--fixed 只对六车有效(本次给的是 $NC); 节拍版副本只有六车那一份。"
  exit 1
fi
if [ "$FIXED" = 1 ]; then
  if [ "$ITER10" = 1 ]; then
    # 六车·迭代10次(M=11)·动态步长·节拍·第五批参数 —— --fixed 那份的 M 与参数缩改版
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter10_tac_fixed"
    WHAT="六车·迭代10次版(M=11)·论文动态步长·固定周期节拍·第五批参数"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=11(每周期最多 11 层 mu) · Δt 全局节拍 · 第五批参数(Ds 0.67/R 0.75/α 0.52/ṽ 0.08)"
    ITOPT=' --iter10 --fixed'
    KB_VAL=0.52      # ★ 第五批 alpha
    DT_DEF=0.08      # ★ 用户要求的 delta t
    # ★ ṽ=0.08 m/s 比第四批(0.6)慢 7.5 倍 ⇒ 每组要留的时间长得多:
    DWELL_HINT='每组留 60~90 s 再按下一个键 —— **本批 ṽ=0.08 m/s, 比第四批(0.6)慢 7.5 倍**:
       走 2 m 要 25 s、走 4 m 要 50 s;而且每组都要横穿到目标的反面(2~4 m),实测有效速度只
       有 ~0.05 m/s(避碰时会减速)。**2026-09-16 离线排练实测:每组留 49 s, 四组都没走到**
       (误差还剩 1.4~4.2 m)。只想看避碰行为, 45 s 也够(实测最小间距 0.66 m ≈ Ds, 没撞);
       要看"收敛到目标", 就给足 60~90 s。到位判据: 车基本停住 / 各组位置不再变(不看时间)。'
  else
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter4_tac_fixed"
    WHAT="六车·迭代4次版·论文动态步长·固定周期节拍"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=5(每轮 5 行 mu) · 固定采样周期 Δt 全局节拍 · 第四批参数"
    ITOPT=' --fixed'
    KB_VAL=0.185     # ★ K_b(论文 alpha)没有协议槽 ⇒ 只能由车端钉(见第 4a 步)
    DT_DEF=0.10      # 本场景的 Δt 默认值(第四批基线用 0.1)
  fi
fi

# --iter15(2026-09-16 加, 取代原 --iter20): 六车·**迭代15次**(M=16)·论文动态步长 + 固定周期节拍。
#   它是 --fixed 那份(迭代4次·M=5·**第四批参数**)的副本, 差别有三处:
#     ① Maxiter 5 -> 16  ② 参数换成**第五批**(Ds 0.67 / wifi 0.08 ⇒ 互动半径 0.75 = 论文 R /
#     K_a=K_b 0.52 / Limit_velocity 0.08 / tau 0.4)  ③ 默认 Δt 0.1 -> 0.08 s。
#   ⚠ 必须与 --fixed 同用(同一套节拍架构); 参数/目标表/方向键没动。
#   ⚠ Δt=0.08 s 比跑完 16 层需要的还短(离线每层约 5.5 ms ⇒ 16 层约 88 ms) ⇒ 每周期实际只跑到
#     levels < 16 —— **设计内的行为, 不会让车队停摆**: 车端是状态机, 下一个节拍强制收尾,
#     交手上已经算完的那几层(见 car_agent.cpp 文件头)。想看得高就加大 Δt(上限 0.25 s)。
if [ "$ITER15" = 1 ]; then
  if [ "$FIXED" != 1 ]; then
    echo "✗ --iter15 **必须与 --fixed 一起用**(它就是节拍版的一个 M 变体, 时间架构完全相同)。"
    echo "    请用: exp.sh 6 --iter15 --fixed [--collect 15]"
    exit 1
  fi
  if [ "$NITER" -gt 0 ] || [ "$TAC" = 1 ]; then
    echo "--iter15 不能与 --iter4/--iter5/--iter6/--iter8/--iter10/--tac 一起给(那是另外几个工作区)。"
    exit 1
  fi
  WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter15_tac_fixed"
  WHAT="六车·迭代15次版(M=16)·论文动态步长·固定周期节拍·第五批参数"
  SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=16(每周期最多 16 层 mu) · Δt 全局节拍 · 第五批参数(Ds 0.67/R 0.75/α 0.52/ṽ 0.08)"
  ITOPT=' --iter15 --fixed'
  KB_VAL=0.52      # ★ 第五批 alpha; K_b 没有协议槽 ⇒ 由车端 ~/kb_override.txt 钉
  DT_DEF=0.08      # ★ 本场景的 Δt 默认值
  # ★ ṽ=Limit_velocity=0.08 m/s 比上一批(0.6)慢 7.5 倍 ⇒ 每组要留的时间长得多:
  DWELL_HINT='每组留 40~60 s 再按下一个键 —— **本批 ṽ=0.08 m/s, 比上一批(0.6)慢 7.5 倍**:
       走 2 m 要 25 s、走 4 m 要 50 s(离线实测中位速度 0.071 m/s)。留 20 s 的话车**永远在途中**,
       每组都被下一个键截断(离线排练就是这样: 上→下 时 car1 走到一半就被切走)。
       到位判据: 车基本停住 / 各组位置不再变(不是看时间)。'
fi

# --iter5-const(2026-09-16 加): 六车·**常数步长**·M=6 = 老工作区 ros2_car_ws_v2_iter6。
#   ⚠ 它的参数仍是**第三批**(Ds 1.333 / K_a 0.1 / Limit 0.09), 没跟第四批改 —— 留作复现旧数据。
if [ "$ITER5C" = 1 ]; then
  if [ "$NC" != 6 ]; then
    echo "--iter5-const 只对六车有效(本次给的是 $NC); 四车工作区只有一套(常数步长 M=5)。"
    exit 1
  fi
  WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter6"
  WHAT="六车·迭代5次版·常数步长"
  SCEN="六车 · 常数步长 τ_λ=0.4 · M=6(每轮 6 行 mu) · ⚠ 第三批参数(未跟第四批改)"
  ITOPT=' --iter5-const'
fi

# ★ --snap(2026-09-19 加): 六车·迭代8次(M=9)·固定周期节拍 + 统一位置快照。
#   ⚠ 放在这里(而不是与 --fast/--sync 那批挨着)是有意的: 它同时要**借节拍族那整套机械**
#     (FIXED 的 Δt / DEMO_BLOCK / cycle 报表 / switch_car_program fixed_snap), 所以要在
#     --fixed 的**校验之后**才把自己提升成 FIXED/TAC, 免得被 "--fixed 不能与 --iter8/--tac 同给" 拦住。
if [ "$SNAP" = 1 ]; then
  if [ "$ITER8" != 1 ]; then
    echo "✗ --snap 要指定跑**哪一档** —— 目前只做了 M=9(口语「迭代8次」)那一档:"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --snap"
    echo "  (--snap 只对六车有效, 且不能与 --iter4/--iter5/--iter6/--iter10/--iter15/--fixed/--tac/"
    echo "   --iter5-const 一起给 —— 它自己就是一套完整场景, 且已经含着 --tac。)"
    exit 1
  fi
  if [ "$NC" != 6 ]; then
    echo "--snap 只对六车有效(本次给的是 $NC); 快照节拍版的副本只有六车那一份。"
    exit 1
  fi
  if [ "$TAC" = 1 ] || [ "$FIXED" = 1 ] || [ "$ITER15" = 1 ] || [ "$ITER5C" = 1 ] \
     || [ "$ITER4" = 1 ] || [ "$ITER5" = 1 ] || [ "$ITER6" = 1 ] || [ "$ITER7" = 1 ] || [ "$ITER10" = 1 ]; then
    echo "✗ --snap 已经含着「论文动态步长 + 固定周期节拍」, 不要再给 --tac/--fixed/--iter15/--iter5-const:"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --snap"
    exit 1
  fi
  TAC=1      # snap 用的就是论文 W⁻¹(t_k) 动态步长那一套(用户不必再打 --tac)
  FIXED=1    # snap 也是节拍族: Δt 默认值/DEMO_BLOCK/cycle 报表/重启路径都共用那套机械
fi

# ★ --roundbar(正式口径): 六车·M=8 次更新·**轮次屏障 + 冻结位置广播**。
#   与 --snap 的关系见上面 ROUNDBAR 声明的注释: 位置来源/参数批/车端消费方式**完全相同**,
#   唯一差别是"下一拍什么时候采" —— 定时器(Δt) vs **轮次屏障**(收齐六台的轮号)。
#   ⚠ 同样放在 --fixed 的校验**之后**才把自己提升成 FIXED/TAC(理由同 --snap)。
if [ "$ROUNDBAR" = 1 ]; then
  if [ "$ITER7" != 1 ] && [ "$ITER8" != 1 ] && [ "$ITER9" != 1 ]; then
    echo "✗ --roundbar 要指定跑**哪一档** —— 目前做了三档:"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter7 --roundbar    (M=8,  口语「迭代7次」·参数组①)"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar    (M=9,  口语「迭代8次」·第七批参数)"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter9 --roundbar    (M=10, 口语「迭代9次」·第七批参数)"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4  (M=8 次更新·正式参数)"
    echo "  (--roundbar 只对六车有效, 且不能与 --iter4/--iter5/--iter10/--iter15/--fixed/"
    echo "   --tac/--iter5-const 一起给 —— 它自己就是一套完整场景, 且已经含着 --tac。) "
    exit 1
  fi
  if [ "$NC" != 6 ]; then
    echo "--roundbar 只对六车有效(本次给的是 $NC); 轮次屏障版的副本只有六车那一份。"
    exit 1
  fi
  if [ "$TAC" = 1 ] || [ "$FIXED" = 1 ] || [ "$ITER15" = 1 ] || [ "$ITER5C" = 1 ] \
     || [ "$ITER4" = 1 ] || [ "$ITER5" = 1 ] || [ "$ITER10" = 1 ]; then
    echo "✗ --roundbar 已经含着「论文动态步长 + 节拍源的机械」, 不要再给 --tac/--fixed/--iter15/--iter5-const:"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter7 --roundbar   (M=8, 参数组①)"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar   (M=9, 第七批)"
    echo "    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4   (M=8 次更新·正式参数)"
    exit 1
  fi
  # ★ --rbfast: 只换"车端族名 + 地面站工作区", 其余全同 --roundbar(单变量 A/B 的关键)。
  RB_FAM=roundbar
  RB_M=8         # 本档的 Maxiter；论文 M=8，由 /Target_pose 下发。
  RB_WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_roundbar"
  if [ "$ITER7" = 1 ]; then
    # ★ --iter7(2026-11-11): 轮次屏障档的**迭代7次**副本(Maxiter 8 层)·**参数组①**。
    #   它是 iter9_tac_roundbar 的副本, 改了三样: 参数组① / Maxiter 10 -> 8 / 用户 2026-11-11 新目标表。
    #   迭代口径: 口语「M=7/迭代7次」= 不算初始化 λ=0 及其 μ ⇒ 每轮 8 层(k=0..7)。
    #   车端**零改动、零下发** —— M 与全部参数都是地面站经 /Target_pose 下发的量,
    #   ⇒ 车端仍是 ~/car_side_ws_roundbar(与 --iter8/--iter9 --roundbar 是**同一份二进制**)。
    #   ⚠ 但 agent 只在**启动后第一条 /Target_pose** 时锁存 M/参数 ⇒ 换本档必须重跑准备(第 4 步重启 agent)。
    RB_M=8
    RB_WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter7_tac_roundbar"
  fi
  if [ "$ITER9" = 1 ]; then
    # ★ --iter9(2026-09-20): 轮次屏障档的**迭代9次**副本 = 上面那份的逐字复制, **唯一改动
    #   Maxiter 9 -> 10**(goal_host.cpp 的默认值 + launch 的 max_iter 默认值)。
    #   车端**零改动、零下发** —— M 是地面站经 /Target_pose 的 poses[1].orientation.y 下发的量,
    #   ⇒ 车端仍是 ~/car_side_ws_roundbar(与 --iter8 --roundbar 是**同一份二进制**)。
    #   ⚠ 但 agent 只在**启动后第一条 /Target_pose** 时锁存 M ⇒ 换本档必须重跑准备(第 4 步重启 agent)。
    RB_M=10
    RB_WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter9_tac_roundbar"
  fi
  if [ "$NC4" = 1 ]; then
    # ★ --nc4(2026-11-10 第二次换参; 2026-11-11 换目标表): 参数组②的轮次屏障副本。
    #   参数: D_0 0.6 / D = Ds 0.76 / R = 0.80(wifi 0.04) / α = K_a = K_b 0.285 /
    #   ṽ = Limit 0.07 / v̄ 0.073 / ē 0.003 / 论文 N_c 3 / **M=8 次更新**
    #   每轮写 8 行日志（k=0..7），与 formal 车端实现一致。
    #   目标表 = 用户 2026-11-11 新表(与 --iter7 --roundbar **逐字相同**; 两档只差参数)。
    #   车端**零改动、零下发**: 仍是 ~/car_side_ws_roundbar(与 --iter8/--iter9 --roundbar 同一份二进制);
    #   K_b 由 exp.sh 第 4a 步写 ~/kb_override.txt = 0.285,**之后必须重启 agent**。
    RB_M=8
    RB_WS="$EXP_DIR/ros2_car_ws_v2_iter8_tac_roundbar_nc4"
  fi
  if [ "$RBF" = 1 ]; then
    if [ "$ITER7" = 1 ] || [ "$ITER9" = 1 ] || [ "$NC4" = 1 ]; then
      echo "✗ --rbfast 只有 M=9 那一档(第七批), 它含着一整套车端快版改动; --iter7/--iter9/--nc4 都没有对应副本。"
      echo "    M=8  请用: exp.sh 6 --iter7 --roundbar ;  M=10 请用: exp.sh 6 --iter9 --roundbar"
    echo "    --nc4(正式 M=8)请用: exp.sh 6 --iter8 --roundbar --nc4(车端仍是 _roundbar, 不是快版)"
      exit 1
    fi
    RB_FAM=roundbar_fast
    RB_WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_roundbar_fast"
  fi
  if [ ! -f "$RB_WS/install/setup.bash" ]; then
    echo "✗ $( [ "$RBF" = 1 ] && echo 轮次屏障快版 || echo 轮次屏障版 )的工作区还没编译(缺 $RB_WS/install/setup.bash)。"
    echo "    cd $RB_WS && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"
    exit 1
  fi
  TAC=1      # 本档用的就是论文 W⁻¹(t_k) 动态步长那一套(用户不必再打 --tac)
  FIXED=1    # 也是"节拍族": DEMO_BLOCK/cycle 报表/重启路径共用那套机械(但没有 Δt, 见下)
fi

# 单独给 --iterN(既不配 --tac 也不配 --fixed): 拦住 —— 免得落到与预期不符的工作区上。
#   ⚠ --iter10 是**唯一**同时有 _tac 与 _fixed 两版的迭代次数(所以两种都能配)。
if [ "$NITER" -gt 0 ] && [ "$TAC" != 1 ] && [ "$FIXED" != 1 ]; then
  echo "✗ --iter4/--iter5/--iter6/--iter7/--iter8/--iter9/--iter10 都要指定论文步长与时间架构。本次给的是:"
  if [ "$ITER7" = 1 ]; then
    echo "    --iter7(迭代7次 = M=8 层): **只有轮次屏障版**(参数组①)"
    echo "    ⇒ 用 'exp.sh 6 --iter7 --roundbar'。"
  elif [ "$ITER8" = 1 ]; then
    echo "    --iter8(迭代8次 = M=9): **只做了固定迭代次数版** ⇒ 用 'exp.sh 6 --iter8 --tac';"
    echo "    (本档没有节拍版; 要 Δt 就用 --iter10 --fixed 或 --iter15 --fixed。)"
  elif [ "$ITER9" = 1 ]; then
    echo "    --iter9(迭代9次 = M=10): **只有轮次屏障版**(= --iter8 --roundbar 的逐字副本, 只改 M)"
    echo "    ⇒ 用 'exp.sh 6 --iter9 --roundbar'。"
  elif [ "$ITER10" = 1 ]; then
    echo "    --iter10(迭代10次 = M=11): 两个版本都有, 二选一 ——"
    echo "      'exp.sh 6 --iter10 --tac'    固定迭代次数(论文动态步长; **没有 Δt**)  → iter10_tac"
    echo "      'exp.sh 6 --iter10 --fixed'  固定采样周期 Δt 节拍(Δt=0.08 s)        → iter10_tac_fixed"
  elif [ "$ITER4" = 1 ]; then
    echo "    --iter4(迭代4次 = M=5): 请用 'exp.sh 6 --iter4 --tac';"
    echo "    六车·**常数步长**本来就是 M=5(每轮 5 行 mu), 直接跑 'exp.sh 6' 即可。"
  elif [ "$ITER5" = 1 ]; then
    echo "    --iter5(迭代5次 = M=6): 请用 'exp.sh 6 --iter5 --tac';"
    echo "    六车·**常数步长**·M=6 那一档是 'exp.sh 6 --iter5-const'(第三批参数, 未跟第四批改)。"
  else
    echo "    --iter6(迭代6次 = M=7): **只有固定迭代次数版** ⇒ 用 'exp.sh 6 --iter6 --tac';"
    echo "    (要轮次屏障就用 --iter7 --roundbar(M=8) 或 --iter8/--iter9 --roundbar。)"
    echo "    常数步长只有两档: 'exp.sh 6'(M=5) 与 'exp.sh 6 --iter5-const'(M=6)。"
  fi
  exit 1
fi
if [ "$NITER" -gt 0 ] && [ "$NC" != 6 ]; then
  echo "--iter4/--iter5/--iter6/--iter8/--iter9/--iter10 只对六车有效(本次给的是 $NC); 四车工作区只有一套(常数步长 M=5)。"
  exit 1
fi

# --tac: 把步长从固定 τ_λ=0.4 换成论文 W⁻¹(t_k) 动态步长(必须配 --iter4/--iter5/--iter6 之一)。
#   工作区 = ros2_car_ws_v2_iter4_tac(M=5) / iter5_tac(M=6) / iter6_tac(M=7);
#   准备步骤的唯一区别是第 2 步钉 paper 而不是 const, 其余七步逐字相同。
if [ "$TAC" = 1 ]; then
  if [ "$NC" != 6 ] || [ "$NITER" = 0 ]; then
    echo "--tac 只对「6 --iter4」「6 --iter5」「6 --iter6」「6 --iter8」「6 --iter10」有效(本次给的是: $NC$([ "$ITER4" = 1 ] && echo ' --iter4')$([ "$ITER5" = 1 ] && echo ' --iter5')$([ "$ITER6" = 1 ] && echo ' --iter6')$([ "$ITER8" = 1 ] && echo ' --iter8')$([ "$ITER10" = 1 ] && echo ' --iter10'));"
    echo "  「四车」与「六车·常数步长」两个场景按用户要求**保持常数步长不动**, 动态步长版有五个:"
    echo "  '6 --iter4 --tac'(M=5) / '6 --iter5 --tac'(M=6) / '6 --iter6 --tac'(M=7) / '6 --iter8 --tac'(M=9) / '6 --iter10 --tac'(M=11)。"
    exit 1
  fi
  if [ "$ITER7" = 1 ] && [ "$ROUNDBAR" != 1 ]; then
    echo "✗ --iter7(M=8) **只有轮次屏障版**, 没有 --tac 独立档 ⇒ 用 'exp.sh 6 --iter7 --roundbar'。"
    exit 1
  fi
  if [ "$ITER8" = 1 ] || [ "$ITER9" = 1 ] || { [ "$ITER7" = 1 ] && [ "$ROUNDBAR" = 1 ]; }; then
                                                  # ★ --iter9: 本链是"论文动态步长"族的**唯一**入口
                                                  #   (内层 elif 才按 --roundbar/--snap/--fast... 细分工作区);
                                                  #   少了它 --iter9 会掉到末尾兜底(= iter6_tac/M=7)。
                                                  # ★ --iter7 **只在带 --roundbar 时**进本链(2026-11-10):
                                                  #   不带 --roundbar 的 --iter7 已在上面被单独旗标分支拦住。
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac"
    WHAT="六车·迭代8次版(M=9)·论文动态步长·第五批参数"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9(每轮 9 行 mu) · 第五批参数(Ds 0.67/R 0.75/α 0.52/ṽ 0.08)"
    ITOPT=' --iter8 --tac'
    # ★ --fast(2026-09-16 加): 换成「快版」—— **地面站部分与上面逐字相同**(目标表/参数/记录器
    #   一个字没动), 差别只在车端二进制: ~/car_side_ws_fast 的 car_agent 做了五项时延改造
    #   (k=0 与每层算完 u 立刻发 uk / uk QoS 改 BEST_EFFORT / stall_resend 100→30 ms /
    #    round_abort 500→200 ms / **一轮 9 层在同一个 tick 内连续跑完** + 等待期自旋 8000 µs;
    #    详见 switch_car_program.sh 文件头)。
    #   ⇒ 第 2 步改脚本要带 --fast, 第 4 步重启要换 switch_car_program.sh fast —— 见下面两处。
    if [ "$FAST" = 1 ]; then
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fast"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★快版车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★快版车端(算完即发 uk + BEST_EFFORT + tick 内循环 + 自旋 8000 µs, stall 30 / abort 200)"
      ITOPT=' --iter8 --tac --fast'
      KB_VAL=0.435   # ★ 第六批 alpha
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
      CHK_COMM=0.08  # 本档 wifi_distance(⇒ R = Ds 0.72 + 0.08 = 0.80)
      if [ "$R13" = 1 ]; then
        # ★ --r13(2026-09-19): 只把上一步选中的 fast 工作区换成它的**逐字副本**
        #   ros2_car_ws_v2_iter8_tac_fast_r13, 那份**唯一改动 = 互动半径 R 0.80 -> 1.30**
        #   (wifi_distance 0.08 -> 0.58; Ds 0.72 / α 0.435 / ṽ 0.07 / M 9 / 目标表 全部不动)。
        #   ⚠ 车端**不换、不重编译、不重下发**: R 是地面站经 /Target_pose 下发的量
        #     (car_agent.cpp:560-561 的连边判据 dist-Ds > comm) ⇒ 车端仍是 ~/car_side_ws_fast。
        #   ⇒ 与 `--fast` 做 A/B 时, **唯一变量就是这个互动半径**(两场各跑一次)。
        WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fast_r13"
        WHAT="六车·迭代8次版(M=9)·论文动态步长·★互动半径 R=1.30·快版车端"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · **互动半径 R 0.80→1.30**(Ds 0.72 不动/wifi 0.08→0.58/α 0.435/ṽ 0.07) · ★快版车端(与 --fast 逐字同一份)"
        ITOPT=' --iter8 --tac --fast --r13'
        CHK_COMM=0.58   # ★ 本档 wifi_distance(⇒ R = Ds 0.72 + 0.58 = 1.30)
      fi
    elif [ "$STABLE" = 1 ]; then
      # ★ --stable(2026-09-17 加): = 快版副本 + 两项**稳定性**改造(S1/S2), 地面站部分与
      #   --fast **逐字相同**(目标表/参数/记录器一个字没动), 只有车端 car_agent 不同:
      #   S1 邻域判定加跨轮持久滞回(进入门限=R 不变, 退出门限=R+near_hyst, 默认 0.05 m),
      #   S2 采样屏障只等**会耦合**的邻居(非耦合的只在采样超过 250 ms 没更新时才等)。
      #   ⇒ 第 2 步改脚本要带 --stable, 第 4 步重启要换 switch_car_program.sh stable。
      #   做 A/B: 同一批车, `--fast` 与 `--stable` 各跑一场, 差的就只是这两项。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_stable"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★稳定版车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★稳定版车端(S1 邻域滞回 0.05 m + S2 只等耦合邻居)"
      ITOPT=' --iter8 --tac --stable'
      KB_VAL=0.435   # ★ 第六批 alpha(与快版同值, 唯一变量是 S1/S2)
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
    elif [ "$HANDSHAKE" = 1 ]; then
      # ★ --handshake(2026-09-17 加): = 稳定版副本 + 三项**握手**改造(H1/H2/H3), 地面站部分与
      #   --stable **逐字相同**(目标表/参数/记录器一个字没动), 只有车端 car_agent 不同:
      #   H1 采样屏障的豁免条件从"按链路状态判"换成"按**距离**判"(间距 ≤ R+0.10 的近邻,
      #      本轮一定等到它的本轮采样 ⇒ 两侧算间距用的是同一对采样, 判据必然一致);
      #   H2 本轮采样唯一快照(发给邻居的与自己判连接用的是同一份值);
      #   H3 采样序号(只决定"要不要覆盖手上那份位置")。
      #   ⇒ 第 2 步改脚本要带 --handshake, 第 4 步重启要换 switch_car_program.sh handshake。
      #   做 A/B: 同一批车, `--stable` 与 `--handshake` 各跑一场, 差的就只是这三项。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_handshake"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★握手版车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★握手版车端(稳定版 + H1 按距离等新鲜采样 0.10 m + H2 本轮唯一快照 + H3 采样序号)"
      ITOPT=' --iter8 --tac --handshake'
      KB_VAL=0.435   # ★ 第六批 alpha(与稳定版同值, 唯一变量是 H1/H2/H3)
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
    elif [ "$HS2" = 1 ]; then
      # ★ --hs2(2026-09-17 加): = 握手版副本 + **末段助推**, 地面站部分与 --handshake **逐字相同**
      #   (目标表/参数/记录器一个字没动), 只有车端 car_agent 多了一段「末段助推」:
      #     aim_band(默认 0.02 m)以内、且 |u_aim| < aim_floor(默认 0.004 m/s)时,
      #     把 u_aim 抬到 4 mm/s 并指向目标; 离目标 aim_deadband(默认 0.001 m)以内直接给 0。
      #   为什么: 实测底盘速度死区 ≈1.2~1.5 mm/s(u_aim = Kp·Δp, Kp=0.4 ⇒ Δp≈3~4 mm 就走不动了)
      #   ⇒ 终点误差 = 死区/Kp。4 mm/s 是 3 倍死区, 保证末段真的在动, 1 mm 停车带就是终点误差上限。
      #   做 A/B: 现场 `sed -i 's/aim_floor:=0.004/aim_floor:=0.0/' ~/run_agent?_hs2.sh` + 重启 agent
      #   (aim_floor=0 ⇒ 那段整体跳过, **控制路径逐位退回握手版**)。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_hs2"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★hs2版车端(末段助推)"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★hs2版车端(握手版 + 末段助推 aim_floor 4 mm/s / 停车带 1 mm)"
      ITOPT=' --iter8 --tac --hs2'
      KB_VAL=0.435   # ★ 第六批 alpha(与握手版同值, 唯一变量是末段助推)
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
    elif [ "$UNION" = 1 ]; then
      # ★ --union(2026-09-18 加): = **快版**的副本 + **一处**改动(并集握手), 地面站部分与 --fast
      #   **逐字相同**(目标表/参数/记录器一个字没动), 只有车端 car_agent 不同:
      #     有效邻居集 N_i = N_i^自己 ∪ { j : 邻居 j 在它每轮的 uk 里声明"我把 i 当邻居" }
      #     ——「只要有一端判相连, 两端就都按相连处理」。
      #   动机(两批真机数据、离线归因): 两端各自用"自己的位姿 + 手上那条邻居采样"算距离, 判据
      #   差 5~8 mm。全时段 75240/38790 个配对判定里只有 7/3 个两端不一致(0.01%), 但**全部** 39/16
      #   个超 e_bar 的点都落在它们那几拍: 判"不相连"的一侧整轮 λ≡0(μ≡v*), 判"相连"的一侧独自
      #   吃掉整个相对速度差(λ 长到 1.1~1.7λ*) ⇒ 两侧 e = 0.5|λ−λ*| ≈ 0.039 ≫ e_bar = 0.003。
      #   并集把这条链路拉回"两端各承担 0.5λ*" ⇒ 与集中式最优解一致。**不动任何参数**
      #   (Ds/comm/R/K_a/K_b/M/τ 全不变, R 仍 0.80)、不新增话题、不新增等待回合。
      #   ⚠ 并集只治「漏判」(至少一端判相连); 「误激活」(两端都不该连、却有一端连)方向相反,
      #     本版**不管**(用户已确认)。
      #   ⚠ 现场单变量 A/B(不重编译/不重下发工作区): 车端脚本那一行
      #       sed -i 's/link_agree:=union/link_agree:=self/' ~/run_agent?_union.sh
      #     然后重启 agent ⇒ link_agree=self 时**逐位退回快版行为**(同一个二进制)。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_union"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★并集握手版车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★并集握手版车端(有效邻居集取并集: 任一端判相连 ⇒ 两端都算)"
      ITOPT=' --iter8 --tac --union'
      KB_VAL=0.435   # ★ 第六批 alpha(与快版同值, 唯一变量是并集握手)
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
    elif [ "$SYNC" = 1 ]; then
      # ★ --sync(2026-09-19 加): = **并集握手版**的副本 + **公共快照**(0919 任务说明的必做任务 A)
      #   + **相位锁**。地面站部分与 --union **逐字相同**(目标表/参数/记录器一个字没动),
      #   只有车端 car_agent 不同:
      #     ① 链路 (i,j), i<j ⇒ 只由 i 定两个采样号, 随采样广播; j 照做 ⇒ **两端同一对数**;
      #     ② 判定位**本地从冻结的那一对数算**(不读对端随采样夹带的那份位图 —— 那份是它公布
      #        那一号那一轮算的, 与冻结的对天然错开, 实测把活跃链路最大距离顶到 0.8108 m);
      #     ③ 相位锁: 从车开轮前等一下定号方**本轮**的新采样(只等车号更小的 ⇒ 严格偏序, 无死锁),
      #        等不到(默认 10 ms)先放行并把次数写进 carN.txt 第 39/40 列。
      #   目标(任务说明 §【三】): Δd ≡0 占比 > 90% / P90 ≤ 0.2 mm、活跃链路最大距离 = R(±1 mm)。
      #   ⚠ 它的直接基线是 --union(不是 --fast): 同样是六车同协议, 差的就只是上面这三条。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_sync"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★同步快照版车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★同步快照版车端(公共快照: 两端同一对数 + 本地判位 + 相位锁 10 ms)"
      ITOPT=' --iter8 --tac --sync'
      KB_VAL=0.435   # ★ 第六批 alpha(与并集版同值, 唯一变量是公共快照)
      VB=0.07        # ★ 第六批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
      CHK_COMM=0.08  # 本档 wifi_distance(⇒ R = Ds 0.72 + 0.08 = 0.80)
      if [ "$SYNC_HYST" = 1 ]; then
        # ★ --sync-hyst(2026-09-19 加): 与 --sync **同一份车端二进制**(~/car_side_ws_sync),
        #   只换两样: ① 地面站工作区 = sync 工作区的逐字副本(那份 launch 的两个开关默认值已打开);
        #             ② 车端启动脚本 = ~/run_agentN_sync_hyst.sh(显式传这两个参数)。
        #   参数批/目标表/记录器/车端工作区 —— 一个字不动 ⇒ 与 --sync 是单变量 A/B。
        WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_sync_hyst"
        WHAT="六车·迭代8次版(M=9)·论文动态步长·第六批参数·★同步快照版+两开关"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 第六批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★同步快照版车端 + 两开关打开(uk 只接受本轮 + 领域滞回 h=0.01 m)"
        ITOPT=' --iter8 --tac --sync-hyst'
      fi
    elif [ "$ROUNDBAR" = 1 ]; then
      # ★ --roundbar(正式口径): 六车·M=8 次更新·★**轮次屏障 + 冻结位置广播**。
      #   地面站 = 本工作区自己的 tick_host(barrier:=true 是它的默认值):
      #     ① 第一拍不等报告(否则永远开不了头), 之后**收齐六台 /round_doneN 的轮号 >= 本拍序号**
      #        才采一次位姿、发下一拍, 并**冻结**该条消息, 其余时间 20 Hz 重发同一串字节;
      #     ② 屏障超时 barrier_timeout_s(默认 0.5 s)= 死锁逃生阀: 某台车死了/没使能/一直跑不完
      #        时照样往下发(否则全队永久静止)。它**不影响位置一致性** —— 超时那一拍照样是
      #        "六车同一时刻的一份数据", 只是六台车未必都跑完了自己那一轮。
      #   车端 = ~/car_side_ws_roundbar(与 fixed_snap 的唯一差别见 car_agent.cpp 文件头):
      #     ① 跑满 M 层 ⇒ 往 /round_done<车号> 发一条 Int64(轮号); ② 空转期按 loop_hz 重发
      #        最后一条 vsafe(喂桥的 0.4 s watchdog —— 屏障的两拍间隔可能比它长)。
      #     位置消费与 --snap **逐字相同**: 只读 /Sync_tick 快照的 poses[1..N], 零补偿。
      #   ⇒ 与 --snap 是干净的单变量 A/B: "采样时刻 = 时钟" vs "采样时刻 = 全队跑完一轮"。
      WS="$RB_WS"
      if [ "$RBF" = 1 ]; then
        WHAT="六车·迭代8次版(M=9)·论文动态步长·★轮次屏障快版(事件等待)"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · ★轮次屏障**快版**(事件等待改动 9/11/12/13: 空闲/轮内等数据不吃 5 ms 网格) · 第七批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07)"
        ITOPT=' --iter8 --roundbar --rbfast'
      elif [ "$NC4" = 1 ]; then
        WHAT="六车·M=8 次更新·论文动态步长·★轮次屏障+冻结位置广播车端·正式参数"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=8 · ★轮次屏障(六车各报轮号 → 收齐才采新位姿 → 冻结广播) · 正式参数(D_0 0.6/论文 N_c 3/Ds 0.76/R 0.80/α 0.285/ṽ 0.07/v̄ 0.073/ē 0.003)"
        ITOPT=' --iter8 --roundbar --nc4'
      elif [ "$ITER7" = 1 ]; then
        WHAT="六车·迭代7次版(M=8 层)·论文动态步长·★轮次屏障+冻结位置广播车端·参数组①"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · 每轮 8 层(k=0 初始化 + k=1..7 共 7 次迭代) · ★轮次屏障(六车各报轮号 → 收齐才采新位姿 → 冻结广播) · 参数组①(D_0 0.6/Ds 0.76/R 0.80/α 0.43/ṽ 0.07/v̄ 0.075/ē 0.005/N_c 3)"
        ITOPT=' --iter7 --roundbar'
      else
        WHAT="六车·迭代$((RB_M - 1))次版(M=$RB_M)·论文动态步长·★轮次屏障+冻结位置广播车端"
        SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=$RB_M · ★轮次屏障(六车各报轮号 → 收齐才采新位姿 → 冻结广播) · 第七批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07)"
        ITOPT=" --iter$((RB_M - 1)) --roundbar"
      fi
      if [ "$ITER7" = 1 ]; then
        KB_VAL=0.43    # ★ 参数组① alpha(= K_a = K_b)
        CHK_COMM=0.04  # 本档 wifi_distance(⇒ R = Ds 0.76 + 0.04 = 0.80)
      elif [ "$NC4" = 1 ]; then
        KB_VAL=0.285   # ★ 第九批 alpha(= K_a = K_b)
        CHK_COMM=0.04  # 本档 wifi_distance(⇒ R = Ds 0.76 + 0.04 = 0.80)
      else
        KB_VAL=0.435   # ★ 第七批 alpha(= K_a = K_b)
        CHK_COMM=0.08  # 本档 wifi_distance(⇒ R = Ds 0.72 + 0.08 = 0.80)
      fi
      VB=0.07        # ★ ṽ(= Limit_velocity); 第七/八批同值
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
    elif [ "$SNAP" = 1 ]; then
      # ★ --snap(2026-09-19): 六车·迭代8次(M=9)·**固定采样周期 Δt 全局节拍** + ★**统一位置快照**
      #   + 快版通讯机制, 第七批参数。车端另起一套 ~/car_side_ws_fixed_snap(与 _fixed/_step/原版并存)。
      #   地面站 = 本工作区自己的 tick_host: 每 Δt 发一条 geometry_msgs/PoseArray ——
      #     poses[0] = 周期号 + 车数 + Δt + 布局版本; poses[1..6] = 六台车**同一拍**的世界位置 + yaw + 有效位。
      #   ⇒ 位置只有一个来源、一个时刻, 六车收到的是**同一串字节**; 车端**不做任何补偿**
      #     (t_cal 前馈关闭、采样屏障关闭) ⇒ 对"谁和谁相连"的判断**逐位相同**。
      #   与 --fast 的差别(两条, 都很关键):
      #     ① 时间架构: fast 是"每轮把 9 层跑满才进下一轮"(**没有 Δt**);
      #        snap 是"每 Δt 强制开新周期"(采样时刻由地面站统一给, 下发推迟一拍 = 零阶保持)。
      #     ② 位置来源: fast 是各车自采 + 各车自算距离; snap 是地面站快照里带的位置, 零补偿。
      #   与 --fixed 那几档的关系: 同一套时间架构, 但车端二进制不同(快照 + 快版通讯 + 已修掉
      #     resendUk 只重发当前层的缺陷) 且参数是第七批。
      #   ⚠ Δt 有**物理下界**: 每层至少要等一次车↔车 uk 往返(真机 ~7 ms/层) ⇒ M=9 至少要 ~0.07 s;
      #     实测 Δt=0.01 s 时满层率只剩 23~30%、最小间距掉到 0.27 m < Ds。
      WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fixed_snap"
      WHAT="六车·迭代8次版(M=9)·论文动态步长·固定周期节拍·★统一位置快照车端"
      SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=9 · 固定采样周期 Δt=0.1 节拍 · 第七批参数(Ds 0.72/R 0.80/α 0.435/ṽ 0.07) · ★统一位置快照(六车连接判断逐位一致)"
      ITOPT=' --iter8 --snap'
      KB_VAL=0.435   # ★ 第七批 alpha(= K_a = K_b)
      VB=0.07        # ★ 第七批 ṽ(= Limit_velocity)
      SLOW=8.6       # 相对第四批 0.6 m/s 的倍数
      CHK_COMM=0.08  # 本档 wifi_distance(⇒ R = Ds 0.72 + 0.08 = 0.80)
      DT_DEF=0.10    # ★ Δt(2026-09-19 用户先写 0.01 是打字错, 更正为 0.1)
    else
      KB_VAL=0.52    # ★ 第五批 alpha(本档工作区仍是第五批)
      VB=0.08
      SLOW=7.5
    fi
    # ★ 本族**没有 Δt**(没有节拍源, 每轮把 9 层跑满才进下一轮); ṽ 很小 ⇒ 每组必须留足时间:
    DWELL_HINT="每组留 60~90 s 再按下一个键 —— **本批 ṽ=${VB} m/s, 比第四批(0.6)慢 ${SLOW} 倍**:
       走 2 m 要 $(printf '%.0f' "$(echo "2/$VB" | bc -l)") s、走 4 m 要 $(printf '%.0f' "$(echo "4/$VB" | bc -l)") s;
       而且每组都要横穿到目标的反面(2~4 m),实测有效速度只有 ~0.05 m/s(避碰时会减速)。
       只想看避碰行为, 45 s 也够(实测最小间距 0.66 m ≈ Ds, 没撞);
       要看\"收敛到目标\", 就给足 60~90 s。到位判据: 车基本停住 / 各组位置不再变(不看时间)。"
  elif [ "$ITER10" = 1 ]; then
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter10_tac"
    WHAT="六车·迭代10次版(M=11)·论文动态步长·第五批参数"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=11(每轮 11 行 mu) · 第五批参数(Ds 0.67/R 0.75/α 0.52/ṽ 0.08)"
    ITOPT=' --iter10 --tac'
    KB_VAL=0.52      # ★ 第五批 alpha
    # ★ 本族**没有 Δt**(没有节拍源, 每轮把 11 层跑满才进下一轮); 但 ṽ 同样是 0.08, 一样要慢:
    DWELL_HINT='每组留 60~90 s 再按下一个键 —— **本批 ṽ=0.08 m/s, 比第四批(0.6)慢 7.5 倍**:
       走 2 m 要 25 s、走 4 m 要 50 s;而且每组都要横穿到目标的反面(2~4 m),实测有效速度只
       有 ~0.05 m/s(避碰时会减速)。**2026-09-16 离线排练实测:每组留 49 s, 四组都没走到**
       (误差还剩 1.4~4.2 m)。只想看避碰行为, 45 s 也够(实测最小间距 0.66 m ≈ Ds, 没撞);
       要看"收敛到目标", 就给足 60~90 s。到位判据: 车基本停住 / 各组位置不再变(不看时间)。'
  elif [ "$ITER4" = 1 ]; then
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter4_tac"
    WHAT="六车·迭代4次版·论文动态步长"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=5(每轮 5 行 mu)"
    ITOPT=' --iter4 --tac'
  elif [ "$ITER5" = 1 ]; then
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter5_tac"
    WHAT="六车·迭代5次版·论文动态步长"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=6(每轮 6 行 mu)"
    ITOPT=' --iter5 --tac'
  else
    WS="$HOME/桌面/小车修改/ros2_car_ws_v2_iter6_tac"
    WHAT="六车·迭代6次版·论文动态步长"
    SCEN="六车 · 论文 W⁻¹(t_k) 动态步长 · M=7(每轮 7 行 mu)"
    ITOPT=' --iter6 --tac'
  fi
fi

# ★ --fast(2026-09-16 加): 目前**只有 M=9 这一档**做了快版副本(工作区 + 车端第四套二进制)
#   ⇒ 必须与 `--iter8 --tac` 同用。要别的 M, 照 iter8_tac_fast 的做法复制工作区:
#     rsync -a --exclude build --exclude install ros2_car_ws_v2_iter8_tac/ <新目录>/ +
#     路径串替换 + `colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release`,
#     再按 switch_car_program.sh 文件头在车上建第四套并下发新二进制。
if [ "$FAST" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --fast 要指定跑**哪一档**的快版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --fast    → 工作区 ros2_car_ws_v2_iter8_tac_fast, 车端 ~/car_side_ws_fast"
  echo "  (--fast 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给;"
  echo "   那几个还只有「常规版」: 车端跑 ~/car_side_ws_step。)"
  exit 1
fi
# ★ --r13(2026-09-19 加): 互动半径 R=1.30 的工作区 —— 它是 **fast 工作区的逐字副本**
#   (唯一改动 wifi_distance 0.08 -> 0.58 ⇒ R = Ds+wifi = 0.72+0.58 = 1.30), 所以必须与 --fast 同用。
if [ "$R13" = 1 ] && [ "$FAST" != 1 ]; then
  echo "✗ --r13 是 --fast 的副本(只把互动半径 R 0.80 -> 1.30), 必须与 --fast 一起给:"
  echo "    exp.sh 6 --iter8 --tac --fast --r13   → 工作区 ros2_car_ws_v2_iter8_tac_fast_r13,"
  echo "      车端**仍是** ~/car_side_ws_fast(R 由地面站经 /Target_pose 下发 ⇒ 车端零改动、零下发)。"
  exit 1
fi
if [ "$R13" = 1 ] && [ ! -f "$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fast_r13/install/setup.bash" ]; then
  echo "✗ 工作区 ros2_car_ws_v2_iter8_tac_fast_r13 还没编译过(缺 install/setup.bash):"
  echo "    cd ~/桌面/小车修改/ros2_car_ws_v2_iter8_tac_fast_r13 && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"
  exit 1
fi
# ★ --stable / --handshake(2026-09-17 加): 同 --fast —— 也只有 M=9 这一档做了副本。
if [ "$STABLE" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --stable 要指定跑**哪一档**的稳定版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --stable  → 工作区 ros2_car_ws_v2_iter8_tac_stable, 车端 ~/car_side_ws_stable"
  echo "  (--stable 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给。)"
  exit 1
fi
if [ "$HANDSHAKE" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --handshake 要指定跑**哪一档**的握手版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --handshake  → 工作区 ros2_car_ws_v2_iter8_tac_handshake, 车端 ~/car_side_ws_handshake"
  echo "  (--handshake 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给。)"
  exit 1
fi
if [ "$HS2" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --hs2 要指定跑**哪一档**的 hs2 版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --hs2  → 工作区 ros2_car_ws_v2_iter8_tac_hs2, 车端 ~/car_side_ws_hs2"
  echo "  (--hs2 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给。)"
  exit 1
fi
# ★ --sync(2026-09-19 加): 同 --fast —— 也只有 M=9 这一档做了副本。
if [ "$SYNC" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --sync / --sync-hyst 要指定跑**哪一档**的同步快照版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --sync        → 基线腿(两个开关都关), 车端 ~/car_side_ws_sync"
  echo "    exp.sh 6 --iter8 --tac --sync-hyst   → 同二进制 + 两开关打开(uk 只接受本轮 + 领域滞回)"
  echo "  (--sync/--sync-hyst 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给。)"
  exit 1
fi
# ★ --sync-hyst(2026-09-19 加): 工作区 + 车端启动脚本都得先就位(车端二进制与 --sync 同一份)。
if [ "$SYNC_HYST" = 1 ]; then
  WSH="$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_sync_hyst"
  if [ ! -f "$WSH/install/setup.bash" ]; then
    echo "✗ 工作区 ros2_car_ws_v2_iter8_tac_sync_hyst 还没编译过(缺 install/setup.bash):"
    echo "    cd $WSH && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"
    exit 1
  fi
  if ! grep -q "uk_round_check', default_value='true'" "$WSH/src/car_demo_bringup/launch/distributed_car.launch.py" 2>/dev/null; then
    echo "✗ $WSH 的 distributed_car.launch.py 里 uk_round_check 默认值不是 true —— 这不是「两开关打开」的那份副本。"
    exit 1
  fi
  if ! grep -q "link_hyst_m', default_value='0.01'" "$WSH/src/car_demo_bringup/launch/distributed_car.launch.py" 2>/dev/null; then
    echo "✗ $WSH 的 distributed_car.launch.py 里 link_hyst_m 默认值不是 0.01 —— 这不是「两开关打开」的那份副本。"
    exit 1
  fi
  if [ ! -s "$HOME/桌面/小车修改/car_deploy_cache_sync_hyst/scripts/run_agent1_sync_hyst.sh" ]; then
    echo "✗ 缺车端启动脚本 car_deploy_cache_sync_hyst/scripts/run_agentN_sync_hyst.sh:"
    echo "    cd $WSH && bash tools/gen_sync_hyst_scripts.sh && bash tools/deploy_sync_hyst_scripts.sh"
    exit 1
  fi
fi
# ★ --union(2026-09-18 加): 同 --fast —— 也只有 M=9 这一档做了副本。
if [ "$UNION" = 1 ] && { [ "$ITER8" != 1 ] || [ "$TAC" != 1 ]; }; then
  echo "✗ --union 要指定跑**哪一档**的并集握手版 —— 目前只做了 M=9(口语「迭代8次」)那一档:"
  echo "    exp.sh 6 --iter8 --tac --union  → 工作区 ros2_car_ws_v2_iter8_tac_union, 车端 ~/car_side_ws_union"
  echo "  (--union 不能与 --iter4/--iter5/--iter6/--iter10/--fixed/--iter5-const 一起给。)"
  exit 1
fi
# 车端二进制只有一个位置 ⇒ fast / stable / handshake / hs2 / union 互斥(都是"换车端"的选择)
if [ $(( FAST + STABLE + HANDSHAKE + HS2 + UNION + SYNC + SNAP + ROUNDBAR )) -gt 1 ]; then
  echo "✗ --fast / --stable / --handshake / --hs2 / --union / --sync / --snap / --roundbar 不能同时给(都是车端二进制的选择, 八选一)。"
  echo "    想做 A/B 就分两场跑:  exp.sh 6 --iter8 --tac --fast   /   exp.sh 6 --iter8 --tac --union"
  exit 1
fi

# ★ --gshost(2026-09-19 加): 把六份分布式控制器**全部搬到地面站本机**跑。
#   族名 = 车端脚本后缀 ⇒ 派生源就是车上那份 run_agentN_<族>.sh, 逐字改写成本地版(单变量)。
if [ "$GSHOST" = 1 ]; then
  if   [ "$FAST" = 1 ];      then FAM=fast
  elif [ "$STABLE" = 1 ];    then FAM=stable
  elif [ "$HANDSHAKE" = 1 ]; then FAM=handshake
  elif [ "$HS2" = 1 ];       then FAM=hs2
  elif [ "$UNION" = 1 ];     then FAM=union
  elif [ "$SYNC_HYST" = 1 ]; then FAM=sync_hyst   # ★ 车端脚本 ~/run_agentN_sync_hyst.sh(= _sync + 两开关)
  elif [ "$SYNC" = 1 ];      then FAM=sync
  elif [ "$ROUNDBAR" = 1 ];  then FAM="$RB_FAM"    # ★ 车端脚本 ~/run_agentN_{roundbar,roundbar_fast}.sh
  elif [ "$SNAP" = 1 ];      then FAM=fixed_snap
  elif [ "$FIXED" = 1 ];     then FAM=fixed
  else                            FAM=step
  fi
  if [ ! -f "$WS/tools/gshost_ctl.sh" ]; then
    echo "✗ --gshost 需要 $WS/tools/gshost_ctl.sh —— 这个工作区里没有。"
    echo "  目前铺了: fast / stable / handshake / hs2 / union / sync / sync_hyst / fixed_snap / roundbar / fixed(其余族要先把那个脚本拷进去)。"
    exit 1
  fi
  if [ ! -f "$WS/install/setup.bash" ]; then
    echo "✗ --gshost 是让**地面站本机**跑控制器 ⇒ $WS 必须已经编译过(缺 install/setup.bash)。"
    echo "    cd $WS && colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release"
    exit 1
  fi
fi

# 节拍版: start_demo.sh 里按环境变量传 Δt(默认 0.1 s) —— 不写死, 方便试不同 Δt。
#   ⚠ 用**单引号**拼这段(里面要原样保留 $TICK / ${TICK_PERIOD:-0.1} 给 start_demo.sh 自己展开)。
if [ "$FIXED" = 1 ]; then
  DEMO_BLOCK='# ★ 固定采样周期 Δt(秒): 默认 @@DT@@(本场景)。想换就在起演示时给一个环境变量:
#     TICK_PERIOD=0.15 bash ~/桌面/小车修改/start_demo.sh
#   判据: 车端 ~/logfile/carN_cycle.txt 的 levels 列(每周期实际跑完的层数)应 = M。
TICK="${TICK_PERIOD:-@@DT@@}"
echo "  固定采样周期 Δt = ${TICK} s(上界 0.25: 底盘桥 watchdog 0.4 s 靠每个节拍喂)"
exec ros2 launch car_demo_bringup distributed_demo.launch.py tick_period:=$TICK'
else
  DEMO_BLOCK='exec ros2 launch car_demo_bringup distributed_demo.launch.py'
fi
# ★ 轮次屏障版: **没有 Δt** —— 下一拍什么时候采, 由"六台车都报告本轮跑满"决定, 不是定时器。
#   演示里的 tick_host 默认 barrier:=true; tick_period 在这里只剩一个用途 —— 给车端"盲发守卫"
#   换算用的 Δt 元数据(默认 0.1 s), 不影响释放节奏(实测释放间隔 ≈ 全队最慢那一轮的耗时)。
if [ "$ROUNDBAR" = 1 ]; then
  DEMO_BLOCK='# ★ 轮次屏障版: **没有 Δt**(采样时刻 = 六车都报告"本轮跑满"的那一刻)
#   tick_host 默认 barrier:=true: 收齐 /round_done1..6 ⇒ 采位姿 + 发下一拍(之后冻结);
#   其余时间 20 Hz 重发同一条(位置绝不实时更新)。tick_period 只是车端"盲发守卫"用的 Δt 元数据。
exec ros2 launch car_demo_bringup distributed_demo.launch.py'
fi
# ★地面站托管: 起演示前先确认六份控制器在**本机**运行(幂等; 车上 agent 必须已停 —— 脚本自查)。
#   放在演示 launch 之前: natnet 起来之前 agent 就在等, 位姿一到就接上, 与从前车端常驻等价。
if [ "$GSHOST" = 1 ]; then
  DEMO_BLOCK='# ★地面站托管: 先确认六份控制器在本机跑(幂等; 会先核对车上 agent 已停)
#   ⚠ CPU: 六份 agent + natnet + 记录器 挤 4 核。若轮周期明显变长, 关掉等待期自旋(省 CPU、
#     代价是轮周期中位数变长) —— 但**必须在准备阶段就设**, 因为准备的第 6b 步已经把 agent 起来了,
#     这里只会"已在跑就跳过":
#       bash tools/gshost_ctl.sh stop           # 先停
#       GS_SPIN=0 bash ~/桌面/小车修改/exp.sh 6 --iter8 --tac --fast --gshost   # 再带 GS_SPIN 重跑准备
bash tools/gshost_ctl.sh start || exit 1
'"$DEMO_BLOCK"
fi
# 把本场景的 Δt 默认值填进上面那段。用占位符是因为那段必须**单引号**写(里面的
# ${TICK_PERIOD:-...} 要留给 start_demo.sh 运行时展开), 单引号里插不进变量。
if [ "$FIXED" = 1 ]; then
  DEMO_BLOCK="${DEMO_BLOCK//@@DT@@/$DT_DEF}"
fi

if [ "$MODE" = collect ]; then
  cd "$WS" || exit 1
  if [ "$DRY" = 1 ]; then echo "  \$ bash tools/collect_data.sh $TAG   (在 $WS)"; exit 0; fi
  if [ "$GSHOST" = 1 ]; then
    echo "  【地面站托管】carN.txt / carN_step.txt / agentN.log 都在**本机** ~/logfile/ 里"
    echo "  ⇒ 本地取, 不再 ssh 上六台车(车上那三份是上一场留下的, 与本场无关)。"
    exec env GSHOST_MODE=1 bash tools/collect_data.sh "$TAG"
  fi
  exec bash tools/collect_data.sh "$TAG"
fi

cd "$WS" || exit 1
run() { printf '  $ %s\n' "$*"; [ "$DRY" = 1 ] || "$@"; }

echo "════════════════════════════════════════════════════════════"
echo "  $SCEN 实验 · 准备"
echo "  工作区: $WS"
echo "  参与车: $(for n in $CARS; do printf 'car%s ' "$n"; done)"
[ "$DRY" = 1 ] && echo "  ⚠ --dry-run: 只打印, 不执行任何命令"
echo "════════════════════════════════════════════════════════════"

# ---------- 前置: 地面站侧 DDS 传输固定 UDPv4(2026-09-20 加) ----------
# 症状(现场表现): 本机**新起**的 ROS 节点偶尔永久卡在"建 participant" —— rclpy.init() 正常、
#   Node()/rclcpp 的节点构造不返回、**一行启动日志都不打**。落到流程里就是第 7 步动作自检报
#   「临时 goal_host 的目标没生效 / 10 s 内没收到 /Sync_tick」, 或者演示里 goal_host /
#   tick_host / 记录器静默不工作 —— 而六台车其实全都好好的(位姿流照常、按键照收)。
# 成因: kill -9 掉的 ROS 进程在 /dev/shm 留下具名信号量端口锁(sem.fastrtps_portN_mutex),
#   Fast DDS 的共享内存通道只在**同机**进程之间用 ⇒ 新节点抽到那些端口就永久等锁。
#   ⇒ 这是**按端口抽签**的间歇故障: 同一秒里 python 节点建得出、C++ 节点卡死(2026-09-20 实测抓到),
#     所以"起个探针测一下"靠不住 —— 这里直接固定, 不给它抽签的机会。
# 处置: 地面站侧只留 UDPv4 内置传输。跨机通信本来就是 UDP, 本机内部少走共享内存对实验数据
#   无影响 —— 2026-09-20 那一整场真机六车实验(含两台记录器)就是这么跑的, 数据完整。
#   ⚠ 只影响本机进程; ssh 不转发环境变量 ⇒ 车端照旧(车端自己的 /dev/shm 一直是好的)。
export FASTDDS_BUILTIN_TRANSPORTS=UDPv4
echo
echo "── 前置: 地面站侧 DDS 传输 = UDPv4 ──"
echo "  避开 /dev/shm 里 kill -9 残留的僵尸端口锁(它会让新节点随机卡在「建 participant」)。"
echo "  跨机本来就是 UDP, 本机内部不走共享内存对实验数据没有影响; 车端不受影响。"

# ---------- 0. 参与车在线检查 ----------
echo
echo "── 0/8 参与车在线检查 ──"
off=''
for n in $CARS; do
  if ping -c1 -W1 "192.168.1.$((70 + n))" >/dev/null 2>&1; then
    printf '  car%s  在线 ✓\n' "$n"
  else
    printf '  car%s  ✗ 不在线\n' "$n"; off="$off car$n"
  fi
done
if [ -n "$off" ]; then
  echo
  echo "  ✗ 这些车不在线:$off"
  echo "    先按下它们的电源键(起来约 30 s), 再跑同一条命令 —— 本脚本可以原地重跑。"
  echo "    (少一台 = 全队等不到它的采样 ⇒ 一辆都不会动, 所以这里先拦住, 不往下走。)"
  exit 1
fi

# ---------- 0b. 清掉上一场残留的地面站演示节点(2026-09-19 加, 血泪) ----------
# 为什么必须做: goal_host 会一直以 10 Hz 广播 /Target_pose, 而 car_agent 的
#   **Ds / wifi(comm) / K_a / Limit 只在「启动后收到第一条 /Target_pose」时锁存一次**,
#   之后永不更新(car_agent.cpp targetPoseCb 的 !targetpose_flag_ 分支 —— 后续消息只更新目标 x/y)。
#   ⇒ 上一场(或**别的工作区**)的 goal_host 只要还活着, 刚重启的六份 agent 就会锁到**它的**参数:
#     本轮换的工作区/参数**全部静默失效** —— 车照走、日志无错、终点也对, 只有参数是上一场的。
#   (2026-09-19 实测: R=1.3 那档整场跑成了 R=0.80, 根因就是 06:10 起的 union 演示孤儿 goal_host。)
# ⚠ natnet **绝不能杀**(它是六车共用的位姿源, 杀了全队没位姿); 键盘窗口也不动(只在按键时才发消息)。
echo
echo "── 0b/8 清残: 上一场遗留的 goal_host / 记录器 / 演示 launch ──"
stray=0
kill_one() {   # $1=pid  $2=说明
  local exe; exe=$(readlink -f "/proc/$1/exe" 2>/dev/null || true)
  printf '  ✗ 残留 %s pid=%s\n      %s\n' "$2" "$1" "${exe:-?}"
  [ "$DRY" = 1 ] || kill "$1" 2>/dev/null
  stray=$((stray + 1))
}
for p in $(pgrep -f '[g]oal_host' 2>/dev/null); do kill_one "$p" "goal_host(/Target_pose 发布者)"; done
for p in $(pgrep -f '[r]ecord_poses' 2>/dev/null); do kill_one "$p" "record_poses"; done
for p in $(pgrep -f '[r]ecord_vsafes' 2>/dev/null); do kill_one "$p" "record_vsafes"; done
for p in $(pgrep -f '[t]ick_host' 2>/dev/null); do kill_one "$p" "tick_host"; done
for p in $(pgrep -f '[d]istributed_demo\.launch\.py' 2>/dev/null); do kill_one "$p" "演示 launch 父进程"; done
if [ "$stray" = 0 ]; then
  echo "  没有残留 ✓"
else
  echo "  ⇒ 清掉 $stray 个。**不清的后果**: 残留 goal_host 会让本轮参数静默失效(见上)。"
  [ "$DRY" = 1 ] || sleep 1
fi

# 0b-2. 撤掉上一场的 start_demo.sh(2026-09-19 加, 同一个血案的第二个入口)
# 为什么: start_demo.sh 里 `cd "$WS"` 写的是**生成它的那次**工作区, 而且它只在准备
#   **跑完最后一步**时才重写。⇒ 只要准备中途失败/被 Ctrl+C(第 7 步自检没过就会退出),
#   留在那儿的还是**上一场**的启动器, 里面指向别的工作区 —— 之后每次敲
#   `bash start_demo.sh` 起的都是那个旧场景(参数批/半径全是旧的), 而横幅一闪而过,
#   很容易当成"这次跑的就是新档"。(实测: 06:10 union 场的启动器在 09:20~09:29 被用了 4 次。)
# ⇒ 准备一开始就删掉它: 准备没跑完就没有可用的启动器, 宁可让你重跑准备, 也不让你起错场景。
SD="$EXP_DIR/start_demo.sh"
if [ -f "$SD" ]; then
  if [ "$DRY" = 1 ]; then
    echo "  (dry-run) 会撤掉上一场的启动器: $SD"
  else
    rm -f "$SD"
    echo "  ⇒ 已撤掉上一场的启动器(准备跑完会重新生成本场景的): start_demo.sh"
  fi
fi

# ---------- 1. 串口桥 ----------
echo
echo "── 1/8 串口桥 chassis_bridge(常驻, 已在跑会跳过)──"
run bash tools/car_side_ctl.sh start-bridges $CARS

# ---------- 2. 车端步长脚本 ----------
echo
if [ "$TAC" = 1 ] || [ "$FIXED" = 1 ]; then
  echo "── 2/8 车端脚本钉成 step_mode:=paper(论文 W⁻¹ 动态步长; 只改脚本, 不重启)──"
  echo "  链路步长 2/(|Gi|²+|Gj|²)、速度盒步长 2/|Gi|² 逐轮自适应(邻居越多越挤 ⇒ 步长越小);"
  echo "  这两个值由每台车自己算、自己记(carN_step.txt, 收数据时一并带走)。"
  if [ "$ROUNDBAR" = 1 ]; then
    echo "  ★ 本次是轮次屏障版 ⇒ 车端 ~/run_agentN_$RB_FAM.sh **生成时就写死了 step_mode:=paper**"
    echo "    (部署时定型), 不需要也不能用 set_step_mode.sh 改 —— **本步跳过**, 脚本一个字不动。"
  elif [ "$SNAP" = 1 ]; then
    echo "  ★ 本次是快照节拍版 ⇒ 车端 ~/run_agentN_fixed_snap.sh **生成时就写死了 step_mode:=paper**"
    echo "    (部署时定型), 不需要也不能用 set_step_mode.sh 改 —— **本步跳过**, 脚本一个字不动。"
  elif [ "$FIXED" = 1 ]; then
    echo "  ⚠ 本次是节拍版 ⇒ 改的是车上 **_fixed 那套**脚本(~/run_agentN_fixed.sh),"
    echo "    与 _step 那套、原版脚本都无关(--fixed 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --fixed
  elif [ "$FAST" = 1 ]; then
    echo "  ⚠ 本次是**快版** ⇒ 改的是车上 **_fast 那套**脚本(~/run_agentN_fast.sh),"
    echo "    与 _step/_fixed 那套、原版脚本都无关(--fast 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --fast
  elif [ "$STABLE" = 1 ]; then
    echo "  ⚠ 本次是**稳定版** ⇒ 改的是车上 **_stable 那套**脚本(~/run_agentN_stable.sh),"
    echo "    与 _step/_fixed/_fast 那套、原版脚本都无关(--stable 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --stable
  elif [ "$HANDSHAKE" = 1 ]; then
    echo "  ⚠ 本次是**握手版** ⇒ 改的是车上 **_handshake 那套**脚本(~/run_agentN_handshake.sh),"
    echo "    与 _step/_fixed/_fast/_stable 那套、原版脚本都无关(--handshake 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --handshake
  elif [ "$HS2" = 1 ]; then
    echo "  ⚠ 本次是**hs2 版** ⇒ 改的是车上 **_hs2 那套**脚本(~/run_agentN_hs2.sh),"
    echo "    与 _step/_fixed/_fast/_stable/_handshake 那套、原版脚本都无关(--hs2 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --hs2
  elif [ "$UNION" = 1 ]; then
    echo "  ⚠ 本次是**并集握手版** ⇒ 改的是车上 **_union 那套**脚本(~/run_agentN_union.sh),"
    echo "    与 _step/_fixed/_fast/_stable/_handshake/_hs2 那套、原版脚本都无关(--union 参数已带上)。"
    run bash tools/set_step_mode.sh paper --no-restart --union
  else
    run bash tools/set_step_mode.sh paper --no-restart
  fi
else
  echo "── 2/8 车端脚本钉成 step_mode:=const(只改脚本, 不重启)──"
  run bash tools/set_step_mode.sh const --no-restart
fi

# ---------- 3. 本次不参与的车 ----------
echo
if [ "$NC" = 4 ]; then
  echo "── 3/8 停掉 car5/car6 的 agent(本次四车实验不参与)──"
  extra=''
  for n in 5 6; do
    ping -c1 -W1 "192.168.1.$((70 + n))" >/dev/null 2>&1 && extra="$extra $n"
  done
  if [ -n "$extra" ]; then
    run bash tools/car_side_ctl.sh stop-agents $extra
  else
    echo "  car5/car6 不在线, 无需处理"
  fi
else
  echo "── 3/8 六车全参与, 无需清理(本步跳过)──"
fi

# ---------- 4. 重启 agent ----------
echo
if [ "$GSHOST" = 1 ]; then
  echo "── 4/8 ★ 【地面站托管】停掉车上 agent(控制器改到本机跑, 见 6b 步)──"
elif [ "$ROUNDBAR" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh $RB_FAM: 停旧 + 起新)──"
elif [ "$SNAP" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh fixed_snap: 停旧 + 起新)──"
elif [ "$FIXED" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh fixed: 停旧 + 起新)──"
elif [ "$FAST" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh fast: 停旧 + 起新)──"
elif [ "$STABLE" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh stable: 停旧 + 起新)──"
elif [ "$HANDSHAKE" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh handshake: 停旧 + 起新)──"
elif [ "$HS2" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh hs2: 停旧 + 起新)──"
elif [ "$UNION" = 1 ]; then
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh union: 停旧 + 起新)──"
elif [ "$SYNC" = 1 ]; then
  if [ "$SYNC_HYST" = 1 ]; then
    echo "── 4/8 ★ 重启 agent(switch_car_program.sh sync_hyst: 停旧 + 起新, 两开关打开)──"
  else
    echo "── 4/8 ★ 重启 agent(switch_car_program.sh sync: 停旧 + 起新)──"
  fi
else
  echo "── 4/8 ★ 重启 agent(switch_car_program.sh step: 停旧 + 起新)──"
fi
echo "  ⚠ 这一步会停掉正在跑的 agent(车会因桥的 0.4 s watchdog 停下)。"
echo "    上一组实验请先在地面站按过 BACKSPACE, 并确认场地没人。"
if [ "$ROUNDBAR" = 1 ]; then
  echo "  轮次屏障版: 起来的是 ~/car_side_ws_$RB_FAM 那套 agent(uk BEST_EFFORT / 等待期自旋 8000 µs"
  echo "    / 每跑满一整轮发一条 /round_doneN / 空转期按 200 Hz 重发最后一条 vsafe)。"
  echo "  ⚠ 它订的 /Sync_tick 同样是 **PoseArray 位置快照** ⇒ 必须配**本工作区**的演示: 演示里的"
  echo "    tick_host 默认 barrier:=true, **收齐六台 /round_doneN 才采下一拍**; 跑别的工作区的"
  echo "    tick_host(= 固定 Δt 定时器)= 位置会被「实时更新」⇒ 本档要保证的那条性质就没了"
  echo "    (位置本身仍然一致, 但「哪一份位置配车队跑到哪一步」不一致)。"
  echo "  ⚠ 车起来之后**不会自己动**: 要有节拍源 —— 第 ② 步起的演示, 或第 7 步自检自己起的节拍源"
  echo "    (自检那个是本工作区的 tick_host, 也是屏障模式: 认不到六台报告 ⇒ 走 0.5 s 屏障超时,"
  echo "     车照样每 0.5 s 拿到一份新快照 ⇒ 动作自检的 10 cm 位移照常能过)。"
elif [ "$SNAP" = 1 ]; then
  echo "  快照节拍版: 起来的是 ~/car_side_ws_fixed_snap 那套 agent(uk 是 BEST_EFFORT / 等待期自旋 8000 µs)。"
  echo "  ⚠ 它订的 /Sync_tick 是 **PoseArray 位置快照** ⇒ 必须配**本工作区**的演示: 演示里的 tick_host"
  echo "    每 Δt 发一条「六车同一拍位置」的快照; 跑别的工作区的 tick_host(发 Int64 序号)= 话题类型"
  echo "    不匹配 ⇒ 一条节拍都收不到 ⇒ 车原地不动(不是故障, 是本版选定的失效模式)。"
  echo "  ⚠ 车起来之后**不会自己动**: 要有节拍源 —— 第 ② 步起的演示, 或第 7 步自检自己起的临时节拍源。"
elif [ "$FIXED" = 1 ]; then
  echo "  节拍版: 起来的是 ~/car_side_ws_fixed 那套 agent(多订阅一个 /Sync_tick)。"
  echo "  ⚠ 它起来之后**不会自己动**: 车要动得有节拍源 —— 也就是第 ② 步起的演示(演示里的"
  echo "    tick_host 每 Δt 发一条), 或第 7 步自检自己起的那个临时节拍源。"
fi
if [ "$FAST" = 1 ]; then
  if [ "$GSHOST" = 1 ]; then
    echo "  快版: 【地面站托管】本机跑的是从车上 ~/run_agentN_fast.sh 逐字派生的 run_agentN_gshost_fast.sh"
    echo "    (工作区换成本机 $WS), 所以 uk 仍是 **BEST_EFFORT**、spin_wait_us 仍是 8000。"
    echo "  ⚠ 六份必须**同时起**(uk 的 QoS 是 BEST_EFFORT, 与其它族混跑 = 采样屏障永不满足、车不动"
    echo "    且日志无 WARN)。6b 步是一起起的; 车上那套已经全停(第 4 步), 不会两套抢 vsafe。"
  else
    echo "  快版: 起来的是 ~/car_side_ws_fast 那套 agent(uk 发布端是 **BEST_EFFORT**)。"
    echo "  ⚠ 它必须**六台同时跑**: 与 step/orig 混跑时 uk 静默不通(采样屏障永不满足 ⇒ 车不动,"
    echo "    而且日志里一条 WARN 都没有)。第 0 步已确认六车都在线, 切换脚本末尾还会复核指纹。"
  fi
fi
if [ "$STABLE" = 1 ]; then
  echo "  稳定版: 起来的是 ~/car_side_ws_stable 那套 agent —— 二进制 = 快版 + 两项**稳定性**改造:"
  echo "    S1 邻域判定带跨轮滞回(进入门限仍是 R, 退出门限 R+0.05 m);"
  echo "    S2 采样屏障只等**会耦合**的邻居。目的: 消掉 R 边界上的「单边链路」(e 突增的根因)。"
  echo "  ⚠ 与快版同样必须**六台同时跑**(uk 仍是 BEST_EFFORT); 离线可比, 但 --stable 那套"
  echo "    参数的默认值 = 稳定版(6 车不能混 --fast/--stable 的车端)。"
  echo "  做 A/B: 分两场跑(第 4 步会自己切到对应的车端), 差的就只是这两项。"
fi
if [ "$HANDSHAKE" = 1 ]; then
  echo "  握手版: 起来的是 ~/car_side_ws_handshake 那套 agent —— 二进制 = 稳定版 + 三项**握手**改造:"
  echo "    H1 采样屏障按**距离**判(间距 ≤ R+0.10 m 的近邻, 本轮一定等到它的本轮采样);"
  echo "    H2 本轮采样唯一快照(发给邻居的与自己判连接用同一份值);"
  echo "    H3 采样序号(只决定要不要覆盖手上那份位置)。"
  echo "    目的: 消掉「单边链路」—— 一侧算约束、另一侧不算, 那一侧独自承担整个相对速度差、"
  echo "    修正量超过限速(e 突增的直接原因)。"
  echo "  ⚠ 与稳定版同样必须**六台同时跑**(uk 仍是 BEST_EFFORT); 6 车不能混 --fast/--stable/--handshake 的车端。"
  echo "  做 A/B: 分两场跑, 对照腿用 --stable, 处理腿用 --handshake, 差的就只是这三项。"
  echo "  ⚠ H2/H3 **没有开关**(它们是"两侧看到同一份数据"的前提); 想要 band=0 的对照腿,"
  echo "    必须在车端脚本那一行上改(不重编译、不重下发):"
  echo "      六车: sed -i 's/handshake_band:=0.10/handshake_band:=0.0/' ~/run_agent?_handshake.sh"
  echo "      (改完必须重启 agent —— 参数只在启动时锁存)"
fi

if [ "$HS2" = 1 ]; then
  echo "  hs2 版: 起来的是 ~/car_side_ws_hs2 那套 agent —— 二进制 = 握手版 + **末段助推**:"
  echo "    离目标 ≤2 cm 且 |u_aim| < 4 mm/s 时抬到 4 mm/s(指向目标); 离目标 ≤1 mm 直接给 0。"
  echo "    治的是终点误差: 底盘速度死区 ≈1.2~1.5 mm/s, u_aim = 0.4·Δp 在 Δp≈3~4 mm 处走不动。"
  echo "  ⚠ 与握手版同样必须**六台同时跑**(uk 仍是 BEST_EFFORT); 6 车不能混 --fast/--stable/--handshake/--hs2。"
  echo "  做 A/B: 对照腿 --handshake, 处理腿 --hs2, 差的就只是末段助推那两个参数(不用重编译/重下发)。"
  echo "  ⚠ 助推只在**末段 2 cm** 生效、且叠加在安全投影**之前** ⇒ 途中行为与握手版一致"
  echo "    (离线同参数 A/B: 全程最小间距两次同为 0.6967 m, 位对位相同)。"
fi

if [ "$UNION" = 1 ]; then
  echo "  并集握手版: 起来的是 ~/car_side_ws_union 那套 agent —— 二进制 = **快版** + 一处改动:"
  echo "    有效邻居集取**并集**: N_i = N_i^自己 ∪ { j : j 的 uk 声明\"我把 i 当邻居\" }"
  echo "    ——「只要有一端判相连, 两端就都按相连处理」。"
  echo "    目的: 消掉「单边链路」—— 一侧算约束、另一侧不算, 那一侧独自承担整个相对速度差、"
  echo "    修正量超过限速(e 突增/尖峰的直接原因)。实测 0.01% 的不一致判定造成了 100% 的超界点。"
  echo "  ⚠ 与快版同样必须**六台同时跑**(uk 仍是 BEST_EFFORT); 6 车不能混 --fast/--union 的车端。"
  echo "  做 A/B: 对照腿 --fast, 处理腿 --union, 差的就只是这一处(同参数、同目标表、同地面站)。"
  echo "  ⚠ 现场单变量 A/B 也可以不换场: 把车端脚本那一行的 link_agree:=union 改成 self 再重启"
  echo "    agent ⇒ **逐位退回 --fast**(link_agree=self = 只信自己的判定, 就是原判据)。"
  echo "    ⚠⚠ 改完**必须**看车端 ~/logfile/agentN.log 里 "node started" 行的 link_agree= 是不是 self:"
  echo "    2026-09-18 之前 launch 没转发这个参数 ⇒ sed 只改了没人读的那一行, 两边跑的是同一套逻辑"
  echo "    (静默空 A/B)。已在 distributed_car.launch.py 里接上, 启动行即为生效值。"
  echo "    同二进制 A/B 实测(2026-09-18, 两腿起点对齐: 下→上 ≤0.7cm / 右→左 均匀偏 ~10cm):"
  echo "      真·漏判 66 → 13 行(26 → 8 轮, -80%/-69%), 误激活 32 → 24 行(21 → 12 轮) —— 两类都降。"
  echo "    口径: 「行」= 一个 (轮,层,链路) 判定; 「轮」= 去重到 (轮,链路)。"
  echo "    复算: python3 ros2_car_ws_v2_iter8_tac_union/tools/link_single_side_report.py <数据目录....>"
fi


if [ "$SYNC" = 1 ]; then
  echo "  同步快照版: 起来的是 ~/car_side_ws_sync 那套 agent —— 二进制 = **并集握手版** + 公共快照:"
  echo "    ① 一条链路 (i,j)(i<j) 只由**车号小的 i** 定两个采样号, 随采样广播出去、j 照做 ⇒ 两端同一对数;"
  echo "    ② 判定位**本地从冻结的那一对数算**(不读对端随采样夹带的那份位图 —— 那份是它公布那一号"
  echo "       那一轮算的, 与冻结的对天然错开, 实测把活跃链路最大距离顶到 0.8108 m);"
  echo "    ③ 相位锁: 从车开轮前等一下定号方**本轮**的新采样(只等车号更小的 ⇒ 严格偏序, 无死锁),"
  echo "       等不到(默认 10 ms)先放行, 次数写进 carN.txt 第 39 列(第 40 列 = 等待毫秒)。"
  echo "    目的(0919 任务说明 §【二】): 两端各自用'自己的位姿 + 手上最新一份邻居采样'算距离 ⇒"
  echo "    Δd 中位 0.03~0.11 mm、P90 ~2 mm、≡0 只占 13~18%, 判定位在 R 的边界带里两端不一致。"
  echo "  ⚠ 与并集版同样必须**六台同时跑**(uk 仍是 BEST_EFFORT); 6 车不能混 --fast/--union/--sync。"
  echo "  做 A/B: 对照腿 --union, 处理腿 --sync, 差的就只是上面这三条(同参数、同目标表、同地面站)。"
  echo "  ⚠ 现场单变量 A/B 不用换场: 把车端脚本那一行的 geom_snap:=true 改成 geom_snap:=false"
  echo "    + 重启 agent ⇒ **逐位退回 --union**; 只想关相位锁就把 snap_phase_ms:=10.0 改成 0。"
  echo "    ⚠⚠ 改完**必须**看车端 ~/logfile/agentN.log 里 \"node started\" 行的 geom_snap=/snap_phase_ms=;"
  echo "      launch 已转发这两个参数(distributed_car.launch.py), 启动行即为生效值。"
  echo "  离线实测(2026-09-19, 同机同期 A/B, 六车闭环): 活跃链路 Δd ≡0 **100%**、P90 0.000 mm、"
  echo "    活跃链路最大距离 **0.8000 m**(并集版 0.8108)、单边链路时刻 15/场、最小间距 0.6978 m。"
  echo "    复算(在 $(basename "$WS") 里跑):"
  echo "      python3 tools/data_sentinel.py <数据目录>            # 哨兵(任务 E)"
  echo "      bash   tools/acceptance_scorecard.sh <数据目录>     # 验收读数"
  if [ "$SYNC_HYST" = 1 ]; then
    echo
    echo "  ★★★ 本次是**同步快照版 + 两开关打开**(--sync-hyst):"
    echo "    · 车端 = 与 --sync **同一份二进制** ~/car_side_ws_sync(一个字没改), 只是起的是"
    echo "      ~/run_agentN_sync_hyst.sh —— 那份脚本比 run_agentN_sync.sh 只多两行 launch 参数:"
    echo "        uk_round_check:=true   任务 B「uk 只接受本轮」(uk 带上发送方轮号, 轮号对不上就不收)"
    echo "        link_hyst_m:=0.01      任务 C「领域滞回」半宽(米): 进入 R−h / 退出 R+h"
    echo "    · 地面站工作区 ros2_car_ws_v2_iter8_tac_sync_hyst = sync 工作区的逐字副本, 唯一改动就是"
    echo "      distributed_car.launch.py 里这两个开关的**默认值**(false→true / 0.0→0.01)"
    echo "      ⇒ 与 --sync 是**严格单变量 A/B**(同参数、同目标表、同二进制, 只差这两行)。"
    echo "    · ⚠ 滞回会把「活跃链路最大距离」顶到 **R+h = 0.81 m** —— 这是滞回**有意**的效果,"
    echo "      **不是缺陷**: 边界带上两端判定不再来回抖, 代价是链路要到 R+h 才断开。"
    echo "      拿 --sync 腿的「活跃链路最大距离 = R(±1mm)」当判据对比时, 本条要按 0.81 读。"
    echo "    · 现场退回基线: 把 sync_hyst 脚本那两行 sed 成 false / 0.0 + 重启 agent,"
    echo "      或直接跑 `exp.sh 6 --iter8 --tac --sync`(同二进制, 只换启动脚本)。"
    echo "    · ⚠⚠ 起完 agent **必须**核一遍生效值(launch 不转发参数会静默空跑, 本项目踩过两次):"
    echo "      grep -m1 'distributed_car.launch:' ~/logfile/agent1.log   (在车上; 应见 uk_round_check=True"
    echo "      与 link_hyst_m=0.01 —— 本次准备的第 4 步已自动核对并打印)"
  fi
fi

# ---- 4a ★ 钉车端 K_b: **每个场景都做**(不分成两组) ----
echo
echo "  ── 4a ★ 先钉车端 K_b(= 论文 alpha)──"
echo "     K_b 是论文 α 的另一支(只有 dist<Ds 时用), /Target_pose 里**没有它的槽位** ⇒"
echo "     地面站下发不到它, 只能由车端 launch 的 k_b_override 参数钉; 那个参数是启动脚本"
echo "     从车上的 ~/kb_override.txt 读出来的 ⇒ **必须在重启 agent 之前写**。"
echo "     本场景($SCEN)⇒ K_b = $KB_VAL"
echo "     ⚠ 2026-09-16 起 **_step(固定迭代次数)与 _fixed(节拍)两套脚本都读这个文件, 而且"
echo "       共用同一个 ~/kb_override.txt** ⇒ 换场景不重写它, 上一场景的 α 会静默留到下一次。"
echo "       (所以这一步对所有场景都做; 以前只在节拍版里做, 那时 _step 不读文件。)"
run bash tools/set_kb_override.sh "$KB_VAL"

# ---- 4c ★ 地面站托管: 逐字派生六份本机脚本 ----
if [ "$GSHOST" = 1 ]; then
  echo
  echo "  ── 4c ★ 【地面站托管】从车上那份 run_agentN_${FAM}.sh 逐字派生本地版 ──"
  echo "     car_agent 本来就是**网络透明**的: 只订阅本车位姿 + /Target_pose + /Car/key、"
  echo "     与其它 agent 交换 /Samples_CarN 与 /uk_messageN、发布 /carN_vsafe(车端桥订阅它)。"
  echo "     ⇒ 六份全放本机跑, 车端只剩 chassis_bridge。**不改车端代码、不重编译、不重下发。**"
  echo "     派生只改 4 处(工作区 source / kb_override 路径 / 日志路径 / spin_wait_us 可覆盖),"
  echo "     标定值(correctpi3/yaw_sign/heading_offset_deg)与 launch 参数逐字未动 ⇒ 单变量成立。"
  run bash tools/gshost_ctl.sh gen "$FAM" "$KB_VAL"
fi
# ★ 2026-09-19 加: 非 --gshost 的场景也要先确认**本机**没有上一场 --gshost 留下的六份 agent ——
#   否则车端那份与本机那份会同时往同一个 /carN_vsafe 发指令(桥收到哪条算哪条)。
if [ "$GSHOST" != 1 ] && [ -f tools/gshost_ctl.sh ] && pgrep -f '[c]ar_agent' >/dev/null 2>&1; then
  echo "  ⚠ 本机还有 car_agent 在跑(上一场的 --gshost 留下的)⇒ 先停掉, 免得与车端抢 /carN_vsafe。"
  run bash tools/gshost_ctl.sh stop
fi
echo
if [ "$GSHOST" = 1 ]; then
  # 车上 agent 必须全停: 否则两套 agent 同时往同一个 /carN_vsafe 发指令(桥收到哪条算哪条)。
  # 桥**不动** —— 它照常收 /carN_vsafe, 0.4 s watchdog 仍然兜底。
  run bash tools/car_side_ctl.sh stop-agents $CARS
  # ★ 2026-09-19 加: **本机那六份也必须停掉(再由 6b 步重起)** —— 同样因为实验参数只在启动时
  #   锁存一次: 本机 agent 要是上一场就起着, gshost_ctl.sh start 会"已在跑就跳过" ⇒
  #   本轮换的工作区/参数对它**完全无效**(2026-09-19 实测: R=1.3 那档整场跑成 R=0.80)。
  #   停掉之后 6b 步重起: 那时残留 goal_host 已被 0b 步清掉、新演示还没起 ⇒ 锁到的是本场参数。
  run bash tools/gshost_ctl.sh stop
elif [ "$ROUNDBAR" = 1 ]; then
  run bash tools/switch_car_program.sh "$RB_FAM"
elif [ "$SNAP" = 1 ]; then
  run bash tools/switch_car_program.sh fixed_snap
elif [ "$FIXED" = 1 ]; then
  run bash tools/switch_car_program.sh fixed
elif [ "$FAST" = 1 ]; then
  run bash tools/switch_car_program.sh fast
elif [ "$STABLE" = 1 ]; then
  run bash tools/switch_car_program.sh stable
elif [ "$HANDSHAKE" = 1 ]; then
  run bash tools/switch_car_program.sh handshake
elif [ "$HS2" = 1 ]; then
  run bash tools/switch_car_program.sh hs2
elif [ "$UNION" = 1 ]; then
  run bash tools/switch_car_program.sh union
elif [ "$SYNC" = 1 ]; then
  if [ "$SYNC_HYST" = 1 ]; then
    run bash tools/switch_car_program.sh sync_hyst
  else
    run bash tools/switch_car_program.sh sync
  fi
else
  run bash tools/switch_car_program.sh step
fi

# ---- 4b ★ (仅 --sync-hyst) 逐车核对两开关**真的**传到了 agent ----
#   「启动脚本里写着」≠「agent 真在用」: launch 一旦不转发某个参数, 节点就用**编译期默认值**,
#   现场 sed 车端脚本那一行就变成"改没人读的那一行"(silent null A/B, 本项目踩过两次)。
#   这里读的是 agent 自己打的那行启动行 —— 真值, 顺手也能抓出"六台混了两种起法"。
if [ "$ROUNDBAR" = 1 ]; then
  echo
  echo "── 4b ★ 核对六台起的**就是 _$RB_FAM 那套**(读车端 agentN.log 的启动行; 真值)──"
  echo "   本档与 --snap 同话题同消息类型 ⇒ **起错族不会报错**, 只会静默地少发 /round_doneN,"
  echo "   表现是「每一拍都靠 0.5 s 屏障超时兜底」(车照走, 但一卡一卡) ⇒ 按 ↑ 之前先在这核一遍。"
  run bash tools/check_roundbar_agents.sh || {
    echo
    echo "  ✗ 有车不是 _$RB_FAM 那套 ⇒ 停在这里(这种数据里「轮次屏障」根本没在工作)。"
    echo "    重跑第 4 步: bash tools/switch_car_program.sh $RB_FAM   (六台一起切)"
    exit 1
  }
elif [ "$SYNC_HYST" = 1 ]; then
  echo
  echo "── 4b ★ 核对两开关已生效(读车端 agentN.log 的启动行; 真值)──"
  run bash tools/check_sync_hyst_switches.sh || {
    echo
    echo "  ✗ 两开关没核过 ⇒ 停在这里(这种情况下的数据不是 --sync-hyst 腿的数据)。"
    echo "    修法(在 $WS 里): bash tools/switch_car_program.sh sync_hyst   # 六台同值重起"
    exit 1
  }
fi

# ---------- 5. natnet ----------
echo
echo "── 5/8 natnet ──"
if pgrep -f "[n]atnet_node" >/dev/null 2>&1; then
  echo "  natnet 已在跑 → 跳过(要强制重启、刷新 Motive 的刚体映射: bash tools/start_natnet.sh $NC)"
else
  run bash tools/start_natnet.sh $NC
fi

# ---------- 6. 串口桥复位(自检前) ----------
echo
echo "── 6/8 ★ 串口桥复位: 把桥的使能闸门复位成「开」──"
echo "  chassis_bridge 有自己的一套使能闸门: 只被 ENTER 打开、BACKSPACE 关掉、↑ 不管用,"
echo "  而且不打任何日志。它关着时 agent 一切正常(照跑轮次、照发非零 vsafe、日志照写),"
echo "  只有车不动 —— 这就是「实验一开始有一两台车不动、等一两分钟才连上」的根因。"
echo "  闸门读不出来, 只能靠重启复位。先复位一次, 好让第 7 步的自检结果可信"
echo "  (自检里没动 = 真有问题, 而不是「闸门没开」)。"
if ! run bash tools/car_side_ctl.sh restart-bridges $CARS; then
  echo
  echo "  ✗ 有车的串口桥没起来(没有桥 = 那台车永远不动)⇒ 停在这里, 不往下走。"
  echo "    重跑本条命令; 还不行就上车看 ~/logfile/bridgeN.log。"
  exit 1
fi

# ---------- 6b. ★ 地面站托管: 起六份本机 agent ----------
if [ "$GSHOST" = 1 ]; then
  echo
  echo "── 6b/8 ★ 【地面站托管】起六份控制器(本机)──"
  echo "  必须在第 7 步动作自检**之前**起来: 自检要让每台车真挪 10 cm, 而 vsafe 正是这六份"
  echo "  本机 agent 发出来的(车上已经没有 agent 了)。"
  echo "  ⚠ 六份 agent 都在这台机器上(实测车端每份约 30% 核; 本机与车端 NUC 同为 4 核),"
  echo "    再加上 natnet + 记录器 ⇒ 偏紧。若轮周期明显变长, 起演示时给 GS_SPIN=0"
  echo "    关掉等待期自旋(见 start_demo.sh 里的提示), 或者先把地面站记录器停掉。"
  if ! run bash tools/gshost_ctl.sh start; then
    echo
    echo "  ✗ 本机 agent 没起全 ⇒ 停在这里。看 ~/logfile/agentN.log。"
    exit 1
  fi
fi

# ---------- 7. 动作自检 ----------
echo
# ★ 2026-09-16 加 SKIP_MOTION_CHECK=1: 跳过这一步(以及它收尾的 BACKSPACE ⇒ 闸门保持"开")。
if [ "${SKIP_MOTION_CHECK:-0}" = 1 ]; then
  echo "── 7/8 ★ 动作自检: **已跳过**(SKIP_MOTION_CHECK=1)──"
  echo "  ⚠ 跳过的后果: ①没有阻塞式位姿流检查; ②没有「每台车真的挪 10 cm」的验证;"
  echo "     ③**同时跳过了它收尾的 BACKSPACE** ⇒ 桥的使能闸门保持第 6 步复位后的「开」。"
  echo "  什么时候可以用: 车能动、但自检因为**几何原因**误报 —— 典型是两台车靠得比 Ds 还近、"
  echo "  自检的目标点(各车朝场地中心 10 cm)落在对方的避碰区里 ⇒ 优化结果 u≈0, 车被合法地"
  echo "  顶住不动。2026-09-16 实测: car4(0.82,-0.45) 与 car5(0.20,-0.58) 相距 0.637 m < Ds 0.67,"
  echo "  两台的路互相堵死 ⇒ car4/5/6 只挪了 2.0~2.5 cm 就停住, 而 car4.txt/car5.txt 的"
  echo "  第 5/6 列(agent 算出的 vsafe)都是 -0.0003 上下 ≈ 0 ⇒ 是约束顶住, 不是没电/没串口。"
  echo "  自己核这三条(全过就说明链路是通的, 可以跳过自检):"
  echo "    ① 桥日志有 'Serial port /dev/ttyUSB0 opened';  ② agent 日志有 '收到实验参数';"
  echo "    ③ ~/logfile/carN.txt 行数在涨, 且第 5/6 列 ≈0 时车确实离目标还有距离。"
  echo "  ⇒ 本步跳过, 直接进第 8 步(桥复位, 把闸门留给实验)。"
else
echo "── 7/8 ★ 动作自检: 位姿阻塞检查 + 让每台车真的挪 10 cm ──"
echo "  ⚠ 这一步每台车会朝场地中心挪约 10 cm(很慢, 起始约 4 cm/s): 场地里别站人、别放东西。"
echo "    自检结束会发 BACKSPACE 全停; 之后第一次按 ↑ 时它们会自己走回「上」组的位置。"
echo "  先做**阻塞式**位姿检查(任何一台没位姿流 ⇒ 全队一辆都不会动, 就地拦住), 再起一个临时"
echo "  goal_host(与正式演示同一个二进制 ⇒ 实验参数逐位相同, 只覆盖目标表), 发 ENTER 使能,"
echo "  然后逐台看实测位移。有一台不动就停在这里 —— 先修车, 别浪费一次实验。"
MC_CMD='unset VIRTUAL_ENV; export PATH="/usr/bin:$PATH"; source /opt/ros/jazzy/setup.bash && export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && source install/setup.bash && python3 tools/motion_check.py --n '"$NC"
echo "  \$ ($MC_CMD)"
if [ "$DRY" = 1 ]; then
  echo "  <-- 这里会打印 $(for n in $CARS; do printf 'car%s ' "$n"; done)的频率/坐标, 然后让每台车挪 10 cm 并逐台判定 ✓/✗"
elif [ ! -f install/setup.bash ]; then
  echo "  ✗ 没找到 install/setup.bash —— 本工作区还没编译过, 先跑:"
  echo "      cd $WS && colcon build --packages-select ground_station car_demo_bringup"
  exit 1
else
  if ! bash -c "$MC_CMD"; then
    echo
    echo "  ✗ 动作自检没过 ⇒ 停在这里: 先按上面的提示把点名的车修好, 再重跑 exp.sh。"
    echo "    ⚠ 若已确认车没问题(桥开了串口/agent 锁存了参数/carN.txt 行数在涨), 只是被"
    echo "      几何顶住(第 5/6 列 vsafe ≈0), 可用 SKIP_MOTION_CHECK=1 重跑本条命令跳过本步。"
    exit 1
  fi
fi
fi   # ← SKIP_MOTION_CHECK

# ---------- 8. 串口桥复位(最终状态) ----------
echo
echo "── 8/8 ★ 串口桥复位: 留给实验的最终状态 = 闸门开 ──"
echo "  第 7 步收尾发的 BACKSPACE 把六台桥的闸门又关上了 ⇒ 必须在这里再复位一次。"
echo "  ⚠ 这是准备阶段的**最后一步**: 之后本轮不再发任何按键 ⇒ 留给实验的状态一定是"
echo "    「闸门开」—— 实验里就算使能键漏送到某台车的桥, 它也照样执行命令。"
if ! run bash tools/car_side_ctl.sh restart-bridges $CARS; then
  echo
  echo "  ✗ 有车的串口桥没起来 ⇒ 停在这里, 不要开始实验(那台车不会动)。"
  exit 1
fi

# ---------- 生成 start_demo.sh ----------
echo
echo "── 生成 start_demo.sh(按本次场景写好目录与环境)──"
SD="$HOME/桌面/小车修改/start_demo.sh"
echo "  $SD"
if [ "$DRY" = 0 ]; then
  cat > "$SD" <<EOF
#!/bin/bash
# 由 exp.sh 生成(每次准备都会重写) —— 在正确的目录、用正确的环境起【$WHAT】演示。
# 本次场景: $SCEN   (想换场景 ⇒ 重跑  bash ~/桌面/小车修改/exp.sh $NC$ITOPT)
# 键盘不在这里: 演示启动后会自己弹出一个「键盘」终端, 方向键在那个窗口里按。
# ⚠ 真机绝不 export ROS_DOMAIN_ID(42 只用于离线仿真)。
cd "$WS" || exit 1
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
  echo "  ⇒ 先重跑准备(第 0b 步会清残留):  bash ~/桌面/小车修改/exp.sh $NC$ITOPT"
  echo "     或手动 kill 上面列出的那些 pid。"
  exit 1
fi

echo "=== $WHAT 演示($SCEN) —— 键盘在即将弹出的新终端里 ==="
echo "⚠ 参数锁存提醒: 六份 agent 只在启动后收到**第一条** /Target_pose 时锁存 Ds/comm/K_a/Limit ——"
echo "  换工作区/换参数必须重跑准备(那一步会重启 agent), 光重起演示改不动它们。"
if [ -n "$CHK_COMM" ]; then
  echo "  本场景期望 comm = $CHK_COMM(互动半径 R = Ds + comm); 按 ↑ 使能**之前**先核对一遍:"
  echo "    bash tools/check_latched_params.sh $CHK_COMM"
fi
$DEMO_BLOCK
EOF
  chmod +x "$SD"
fi

# ---------- 收尾 ----------
if [ "$TAC" = 1 ]; then
  cat <<'EOF'

  ★ 本场景(论文动态步长)多一份数据 —— 只有这一版有:
    每台车 agent 逐时刻记录**自己算出的动态步长** → 车端 ~/logfile/carN_step.txt
      (一行 = 一个时刻: round k t |Gi|² τ_self τ_link(car1..car6);
       0 = 本车列或不活跃链路)
    收数据时会自动汇总成「动态步长与连接关系.txt」放进 实验数据记录/ 目录;
    也可随时手动: python3 tools/step_trace_report.py <数据目录>
    ⚠ carN.txt / car_poses_wide.txt / record_vsafe.txt 这些原有输出一个字节都没变。
EOF
fi
if [ "$FIXED" = 1 ] && [ "$ROUNDBAR" != 1 ]; then
  cat <<'EOF'

  ★ 本场景(固定采样周期 Δt 全局节拍)与以前最大的不同 —— 动手之前先看这三条:
    · **车动不动取决于有没有节拍源**: 车端是「收到一次 /Sync_tick 算一个周期」。演示里
      tick_host 由 launch 起(第 ② 步就会起);没有节拍 = 车一动不动(桥 0.4 s watchdog 停车)。
      判别: 车端 ~/logfile/agentN.log 里有没有「第一拍」行。
    · **第一拍就动**: 使能后第一个周期按 P 控制器的初值起步(论文 v(t_0)=v*(t_0)),
      之后每个采样周期才用"上一周期优化结果"驱动 —— 与论文实验完全一致。
    · **Δt 够不够看新数据**: 每台车 ~/logfile/carN_cycle.txt 每个周期一行, levels 列 =
      本周期实际跑完的层数, 应 = M(本场景的 M 见上面"本次场景"那行: --fixed 是 5,
      --iter10 --fixed 是 11, --iter15 --fixed 是 16)。收数据时会自动汇总;也可随时手动:
        python3 tools/cycle_report.py ~/logfile        (或收好数据后指向那个目录)
      Δt 想换: 起演示时 TICK_PERIOD=0.15 bash ~/桌面/小车修改/start_demo.sh(不用重编译)。
      两个约束: Δt 是采样周期的上界(丢一条节拍那拍 = 2Δt); 又必须 ≤ 0.25 s(桥的 0.4 s
      看门狗靠每个节拍下发的 vsafe 喂)。
    · 丢包的表现与旧架构**完全不同**: 丢一条邻居 uk ⇒ 这一拍少算几层, 下一拍自动重来
      —— 不会像旧架构那样全队永久卡死(那正是这一版改造的目的)。
EOF
fi
if [ "$ITER8" = 1 ] && [ "$SNAP" != 1 ] && [ "$ROUNDBAR" != 1 ]; then
  cat <<'EOF'

  ★★ 本场景(迭代8次 = M=9 · **没有 Δt**) —— 先说清:
    · 与 `--iter10 --tac` **唯一的区别就是 M(9 vs 11 层 mu)**:
      同一份算法、同一张目标表、同样没有节拍源。
      ⚠ 参数批**随档位不同**: 常规档 `--iter8 --tac` 的工作区仍是**第五批**
        (Ds 0.67/R 0.75/α 0.52/ṽ 0.08); `--fast` 档 2026-09-17 起换成**第六批**
        (Ds 0.72/R 0.80/α 0.435/ṽ 0.07) —— 详见下面 --fast 那一段。
      ⇒ 这两组拿来做纯"迭代层数"的 A/B, 不会混进时间架构或参数的差异。
    · 本族**没有 Δt**: 每轮把 9 层**跑满**才进下一轮, 轮周期由网络与计算决定
      (用户给的 "delta t=0.08" 在本族**没有落点**, 那不是漏改)。
    · 判据: 车端 ~/logfile/carN_step.txt 里每轮的 mu 行数应 = 9;
      离线排练实测 `--iter10 --tac` 是 100% 跑满, 本档 (M=9 更小) 只会更容易跑满。
    · ⚠ ṽ=Limit_velocity 很小(第五批 0.08 / 第六批 0.07 m/s)⇒ 每组留 60~90 s, 见上面 DWELL 提示。
EOF
fi
if [ "$SNAP" = 1 ]; then
  cat <<'EOF'

  ★★★ 本场景(--iter8 --snap)= **固定采样周期 Δt 节拍 + 统一位置快照 + 快版通讯**, 第七批参数:
    · 车端: ~/car_side_ws_fixed_snap 那套 agent(与 _fixed / _step / 原版**并存**, 互不干扰)。
      改动三块(见 car_agent.cpp / tick_host.cpp 文件头):
        ① ★★ **统一位置快照**: /Sync_tick 由 Int64 序号换成 **geometry_msgs/PoseArray** ——
           同一条消息里带 周期号 和 **六台车同一拍的位置**。位置只有一个来源(地面站 tick_host,
           它订阅 natnet 位姿)、一个时刻, 车端**不做任何补偿**(t_cal 前馈关闭、采样屏障关闭)。
           ⇒ 六车收到的**是同一串字节** ⇒ 对"谁和谁相连"的判断**必然逐位相同**
             (不再有单边链路、也不再有边界带上的两端分歧 —— 这正是 --sync 想解决的问题,
              但这里是在**地面站**一次解决, 车端不需要相位锁)。
        ② 快版通讯: uk **BEST_EFFORT** / stall_resend **30 ms** / **tick 内循环**(9 层在同一个
           节拍内连跑) / 等待邻居 uk 时 **自旋 8000 µs**。
        ③ ★ 修掉一个真缺陷: `resendUk()` 原来**只重发当前层** ⇒ 相连两车"开本拍"的时刻不同
           (各卡在 5 ms 网格相位上), 领跑者早发的 uk[0] 必被对方的周期号门丢掉且永远补不上
           ⇒ **只要两车进互动半径就互相卡死**(症状: levels 列 0/1 交替, 看着像"Δt 太短",
             改 Δt 治不了)。现在重发 **uk[0..k_self_] 全段**。
           ⚠ **整个 `--fixed` 族(含 --iter10 --fixed / --iter15 --fixed)仍是旧写法, 缺陷还在。**
    · 参数(第七批, 与快版同批): Ds 0.72 / wifi 0.08 ⇒ **R = 0.80** / K_a = K_b = **0.435** /
      **ṽ = Limit = 0.07** / **M = 9**。Δt **0.1 s**。
    · **Δt 有物理下界**: 每层至少要等一次车↔车 uk 往返(真机实测 ~7 ms/层), M=9 的预算 ≈65~70 ms
      ⇒ Δt 至少要 ~0.07 s。实测 Δt=0.01 s 时满层率只剩 23~30%、levels=0 占 11~23%、
      最小间距掉到 0.27 m < Ds(那些周期下发的是**没迭代完的 v\***)。想换 Δt 不用重编译:
        TICK_PERIOD=0.15 bash ~/桌面/小车修改/start_demo.sh        (硬上限 0.25 = 桥 watchdog 0.4)
    · 判据(收数据时自动汇总, 也可随时手动 python3 tools/cycle_report.py ~/logfile):
        ① 每台车 ~/logfile/carN_cycle.txt 的 **levels 列应 = 9**(本周期实际跑完的层数);
           周期号跳号 = 该车漏收了节拍。
        ② **连接判断一致性**(本档的核心验收): python3 tools/check_link_masks.py ~/logfile
           —— 判据是**对称性**: carA 的 mask 里连着 carB ⇔ carB 的 mask 里连着 carA;
              **不是**"六车 mask 相同"(mask 是**本车那一行**邻接关系, 六车本来就该不同)。
        ③ 全程两两最小间距应 ≥ Ds 0.72 m(离线实测 0.7002 m = 97.2%, 离散化地板)。
    · 离线验收(2026-09-19, 域 42, Δt=0.1): 100% 满层 / 零漏拍 / 零不对称 /
      四组终点误差全 0.00 m / 最小间距 0.7002 m。
EOF
fi
if [ "$ROUNDBAR" = 1 ]; then
  cat <<'EOF'

  ★★★ 本场景(--iter8 --roundbar)= **轮次屏障 + 冻结位置广播 + 快版通讯**, 第七批参数:
    · 车端: ~/car_side_ws_roundbar 那套 agent(与 _fixed_snap / _fixed / _step / 原版**并存**)。
      与 --snap 那套的**差别只有两处**, 都在 car_agent.cpp 文件头写着:
        ① 每跑满**一整轮**(M 层对偶迭代)⇒ 往 /round_done<车号> 发一条 Int64, 内容是**轮号**
           (= 它收的那条节拍的序号)。一轮只发一条; **被打断的轮次不发**(只跑了 3/9 层不算
           "完成一轮迭代")。未使能时不发。
        ② 空转期(等待下一拍)按 loop_hz(200 Hz)重发**最后下发过的那一条 vsafe** —— 只为喂
           底盘桥的 0.4 s watchdog: 本档两拍间隔 = 全队最慢那一轮的耗时(故障时还有 0.5 s 的
           屏障超时), 比 0.4 s 长的情形**是存在的**; 不喂就会"等得久一点 ⇒ 桥停车 ⇒ 下一拍再走",
           看着像卡顿。⛔ 不改任何控制量, idle_feed:=false 可逐位退回 --snap 的行为。
      位置消费**与 --snap 逐字相同**: 只读 /Sync_tick 快照的 poses[1..N], **零补偿**
      (t_cal 前馈关闭、采样屏障关闭), 六车手里是**同一串字节**。
    · 地面站: 本工作区的 tick_host(**barrier:=true 是它的默认值**), 状态机:
        ① 第一拍不等报告(否则永远开不了头);
        ② 收到 /round_doneN(轮号) ⇒ 记 max; 当 **min(六台的轮号) >= 本拍序号** ⇒ 立刻采一次
           位姿 + 发下一拍 + **冻结**(burst 份连发);
        ③ 其余每一拍(50 ms 一次, 由 resend_hz=20 驱动)只重发**同一条冻结消息** ——
           位置**绝不实时更新**;
        ④ 屏障超时 barrier_timeout_s(默认 0.5 s): 距上一拍超过它还没收齐 ⇒ **照样发下一拍**
           (算超时, 日志打 ⚠)。它是**死锁逃生阀**: 某台车死了/没使能/一直跑不完时, 全队不能
           跟着静止。⚠ 它不破坏位置一致性(超时那一拍照样是"同一时刻的一份数据"), 只是那一拍
           的六台车未必都跑完了自己那一轮。
    · 判据(收数据时自动汇总; 也可随时手动):
        ① 地面站 tick_host 日志(演示终端里)应出现
             「第 N 拍释放(六车报告 [x x x x x x], 距上一拍 RR.R ms) —— 本条起冻结, 不再更新」
           且**几乎不出现**「屏障超时」。释放间隔 ≈ 全队最慢那一轮的耗时(**不是固定 Δt**)。
        ② 车端 ~/logfile/carN_cycle.txt 的 **levels 列应 = 9**(每周期实际跑完的层数);
           周期号跳号 = 该车漏收了节拍。
        ③ **连接判断一致性**(核心验收): python3 tools/check_link_masks.py ~/logfile
           —— 判据是**对称性**(carA 连着 carB ⇔ carB 连着 carA); 六车 mask 本来就该不同。
        ④ 全程两两最小间距应 >= Ds 0.72 m(离线实测 0.7003 m = 97%, 离散化地板)。
    · **没有 Δt 可调** —— 想跑快/跑慢只能改 M(那是另一个工作区)。tick_period 只当车端
      "盲发守卫"的 Δt 元数据(默认 0.1 s)。
    · 与 --snap 做 A/B: 同参数批、同目标表、同快版通讯、**同一份位置消费代码**; 唯一变量 =
      "下一拍什么时候采"(定时器 vs 全队跑完一轮)。
EOF
fi
if [ "$ROUNDBAR" = 1 ] && [ "$ITER9" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是 **--iter8 轮次屏障档的「迭代9次」副本**(--iter9 --roundbar, **M=10**):
    · 工作区 ros2_car_ws_v2_iter9_tac_roundbar = ros2_car_ws_v2_iter8_tac_roundbar 的**逐字复制**,
      **代码唯一改动 = Maxiter 9 -> 10**(goal_host.cpp 的默认值 + launch 的 max_iter 默认值;
      见该工作区 goal_host.cpp 文件头 ★ 行)。参数/目标表/时间架构/工具/车端 **逐字未动**。
    · ⇒ 上面「--iter8 --roundbar」那段文案里凡是写 9 的地方, 本档一律读作 **10**:
        · 每车每轮 mu 行数 = **10**(carN_step.txt); rounds 的截断写成 k/10;
        · carN_cycle.txt 的 **levels 列应 = 10**(每周期实际跑完的层数) —— 这是核心判据;
        · 其余判据不变: 零漏拍(周期号不跳号) / check_link_masks.py 零不对称 /
          两两最小间距 >= Ds 0.72 m。
    · 车端**零改动、零下发**: 车端仍是 ~/car_side_ws_roundbar 那一份二进制(与 --iter8 --roundbar
      **同一份**); M 是地面站经 /Target_pose 的 poses[1].orientation.y 下发的量。
      ⚠ 但 agent **只在启动后第一条 /Target_pose 时锁存 M** ⇒ 换本档**必须重跑准备**(第 4 步会
        重启六台 agent); 只重起演示(goal_host)改不动迭代次数。
    · 与 --iter8 --roundbar 做 A/B: **唯一变量 = M**(每轮多跑一层 ⇒ 每拍间隔与"每组耗时"会略长,
      按 M=10/9 的比例估)。其余一切相同, 可直接横比。
EOF
fi
if [ "$ROUNDBAR" = 1 ] && [ "$ITER7" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是 **--iter7 --roundbar**(轮次屏障 · **每轮 8 层 = 初始化 + 7 次迭代** ·
       **参数组①** · 2026-11-11 新表):
    · 工作区 ros2_car_ws_v2_iter7_tac_roundbar = ros2_car_ws_v2_iter9_tac_roundbar 的副本,
      改了三样: ① 参数组① ② Maxiter 10 -> 8 ③ 用户 2026-11-11 的新目标表。
      ⇒ 上面「--iter8 --roundbar」那段通用文案里: 9 读作 **8**、Ds 0.72 读作 **0.76**、
        第七批读作 **参数组①**。
    · ★ 迭代次数口径(2026-11-11 用户明确): 「M=7 / 迭代7次」= **不算初始化 λ=0 及其
      算出的 μ** ⇒ k=0 是初始化层(不计入), k=1..7 才是 **7 次迭代** ⇒ **Maxiter = 8**。
      ⚠ 8 是**层数**, 不是迭代次数。
    · **参数组①**(与 goal_host.cpp / launch 默认值逐值一致):
        D_0 = 0.6(论文条件用, 代码无槽位) · D = Ds = **0.76**
        R = Ds + wifi = 0.76 + 0.04 = **0.80** · α = K_a = K_b = **0.43**
        ṽ = Limit_velocity = **0.07** · v̄ = **0.075**(只在论文条件里) · ē = **0.005** · N_c = 3
        Maxiter = **8**(每轮 8 层) · τ_λ = 0.4
    · **论文条件(2026-11-11 参数组①; n=2)** —— 已在选参数时逐条校核:
        ① 0.0688 < ṽ 0.07 < v̄ 0.075 ✓
        ② αD ≥ αD_0 + 4α√n v̄Δt + 16n ṽ v̄Δt/D_0 + 2ē  ⇒ **Δt ≤ 127 ms**
        ③ R ≥ D_0 + 4√n v̄Δt(Δt=0.1 时 0.642 ≤ 0.80)✓
        ④ ṽ ≤ v̄ − ē = 0.07 ✓(取等)
      ⚠ ②是本档唯一"跑着跑着会破"的条件: 轮次屏障的**每一拍释放间隔必须 ≤ ~127 ms**。
        判据 = tick_host 日志里「第 N 拍释放 … 距上一拍 RR.R ms」那一列, 且**几乎不出现**
        「屏障超时」(0.5 s 的那一拍必然超标)。M=8 比 M=9/10 更快, 通常比上一批更宽裕。
    · 目标表 = 用户 2026-11-11 新表(两张起点/终点表; 每两行 = 一套构型):
      上 = 表1 起点 / 下 = 表1 终点 / 左 = 表2 起点 / 右 = 表2 终点。
      四组内两两最小间距 = 上 1.253 / 下 1.432 / 左 0.922 / 右 0.825 m,
      都 > 初始条件 D_0 + 2√n v̄Δt = 0.6212 m(Δt=0.1)✓
    · 车端**零改动、零下发**: 仍是 ~/car_side_ws_roundbar 那一份二进制(M 与全部参数都由
      地面站经 /Target_pose 下发; K_b 由 ~/kb_override.txt 钉 **0.43**)。
      ⚠ agent 只在启动后第一条 /Target_pose 时锁存参数/M ⇒ **换本档必须重跑准备**。
    · 判据: carN_cycle.txt 的 **levels 列应 = 8**; 零漏拍; check_link_masks.py 零不对称;
      全程两两最小间距 ≥ Ds 0.76 m; 每车每轮 mu 行数 = 8(k=0..7)。
    · ⚠ 本档**没有做离线排练**, 上面数值是解析校核; 第一次真机跑建议先只跑一组、
      确认 levels=8 且 tick_host 无屏障超时再连跑四组。
EOF
fi
if [ "$ROUNDBAR" = 1 ] && [ "$NC4" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是 **--iter8 --roundbar --nc4**(轮次屏障 · **M=8 次更新** ·
      正式实验参数):
    · 工作区 ros2_car_ws_v2_iter8_tac_roundbar_nc4 使用正式参数和目标表。
    · **正式参数**(与 goal_host.cpp / launch 默认值逐值一致):
        D_0 = 0.6(论文条件用, 代码无槽位) · D = Ds = **0.76**
        R = Ds + wifi = 0.76 + 0.04 = **0.80** · α = K_a = K_b = **0.285**
        ṽ = Limit_velocity = **0.07** · v̄ = 0.073(只在论文条件里) · ē = 0.003 · 论文 N_c = 3（历史 nc4 仅为兼容名）
        **Maxiter = 8** · τ_λ = 0.4
    · 每轮写 8 行日志，`k_self = 0,...,7`。
    · **论文条件(2026-11-11 参数组②; n=2)**:
        ① 0.0684 < ṽ 0.07 < v̄ 0.073 ✓
        ② αD ≥ αD_0 + 4α√n v̄Δt + 16n ṽ v̄Δt/D_0 + 2ē ⇒ **Δt ≤ 101.5 ms**
        ③ R ≥ D_0 + 4√n v̄Δt(Δt=0.1 时 0.604 ≤ 0.80)✓
        ④ ṽ ≤ v̄ − ē = 0.07 ✓(取等)
      ⚠ ②是本档唯一"跑着跑着会破"的条件: 轮次屏障的**每一拍释放间隔必须 ≤ ~101 ms**
        (比程序一/参数组①的 127.2 ms 更紧, 余量窄)。判据 = tick_host 日志里
        「第 N 拍释放 … 距上一拍 RR.R ms」那一列, 且**几乎不出现**「屏障超时」。
    · 目标表 = **用户 2026-11-11 新表(与程序一逐字相同)**; 四组内两两最小间距
      上 1.253 / 下 1.432 / 左 0.922 / 右 0.825 m, 都 > 初始条件 D_0 + 2√n v̄Δt = 0.6206 m ✓
    · 车端**零改动、零下发**: 仍是 ~/car_side_ws_roundbar 那一份二进制(M 与全部参数都由
      地面站经 /Target_pose 下发; K_b 由 ~/kb_override.txt 钉 **0.285**)。
      ⚠ agent 只在启动后第一条 /Target_pose 时锁存参数/M ⇒ **换本档必须重跑准备**。
    · 判据: carN_cycle.txt 的 **levels 列应 = 8**; 零漏拍; check_link_masks.py 零不对称;
      全程两两最小间距 ≥ Ds 0.76 m。
    · ⚠ 本档**没有做离线排练**; 第一次真机跑建议先只跑一组、确认 levels=8 且 tick_host
      释放间隔 ≤ ~101 ms 再连跑四组。
EOF
fi
if [ "$RBF" = 1 ]; then
  cat <<'EOF'

  ⚡⚡ 本次是**轮次屏障·快版**(--iter8 --roundbar --rbfast): 与 --roundbar **单变量 A/B**。
    · 车端: ~/car_side_ws_roundbar_fast(与 _roundbar **并存**, 由 switch_car_program.sh
      roundbar|roundbar_fast 一键切)。地面站: ros2_car_ws_v2_iter8_tac_roundbar_fast。
    · **唯一差别 = "什么时候看消息"**(car_agent.cpp 文件头③, 改动 9'/12/13):
        ⑨' 空闲期(一轮跑完 → 下一拍快照之间)改**节拍闸门**: /Sync_tick 的订阅挂到独立节点
           carN_tick_gate 上, 交给专属 SingleThreadedExecutor; 主循环空闲时 spin_once **阻塞
           在 DDS wait set 上** —— 快照一到立刻醒来(~0.1 ms), 这期间**一次 spin_some 都不烧**
           (旧结构是"空烧 spin_wait_us 8000 µs + 再吃主循环的 5 ms 网格")。上限 wait_ext_ms。
           ⛔ 线程模型不变: spin_once 在主线程跑、tickCb 仍在主线程 ⇒ 单一状态机、不加锁。
        ⑫ 停滞重发改**单调时钟**计时(旧版按 tick 计数, 隐含"一次 tick = 1/loop_hz";
           改动 9' 让空闲期的一次"拍"可以长达 20 ms ⇒ 计数式会把 30 ms 重发推到 170 ms)。
        ⑬ /Samples_CarN 改 **BEST_EFFORT**(快照架构下没有消费者; 原本 6 车 × 250 Hz × RELIABLE)。
    · 轮内(等邻居 uk)**与 roundbar 逐位相同**: 真机实测轮内 9 层全算完只要 2.0~2.4 ms,
      瓶颈全在"等下一拍"; 轮内再上轮询式事件等待只会白烧 CPU(离线 4 核实测更慢)。
    · ⛔ **一个字都没动**: 每层 uk 交换与屏障判据(相位锁定)、算法、步长、全部参数、目标表。
      一个控制量都没改 —— 改动只决定"什么时候去看消息", 不看的内容/算的结果逐位不变。
    · 判据与 --roundbar **完全一样**(levels=9 / 零漏拍 / check_link_masks 零不对称 /
      最小间距 >= Ds 0.72), 多了两个可看的量:
        ① 车端 carN_cycle.txt 的末两列 `t_snap`(快照抵达本车) / `t_report`(本车报轮号):
           拍周期 = t_start − 上一拍 t_report; 轮内 = t_report − t_snap。
           **A/B 就看这两段**: 轮内应基本不变(算法没动), 省下来的一定在"空闲"那一段。
        ② wait_ext_ms=0 可逐位退回 roundbar 的行为(不用换二进制) —— 单变量对照的开关。
    · ⚠ 两族的 /Samples_CarN QoS 不同 ⇒ **六车必须同族**; 起错族不会报错, 只会静默丢采样
      (本架构无消费者, 但仍要一致) ⇒ exp.sh 第 4b 步会核。
EOF
fi
if [ "$R13" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是**互动半径 R=1.30** 档(--fast --r13):
    · 工作区 ros2_car_ws_v2_iter8_tac_fast_r13 = ros2_car_ws_v2_iter8_tac_fast 的**逐字副本**,
      **唯一改动 = wifi_distance 0.08 → 0.58** ⇒ 互动半径 **R = Ds + wifi = 0.72 + 0.58 = 1.30**
      (来源档 R = 0.80)。Ds(论文 D)0.72 / α 0.435 / ṽ 0.07 / M=9 / 目标表 / 记录器 —— 全部不动。
    · ⚠ **车端零改动、零下发**: R 是地面站经 /Target_pose 的 poses[0].orientation.z/.w 下发的量
      (车端判据 car_agent.cpp:560-561: `Ab = dist − Ds; Ab > communication ⇒ 判"过远,本轮不参与"`),
      车端仍然跑 ~/car_side_ws_fast ⇒ 与 `--fast` 是**同一份二进制**。
    · ⇒ 与 --fast 做 A/B 时 **唯一变量就是这个互动半径**。
      ⚠ 下面「--fast」那段文案里的「R 0.80」是**来源档**的参数批描述, 本次实际是 1.30。
    · 预期(只作参考, 不下结论): R 变大 ⇒ 更多车对进入耦合 ⇒ 活跃链路数上升、
      等采样/等 uk 的邻居变多 ⇒ 轮周期可能变长; 车更早开始互相让行, 轨迹更"抱团"。
    · ⚠ 分析口径: **分档/连边统计的中心用 R=1.30**(不是 Ds=0.72, 也不是来源档的 0.80)。
    · 判据与 --fast 完全一样: carN_step.txt 每轮 mu 行数 = 9; 轮周期取 carN.txt 第 14 列 dt。
EOF
fi
if [ "$FAST" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是**快版车端**(--fast):
    · 车端二进制 ~/car_side_ws_fast 相对常规版做了五项时延改造(见下) —— 这是本档的**原本目的**。
      ⚠ **2026-09-17 起两档的参数批不再相同**: 本档工作区 ros2_car_ws_v2_iter8_tac_fast 已换成
        **第六批**(Ds 0.72 / R 0.80 / α 0.435 / ṽ 0.07), 而常规档 `--iter8 --tac` 的工作区
        ros2_car_ws_v2_iter8_tac 仍是**第五批**(Ds 0.67 / R 0.75 / α 0.52 / ṽ 0.08)。
        ⇒ **两档现在不能直接横比**: 差值里混了"二进制"和"参数批"两个因素。
        要比时延, 就用同一批参数各跑一档; 要跨批比, 记住差的不只是二进制。
      (目标表、记录器、M=9、无节拍 —— 这四样两档仍然相同。)
    · 车端 ~/car_side_ws_fast 的 car_agent 做了五项时延改造:
      ① k=0 与**每一层**算完 u 立刻就发 uk(原版要挂到下一拍 tick 顶部 ⇒ 每层白等 5 ms 网格);
      ② uk 的 QoS RELIABLE → **BEST_EFFORT**(原版 RELIABLE writer 历史满时 write() 阻塞,
         Fast DDS 默认 max_blocking_time 100 ms, 正好卡在关键路径上);
      ③ 停滞重发 stall_resend 100 → **30 ms**;  ④ 轮次中止 round_abort 500 → **200 ms**;
      ⑤ **一轮的 9 层在同一个 tick 内连续跑完**(tick() 内循环), 不再每层各等一个 5 ms 网格
         —— 这是 M=9 时代延的真正大头; ⑤b 撞到"等邻居 uk"屏障时先 **自旋最多 8000 µs**
         (spin_some + 探针), 消掉接收侧那半个网格。
    · 离线同机同期 A/B(六车 M=9, 同样 38 s): 轮周期 **P50 80 → 60 ms**、P99 89 → 65 ms,
      每层 8.9 → 6.7 ms; 两版都是 0 次轮次中止、每轮严格 k=0..8、六车轮数完全相同。
    · ★真机六车同协议 A/B(按**活跃邻居数**分层, 每档 3 腿), 轮周期 P50/P90:
        1 邻居: 老快版 105/135 ms  →  **64~67 / 86~95 ms**
        2 邻居: 老快版 110/135 ms  →  **69~71 / 90~92 ms**
      「≤100 ms」占比 84% → **96%** ⇒ 达成用户要求的「迭代 8 次 ≤ 0.1 s」(最多 2 邻居)。
      `spin_wait_us` 取 **8000**(3000 时 P90 = 110~114 ms 会超线)。
    · ⚠ **六台必须同时跑快版**: BEST_EFFORT 的发布端与 RELIABLE 的订阅端不匹配 ⇒ 与
      step/orig 混跑时 uk 静默不通(采样屏障永不满足 ⇒ 车不动, 且日志里一条 WARN 都没有)。
      第 4 步已经六台一起切(switch_car_program.sh fast), 末尾还会复核指纹。
    · 想回到常规版做对照: bash tools/switch_car_program.sh step   (原版那套一个字节没动)
    · 判据与常规版完全一样: 车端 ~/logfile/carN_step.txt 每轮 mu 行数 = 9;
      轮周期取 ~/logfile/carN.txt 第 14 列 dt(六车版)。
EOF
fi
if [ "$STABLE" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是**稳定版车端**(--stable):
    · 工作区 ros2_car_ws_v2_iter8_tac_stable = 快版的**逐字副本**;
      车端二进制 ~/car_side_ws_stable = 快版二进制 + 两项**稳定性**改造。其余一切相同:
      同样是第六批参数(Ds 0.72 / R 0.80 / α 0.435 / ṽ 0.07)、M=9、无节拍、同一张目标表、
      同样五项时延改造(算完即发 / BEST_EFFORT / stall 30 / abort 200 / tick 内循环 + 自旋)。
      ⇒ 与 `--fast` 的差别**只有 S1/S2 两项**, 是干净的 A/B。

    · **为什么加这两项**(根因, 出自真机数据分析):
      实测有两类异常 —— ① 偶发 e 突然增大(最坏 0.0557, 超 e_bar=0.003 的轮次占 0.43%~0.87%);
      ② 偶发轮周期 >0.1 s。②是轮边界会合(每车都要等齐全部 5 家邻居的采样, 与是否耦合无关);
      ①是**单边链路**: 两台车真实间距正好压在互动半径 R 的边界上(实测 0.790~0.808 vs R=0.80,
      只有毫米级余量), 一台判"近"、另一台判"远" ⇒ 判近的那台单方面施加约束, 对偶乘子被顶到
      1.69 倍 λ*, 修正量 0.0944 m/s **超过限速 0.07** ⇒ 那一步的实际控制量被截断, 车走歪。
      仿真里从来没出现过, 因为仿真里没有任何噪声能让距离停在 R 上抖。

    · **S1 邻域判定加跨轮滞回**(near_hyst, 默认 0.05 m):
      进入门限**保持论文原值 R 不变**(dist ≤ R 才算耦合), 退出门限放宽到 R + 0.05。
      一旦耦合上, 必须退到 0.85 m 之外才解除。⇒ 距离在 R 上抖动时不再反复横跳,
      且方向是**保守的**(只会多算约束、不会少算) —— 穿越点被推到 R+0.05, 那里 λ* 更小。
      near_hyst:=0 ⇒ 退出门限 = 进入门限 ⇒ 逐位退回原判定(可做单变量 A/B)。

    · **S2 采样屏障只等会耦合的邻居**(wait_near_only, 默认 true):
      原版轮边界是「等**所有** 5 家邻居的采样」, 与耦合无关 —— 实测每轮平均只有 0.00~0.88 条
      活跃链路、19%~100% 的轮次是零邻居, 却照样要为 5 家等。改成: 只等 link_on 为真的邻居;
      非耦合邻居的采样只在**超过 250 ms 没更新**时才等它(250 ms × 0.07 m/s ≈ 18 mm,
      远小于 50 mm 滞回带宽, 不影响 S1 的判定)。
      ⚠ 语义上**没有**放宽耦合子图内部的同步 —— 会互相施加约束的那些车, 采样屏障一字未变。
      wait_near_only:=false ⇒ 退回原版屏障。

    · **新增的三列诊断**(carN.txt 轮末行 k=8, 第 23/24/25 列):
      n_coupled(本轮耦合邻居数) / wait_sample_ms / wait_uk_ms(本轮分别耗在"等采样"
      和"等 uk"上的毫秒数)。判据: wait_sample_ms 应显著小于快版同场景值; n_coupled 与
      carN_step.txt 里该轮 τ_link>0 的个数应当一致。

    · **回退**: 两个开关都有单变量入口 ——
        真机: distributed_car.launch.py 传 near_hyst:=0.0 / wait_near_only:=false
        离线: bash tools/sim_ab.sh <标签> near_hyst:=0.0 wait_near_only:=false
      两个都给 0/false ⇒ 逐位等于快版原行为。
    · 想切回快版: bash tools/switch_car_program.sh fast   (快版那套一个字节没动)

    · ⚠ **六台必须同时跑同一种**(uk 是 BEST_EFFORT): 不允许 _fast / _stable 混跑。
      第 4 步已经六台一起切(switch_car_program.sh stable), 末尾还会复核指纹。
    · 自动演示(免手按键盘)见 tools/auto_{shang,xia,zuo,you}.sh ——
        bash tools/auto_you.sh --then zuo     # 右 → 左
        bash tools/auto_shang.sh --then xia   # 上 → 下
      它们会自己发 ENTER 上电、逐车核对使能、按固定时刻发方向键、末了打印起终点与终点误差。
EOF
fi
if [ "$HANDSHAKE" = 1 ]; then
  cat <<'EOF'

  ★★★ 本次是**握手版车端**(--handshake):
    · 工作区 ros2_car_ws_v2_iter8_tac_handshake = 稳定版的**逐字副本**;
      车端二进制 ~/car_side_ws_handshake = 稳定版二进制 + 三项**握手**改造。其余一切相同:
      同样是第六批参数(Ds 0.72 / R 0.80 / α 0.435 / ṽ 0.07)、M=9、无节拍、同一张目标表、
      同样五项时延改造、同样 S1(滞回 0.05 m)/ S2。
      ⇒ 与 `--stable` 的差别**只有 H1/H2/H3 三项**, 是干净的 A/B。

    · **要治的东西**(用户口径): 他自己的数据处理程序拿每台车每个采样时刻的**实际位置**、
      用同一个分布式算法跑仿真、迭代同样次数 —— 仿真误差**全程 < 0.003**, 真机做不到,
      少数时刻冒出一两个点(甚至连续几个点)超过 0.003。那套仿真里两台车用的是同一份位置、
      同一个判据, 所以仿真**不可能**出现"只有一侧建约束"; 真机能, 差别就在这里。

    · **根因: 单边链路**(真机数据 0917_1141_a8xiashang, 4806 个对齐轮 / 28836 个车-轮):
      单边链路只占 0.0055%, 但全数据集 |u−u_aim| 的最大值 **0.07452(> 限速 0.07)** 就出现在
      其中唯一那一个: car3↔car4, 真实间距 **0.7930 m**, 而门限 R = Ds+wifi = 0.80 m ——
      正好在刀刃上。该轮两侧 λ = 0.1490 / 0.0000 ⇒ 判"耦合"的那侧**独自**承担了整个相对
      速度差(λ 被顶到 1.69×λ*, 修正量 0.0944 > 限速), u 被推出速度盒。
      反推出的间距误差 ≈ 1.7 cm, 而 **0.07 m/s × 250 ms = 1.75 cm** = S2 允许的采样陈旧上限
      ⇒ 判"不耦合"的那台车用的是**一份最多 250 ms 旧的邻居位置**。
      这个状态**自我维持**: 判"不耦合"的那侧就不走等待分支 ⇒ 永远拿旧采样 ⇒ 永远判不耦合。
      ⇒ 这就是 S1 滞回"改了跟没改一样"的原因: 滞回只改变链路 ON 的**时长**, 不改变两侧判据的
        **数据源**, 单边照样发生。

    · **H1 采样屏障按距离判**(handshake_band, 默认 0.10 m):
      屏障的豁免条件从"按**链路状态**判(link_on_[j])"换成"按**距离**判":
      间距 ≤ R + 0.10 m 的近邻, 只要它还没老过 max_sample_age_ms(250 ms), 本轮就**一定等到
      它的本轮采样**。⇒ 两侧算间距用的是**同一对采样**, 判据必然一致, 单边链路结构性消失,
      而且判据**没有跨轮状态**(不存在"卡在单边出不来")。静默邻居仍放行。
    · **H2 本轮采样唯一快照**: 发给邻居的采样与 k=0 建约束用的自身位置**是同一份值**
      (在 -1 阶段第一拍取一次快照 round_pose_, 本轮所有发布都发它)。
      从前邻居收到的那份可能比我自己判连接用的那份差一帧 OptiTrack + 一次不同的 t_cal 外推。
      ⚠ 只锁**约束几何**那一份; 控制用的位姿(含 t_cal 前馈)仍逐帧更新 ⇒ u_aim 的新鲜度没动。
    · **H3 采样序号**(借采样消息空闲的 position.z 槽): 只决定**要不要覆盖手上那份位置**。
      ⚠⚠ **不能用它决定"放不放行屏障"** —— k=0 等待期就是靠 200 Hz 重发采样打开邻居屏障的,
        把同序号的包整包丢掉会造成死锁(第一版就是这么写的, 离线排练 124 s 里 273 次轮次中止、
        出现 35 s 死等; 对照腿 1 次中止、零断档)。改代码前先读 sampleCb() 那段注释。

    · **新增诊断列**: carN.txt 轮末行追加**第 26 列 n_waited** = 本轮采样屏障实际等了几个邻居
      (0..N−1)。前 25 列的列号与语义一个都没动。
      ⇒ 分析脚本: /usr/bin/python3 tools/handshake_report.py <数据目录> …
        一次给出四个验收读数: ① 单边链路时刻数; ② |u−u_aim| 越限次数(> 0.07);
        ③ 轮周期 dt 与等采样耗时(握手的代价); ④ 全程最小间距。

    · **回退**: H1 有单变量开关(handshake_band:=0 ⇒ 退回"只按 R 判");
      **H2/H3 没有开关**(它们是"两侧看到同一份数据"的前提)。改 band 只需改车端脚本那一行:
        六车: sed -i 's/handshake_band:=0.10/handshake_band:=0.0/' ~/run_agent?_handshake.sh
        改完**必须重启 agent**(参数只在启动时锁存)。
      想切回稳定版: bash tools/switch_car_program.sh stable   (稳定版那套一个字节没动)

    · ⚠ **六台必须同时跑同一种**(uk 是 BEST_EFFORT): 不允许 _fast/_stable/_handshake 混跑。
      第 4 步已经六台一起切(switch_car_program.sh handshake), 末尾还会复核指纹。
    · 建议的 A/B 跑法: 同一路线、同一目标组序, `--stable` 与 `--handshake` 各一场, 用
      tools/handshake_report.py 并排比。**离线排练复现不出 Wi-Fi 造成的采样陈旧**
      (同机 5 ms 网络), 所以离线只当冒烟测试, 判据以真机为准。
EOF
fi
if [ "$ITER10" = 1 ]; then
  cat <<'EOF'

  ★★ 本场景(迭代10次 = M=11 · 第五批参数)与另外两个第五批场景的关系 —— 先说清:
    · 与 `--iter10 --tac`(固定迭代次数版)**唯一的区别是时间架构**: 那一版没有节拍源,
      每轮把 11 层**跑满**才进下一轮(轮周期由网络与计算决定); 这一版地面站每 Δt=0.08 s
      发一次 /Sync_tick, 每拍最多跑 11 层, 到节拍强制交卷。⇒ 两版的**每次迭代是同一次迭代**
      (同一份算法、同一批参数), 差别只在"什么时候下发"。拿这两组对比就是纯时间架构的 A/B。
    · 与 `--iter15 --fixed` 只差 M(11 vs 16 层), 参数/Δt/目标表完全相同
      ⇒ 这两组可以直接横比"同样的 Δt 下, 层数够不够"。
    · ✓ **Δt=0.08 对 M=11 是够用的**: 离线实测每层约 5.7 ms ⇒ 11 层约 63 ms < 80 ms,
      所以离线排练里 levels 应该**跑满 11**(判据仍是 carN_cycle.txt 的 levels 列;
      收数据时自动汇总, 也可 python3 tools/cycle_report.py <目录>)。
      ⚠ 真机每层 ~20~23 ms(每层多一趟车↔车 WiFi 往返)⇒ 11 层要 ~250 ms > 80 ms,
      真机单拍只够 3~4 层 —— **设计内**行为: 车端是状态机, 到节拍强制收尾, 不会停摆/卡死。
      想看得高就加大 Δt: TICK_PERIOD=0.25 bash ~/桌面/小车修改/start_demo.sh(0.25 是硬上限,
      桥的 0.4 s 看门狗靠每个节拍下发的 vsafe 喂)。
    · ⚠ 本批 ṽ=Limit_velocity=0.08 m/s 很慢(走 2 m 要 25 s)⇒ 每组留够时间, 见 ③ 的提示。
EOF
fi
if [ "$ITER15" = 1 ]; then
  cat <<'EOF'

  ★★ 本场景(迭代15次 = M=16 · 第五批参数 · Δt=0.08 s)与 `--fixed` 的三处差别 —— 先说清:
    · **M 5 -> 16**: 每周期最多 16 层 mu(判据仍是 carN_cycle.txt 的 levels 列)。
    · **参数换第五批**: Ds 0.67(论文 D)、wifi 0.08(⇒ 互动半径 = Ds+wifi = 0.75 = 论文 R)、
      K_a = K_b = 0.52(论文 alpha)、Limit_velocity 0.08(论文 ṽ; v̄/ṽ 代码里合并成这一个)。
      K_b 已经由第 4a 步写到六车 ~/kb_override.txt(换批只改这一个文件, 不用重编译/重下发)。
    · **Δt 0.1 -> 0.08 s**: 采样周期 100 ms → 80 ms。周期更短 = 每拍**能跑的层数更少**(见下一条),
      但一拍内的位移也更小(0.08 m/s × 0.08 s = 6.4 mm ⇒ 轨迹更细腻、超调更小)。
      ⚠ 换它**不用重编译**; 本场景已把 0.08 写成默认, 想改就 TICK_PERIOD=0.25 bash start_demo.sh。
    · ⚠ **跑不满 16 层是设计内的**: 离线实测每层约 5.5 ms ⇒ 16 层需约 88 ms > 80 ms,
      所以 levels 会稳定停在某个 < 16 的数上, 那个数就是"Δt=0.08 里真正能跑完多少层"。
      车端是状态机, 到节拍强制收尾, **不会**因为跑不满而卡死/停车/报错。
    · **想看得高就加大 Δt**: TICK_PERIOD=0.25 bash ~/桌面/小车修改/start_demo.sh
      (0.25 是硬上限: 桥的 0.4 s 看门狗靠每个节拍下发的 vsafe 喂, Δt 再大真机会停)。
      真机每层比离线慢得多(旧架构实测单轮 ~115 ms / M=5 ⇒ 约 20~23 ms/层),
      所以 Δt=0.08 的真机 levels 预计只有个位数 —— 离线数字是**乐观值**, 以真机为准。
EOF
fi
cat <<EOF

════════════════════════════════════════════════════════════
  准备完成($SCEN)。接下来:
════════════════════════════════════════════════════════════
  ★ 本次准备做了三件以前没有的事(第 6~8 步), 目的就是把「某台车一开始不动、
    等一两分钟才连上」焊死:
      · 六台串口桥复位过**两次**, 现在闸门一定是「开」(实验里使能键漏送到桥也没关系);
      · 位姿是**阻塞式**查过的 —— 有一台没位姿流就会停在第 7 步, 不会等你摆好车才发现
        (少一台 ⇒ 采样屏障 ⇒ 全队一辆都不动);
      · 每台车**真的挪了 10 cm 并被实测确认**过 ⇒ "它到底会不会执行命令"这件事,
        在实验开始前就已经有答案了, 不用再靠"看谁不动"去试。
    自检把每台车朝场地中心挪了 5~10 cm(停在原地附近):第一次按 ↑ 时它们会自己走回「上」组。

  ② 在本终端起演示(前台跑, 日志就在眼前):
       bash ~/桌面/小车修改/start_demo.sh

  ③ 在它弹出的「键盘」终端里操作:
       ENTER 或 ↑   使能(未使能前车一律不动)—— 两个键现在等价(桥的闸门已被 ① 复位打开)
       ↑ ↓ ← →      切换目标组(上/下/左/右)
       BACKSPACE    停(急停; 换组/收工前先按一下最稳)
     ${DWELL_HINT}

     ★ 记录边界(2026-09-15 起): **每次「使能」= 一次新实验, 各车 carN.txt 会被清空重记**
       —— 第一次按 ↑/ENTER 的那一刻清零, 之后这份文件只装这一次实验的数据, 不会混进上一批。
       中途换目标组(↑↓←→)不会清; 没使能时车一行都不写; 按 BACKSPACE 停后文件不再增长。
       ⚠ 反过来: 按过 BACKSPACE 再按 ↑/ENTER 会被当成新的一次实验(又清一次)。想接着上一段记,
         就别按 BACKSPACE, 直接按方向键换组。
     ⚠ 使能后若一辆车都不动: 再按一次 ↑/ENTER。原因和以前不同了 —— 桥的闸门已被 ① 复位,
       现在只剩 agent 这一层: 单个按键偶尔送不到某一台**车端 agent**(agent 日志里没有
       「使能」那一行), 少一台 ⇒ 全队的采样屏障卡住 ⇒ 一辆都不动(不会报错)。
       (要确认是哪台: 各车 ~/logfile/agentN.log 里有没有「使能: 迭代日志已清空」。)

  ④ 实验做完: 先在键盘终端按 BACKSPACE, 再到 ② 的终端按 Ctrl+C, 然后收数据:
       bash ~/桌面/小车修改/exp.sh $NC$ITOPT --collect 下组
     (标签写这次做了什么, 会变成目录名 ~/桌面/实验数据记录/MMDD_HHMM_下组/)
EOF
