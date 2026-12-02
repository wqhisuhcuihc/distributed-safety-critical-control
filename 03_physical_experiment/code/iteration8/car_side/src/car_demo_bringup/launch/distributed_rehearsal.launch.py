"""distributed_rehearsal.launch.py — 六车分布式演示的单机闭环自测(假位姿, 不碰真车/真串口)

⚠ 本文件属于 ros2_car_ws_v2_iter8_tac_roundbar_nc4 —— **固定周期节拍 + 统一位置快照 +
  快版通讯机制**的离线自测(2026-11-11 参数组②; 真机演示走轮次屏障, 见
  distributed_demo.launch.py)。要点 ——
   (1) **统一位置快照**: /Sync_tick 是 PoseArray, 周期号 + 六台车**同一拍**的位置
       打包在同一条消息里, 六台车收到的是同一串字节 ⇒ 对"谁和谁相连"的判断必然逐位相同;
       车端位置不再做任何补偿(t_cal 前馈关闭), 采样屏障默认关(snapshot/wait_samples)。
   (2) 快版通讯机制: uk BEST_EFFORT / stall_resend_ms 30 / tick 内循环 / 等待期自旋。
   (3) **参数组②(第九批值)**: Ds 0.76 / wifi 0.04(R = 0.80) / K_a = K_b 0.285 / Limit 0.07 /
       **Maxiter 9 层**(k=0 初始化 + k=1..8 共 **8 次迭代** —— 口语「M=8/迭代8次」)。
   (4) Δt = 0.1 s。**算法一个字没改**。

    ros2 launch car_demo_bringup distributed_rehearsal.launch.py
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py car_ids:='[1, 2, 3]'
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false
    # ★ Δt 扫描(本副本的核心待测变量: Δt 到底够不够跑完 M 层):
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false tick_period:=0.08
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false tick_period:=0.15
    # 步长 A/B(唯一变量是 step_mode):
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false step_mode:=paper
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false step_mode:=const
    # M 扫描(必须同时钉住 K_b, 否则 agent 的 K_b 会跟着 Maxiter 槽联动):
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false \
        step_mode:=paper max_iter:=9 k_b_override:=0.285
    # 丢包注入(本副本的失效模式与旧架构**完全不同**, 见下):
    ros2 launch car_demo_bringup distributed_rehearsal.launch.py keyboard:=false drop_uk_prob:=0.06

⚠ 本 launch 自带 DDS 域隔离(默认域 42, 见 domain_id 参数): 所有节点(含键盘终端)都被强制
   放进独立域, 与真车系统(默认域 0)彻底隔离 —— 仿真的 /Car/key(↑=使能)、/Target_pose、
   Samples_Car*、/uk_message*、/Sync_tick、/carN_vsafe 绝不会喂给真车 agent, 也就绝不会把
   真车开动。**不要把 domain_id 改成 0**: 那会让仿真节点与真车节点抢同一批话题名
   (2026-09-13 出过一次: 仿真未隔离, /Car/key 的 ↑ 被真车 agent 当成使能, 六台真车一起
   驶向"上"组目标点)。想手动发键, 也必须先 export ROS_DOMAIN_ID=42(见下)。

节点: tick_host(**全局节拍源**, 每 tick_period 秒发 /Sync_tick) +
      fake_mocap(按 /carN_vsafe 积分, 发 /Car{N}/pose_stamped) + goal_host(4 组 × N 车目标) +
      N× car_agent + 2× 记录器 + keyboard(独立终端, keyboard:=false 可关掉)。
      **不启动 chassis_bridge / socat** —— fake_mocap 直接订阅 /carN_vsafe 积分, 不需要串口,
      所以也绝不会碰到 /dev/ttyUSB0。

与真机的两点差异(刻意如此):
  - 位姿话题用 fake_mocap 默认的 /Car{N}/pose_stamped, 而不是真机的 /syx_car_N/pose_stamped ——
    这样即使 Motive/natnet 意外在跑, 也不会两个发布者抢同一话题。
  - 六车全部 correctpi3=+1 / yaw_sign=+1 / heading_offset_deg=0, 与 fake_mocap 的
    mirrors=[+1,...,+1] 配成明确的一套约定。**切勿**把真机标定值(镜像车 −1/−1、非零
    heading_offset_deg)灌进仿真 —— 那会让车在仿真里斜着开甚至打圈。
  ⚠ fake_mocap **没有**看门狗(它把最近一条 vsafe 一直积分下去), 而真机底盘桥有 0.4 s
    看门狗 —— 所以"节拍断了会怎样"在仿真里看到的是"车保持最后一拍的速度继续走", 真机上是
    "0.4 s 后停住"(停, 而不是盲跑)。Δt ≥ 0.25 s 的坑**只有真机会暴露**, 仿真看不出来。

自测流程(键盘终端里按键, 或另开终端连发):
    export ROS_DOMAIN_ID=42          # ← 必须, 否则够不到本 launch 的节点
    ros2 topic pub --rate 10 --times 20 -w 7 /Car/key std_msgs/msg/Char "{data: 65}"
    ⚠ 不要用 `--once`: 它只等 1 个订阅者就发一次然后退出, 常常只喂到 goal_host ——
      六个 agent 那时还没完成发现匹配, 没收到 ↑。现象是"goal_host 日志显示切了组,
      但车一动不动"。按键要**循环发**(实测要 7~8 次六台才全收到)。
    65=↑ 使能并选"上"组; 66=↓; 68=←; 67=→; 127=BACKSPACE 急停。
    连发 2 s 后约 20~25 s 六车各自收敛; 再连发下一个键切组。
数据: ~/logfile/sim_car_poses.txt(位姿)与 sim_vsafe.txt(指令), 文件名带 sim_ 前缀以免
      覆盖真机演示的 car_poses_wide.txt / record_vsafe.txt。
      本副本每台车还多写两份(见 car_agent.cpp 文件头):
        ~/logfile/sim_carN_step.txt   逐层步长轨迹
        ~/logfile/sim_carN_cycle.txt  ★ 每个采样周期一行: `cycle t_start t_end dur_ms
                                      levels active u0 u1 mask` —— **levels 就是本周期真正跑完
                                      的层数**, 用它判断 Δt 够不够(见 tools/cycle_report.py);
                                      **mask 是连接关系位掩码**(bit(j-1)=1 表示与 car j 相连),
                                      同一 cycle 号下六台车的 mask 必须一致 —— 见
                                      tools/check_link_masks.py。
验收: 末位置最差一辆 ≤ 0.011 m; **全 程 两 两 最 小 间 距 ≥ Ds(0.76 m)**;
      本副本新增的两条判据:
        · **mask 一致性**: 同一 cycle 号下六台车的 mask 逐位相同, 且互为对称
          (car1 认为连着 car3 ⇔ car3 认为连着 car1)⇒ tools/check_link_masks.py
        · **levels 列 = max_iter**(说明每个 Δt 内都迭代满了; Δt 小到跑不满就是"下发的是
          没迭代完的速度", 那正是本副本要量的东西 —— 见文件头 Δt 扫描)。
      BACKSPACE 后 vsafe 全零; 注意 fake_mocap 的 reset_on_backspace 默认 true, 会把六车
      瞬移回初始圆(既有设计, 方便重跑), 不是"车还在漂"。
      本副本的失效模式(与旧架构完全不同, 见 car_agent.cpp 文件头):
        · 丢一条 uk ⇒ 本周期少算几层(邻居也受牵连), 下一拍自动重来 —— **不会**永久卡死;
        · 某个节拍整条丢掉 ⇒ 那台车那一拍变成 2Δt(其邻居这一拍也等不到它, 同样少算);
        · 连续 aim_stall_s(默认 0.5 s, 车端按 Δt 折算成周期个数)零进展 ⇒ 盲发守卫接管, 改发零停车。
"""
import ast
import math
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node

# 仿真专用 DDS 域。见文件头 ⚠: 这是防止仿真开动真车的唯一屏障, 不要改成 0。
_SIM_DOMAIN = '42'

# 六车初始摆放: 半径 2.0 m 的圆上均匀分布(相邻 2.0 m > Ds), 航向 0(对齐世界 +x)。
# 格式 [x, y, yaw, x, y, yaw, ...], 每车 3 个数(见 fake_mocap.cpp:109-112)。
_INIT_POSES = []
for _k in range(6):
    _a = _k * math.radians(60.0)
    _INIT_POSES += [2.0 * math.cos(_a), 2.0 * math.sin(_a), 0.0]


def _setup(context):
    car_ids = ast.literal_eval(context.launch_configurations['car_ids'])
    if not isinstance(car_ids, list) or not car_ids:
        raise RuntimeError('car_ids 必须是非空列表')
    n = len(car_ids)
    domain = context.launch_configurations['domain_id']
    tick_period = float(context.launch_configurations['tick_period'])
    topics = [f'/Car{i}/pose_stamped' for i in car_ids]
    logdir = os.path.join(os.path.expanduser('~'), 'logfile')
    # 强制灌给每个子进程 —— 不管使用者当前的 shell 有没有设域、设的是什么
    sim_env = {'ROS_DOMAIN_ID': domain, 'ROS_AUTOMATIC_DISCOVERY_RANGE': 'SUBNET'}

    actions = [
        # ---- ★ 全局节拍源(本副本新增): 每个节拍 = 一个新的采样时刻, 见文件头 ----
        # ★ 本副本: /Sync_tick 是 PoseArray = 周期序号 + **六台车同一拍的位置快照**。
        #   burst 由 3 降到 1: 一条消息带 N 台车位置, 连发 3 份就是 3 倍空口流量, 而 QoS 是
        #   RELIABLE(DDS 自己会重传)⇒ 没有连发的必要。
        #   pose_topics **必须传**: 不传就退化成真机刚体名 /syx_car_N/pose_stamped, 仿真里一条
        #   都收不到 ⇒ 快照全部标无效 ⇒ 六台车一律不开周期(原地不动)。
        Node(package='ground_station', executable='tick_host', name='tick_host',
             output='screen', additional_env=sim_env,
             parameters=[{'period': tick_period, 'burst': 1,
                          'n_cars': n, 'pose_topics': topics}]),
        Node(package='fake_mocap', executable='fake_mocap', name='fake_mocap',
             output='screen', additional_env=sim_env,
             parameters=[{'n_bodies': n, 'mode': 'follow_vsafe', 'rate': 100.0,
                          'mirrors': [1.0] * 6,           # 与下面 agent 的 correctpi3=+1 配对
                          'initial_poses': _INIT_POSES[:3 * n]}]),
        Node(package='ground_station', executable='goal_host', name='goal_host',
             output='screen', additional_env=sim_env,
             parameters=[{'n_cars': n,
                          # ★ 参数组②(第九批值, 2026-11-11)实验参数 —— 与车端正式演示逐值一致。
                          #   Ds + wifi = 0.76 + 0.04 = **0.80 = 论文 R**; alpha = K_a = K_b = 0.285;
                          #   v_breve = Limit_velocity。这里显式传, 于是 launch 本身就是实验记录。
                          #   ⚠ 与 goal_host.cpp 里的默认值必须一致(改一处就改两处)。
                          'Ds': float(context.launch_configurations['Ds']),
                          'wifi_distance': float(context.launch_configurations['wifi']),
                          'K_a': float(context.launch_configurations['K_a']),
                          'Limit_velocity': float(
                              context.launch_configurations['Limit_velocity']),
                          # 每轮层数 = k=0..Maxiter-1。本副本 Maxiter=9 = 初始化(k=0) + 8 次迭代,
                          # 即口语「M=8/迭代8次」; 调大只影响仿真侧跑扫描(轮周期随层数线性增长)。
                          'Maxiter': int(context.launch_configurations['max_iter'])}]),
        Node(package='ground_station', executable='record_poses', name='record_poses',
             output='screen', additional_env=sim_env,
             parameters=[{'n_cars': n, 'pose_topics': topics,
                          'output_file': os.path.join(logdir, 'sim_car_poses.txt')}]),
        Node(package='ground_station', executable='record_vsafes', name='record_vsafes',
             output='screen', additional_env=sim_env,
             parameters=[{'n_cars': n,
                          'output_file': os.path.join(logdir, 'sim_vsafe.txt')}]),
    ]

    # 键盘节点(独立终端): 与真机演示同一套按键
    if context.launch_configurations['keyboard'].lower() in ('true', '1', 'yes'):
        inner = (
            'source /opt/ros/jazzy/setup.bash && '
            'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && '
            f'export ROS_DOMAIN_ID={domain} && '
            'source "$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_roundbar_nc4/install/setup.bash" && '
            'echo "=== 六车分布式演示(单机自测, 假位姿, 统一位置快照, DDS 域 {} ) ===" && '
            'echo "  ENTER/UP  : 使能六车" && '
            'echo "  ↑ ↓ ← →   : 切换目标组(上/下/左/右)" && '
            'echo "  BACKSPACE : 停(急停, 并把六车复位到初始圆)" && '
            'ros2 run ground_station keyboard; '
            'echo "keyboard 已退出"; read -p "按回车关闭本终端"'
        ).format(domain)
        actions.append(ExecuteProcess(cmd=['gnome-terminal', '--', 'bash', '-c', inner],
                                      output='screen', additional_env=sim_env))

    step_mode = context.launch_configurations['step_mode']
    drop_uk_prob = float(context.launch_configurations['drop_uk_prob'])
    if drop_uk_prob > 0.0:
        print(f'distributed_rehearsal.launch: ⚠ 故障注入已开启 drop_uk_prob={drop_uk_prob} '
              f'(主动丢邻居 uk —— 本架构下表现是"本周期少算几层", 不会永久卡死)')
    for cid in car_ids:
        actions.append(Node(
            package='car_agent', executable='car_agent',
            name=f'car{cid}_node', output='screen', additional_env=sim_env,
            parameters=[{'car_id': cid,
                         'pose_topic': f'/Car{cid}/pose_stamped',
                         # 显式统一方向约定, 不依赖 correctpi3 的 car_id<=3 -> -1 默认规则
                         # (那是为真机镜像车设的, 与 fake_mocap 的镜像模型不是一回事)
                         'correctpi3': 1.0,
                         'yaw_sign': 1.0,
                         'heading_offset_deg': 0.0,
                         # 对偶步长: paper=论文 W⁻¹(t_k)(默认) | const=旧常数 τ_λ。六车必须同值。
                         'step_mode': step_mode,
                         # K_b 显式钉住(默认 -1=自动, 自动值 = Maxiter 槽 = 下面 max_iter)——
                         # 做 M 扫描时必须钉住, 否则"改 M"会连带改 K_b, 两个变量混在一起。
                         'K_b_override': float(context.launch_configurations['k_b_override']),
                         # 全局节拍话题(本副本): 与 tick_host 发布的一致, 六车都订它。
                         'tick_topic': '/Sync_tick',
                         # ★ 统一位置快照(本副本核心): 位置只从节拍的 poses[1..N] 取, 不做任何
                         #   补偿 ⇒ 六台车对"谁和谁相连"的判断逐位相同。false 只用于单变量 A/B。
                         'snapshot': True,
                         # ★ 采样屏障关掉: 位置既然已经在本拍快照里齐了, 再等邻居的采样是白等
                         #   一个往返(4~5 ms ≈ Δt 的一半)。true 只用于诊断。
                         'wait_samples': False,
                         # ★ 快版改动 4: 停滞重发 30 ms(硬编码 100 ms 会卡在真机长尾上)
                         'stall_resend_ms': 30.0,
                         # ★ 快版改动 5b: 等待邻居 uk 时的自旋窗口(µs)。0 = 关闭。
                         'spin_wait_us': float(
                             context.launch_configurations['spin_wait_us']),
                         # 盲发守卫: 连续这么久没进展 ⇒ 改发零停车(见 car_agent.cpp 文件头)。
                         # ★ 按**秒**给(默认 0.5 s): 车端按节拍里的 Δt 自动折算成周期个数 ——
                         #   Δt=0.01 时"5 个周期"只有 50 ms, 网络抖一下就会误触发。
                         'aim_stall_s': float(
                             context.launch_configurations['aim_stall_s']),
                         # ⚠ round_abort_ms(旧架构的轮次中止看门狗)在本副本里**不生效也不用传**:
                         #   节拍架构下每个节拍强制开新周期, 不可能出现旧架构的全队永久卡死。
                         # 故障注入(仅供离线自测): 按此概率丢邻居 uk。
                         'drop_uk_prob': drop_uk_prob,
                         'log_file': os.path.join(logdir, f'sim_car{cid}.txt')}]))
    print('distributed_rehearsal.launch: 车号', car_ids, '; DDS 域', domain,
          '(与真车域 0 隔离); Δt =', tick_period, 's; 数据 ->',
          os.path.join(logdir, 'sim_car_poses.txt'), '/ sim_vsafe.txt / sim_carN_cycle.txt')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_ids', default_value='[1, 2, 3, 4, 5, 6]'),
        DeclareLaunchArgument('domain_id', default_value=_SIM_DOMAIN,
                              description='仿真专用 DDS 域; 保持默认 42 以与真车(域 0)隔离, '
                                          '改成 0 会让仿真去驱动真车'),
        DeclareLaunchArgument('keyboard', default_value='true',
                              description='是否另开终端跑键盘节点'),
        DeclareLaunchArgument('step_mode', default_value='paper',
                              description='对偶步长: paper=论文 W⁻¹(t_k)(默认) | const=旧常数 τ_λ。'
                                          '离线 A/B 对照就在这一个参数上切。'),
        DeclareLaunchArgument('max_iter', default_value='9',
                              description='每轮层数(实验参数槽 MAX_iter, k=0..Maxiter-1)。本副本 '
                                          'Maxiter=9 = 初始化(k=0) + 8 次迭代 = 口语「M=8/迭代8次」; '
                                          '仿真里改它用于验证层数的影响(轮周期随层数线性增长)。'),
        DeclareLaunchArgument('k_b_override', default_value='0.285',
                              description='K_b 显式覆盖(-1=自动=Maxiter 槽值)。默认 0.285 = '
                                          '参数组②(第九批值) alpha = K_a = K_b; '
                                          '车端由 ~/kb_override.txt 钉同一个值(tools/set_kb_override.sh)。'
                                          '设为 -1 可回到"自动 = Maxiter 槽"。'),
        DeclareLaunchArgument('tick_period', default_value='0.1',
                              description='固定采样周期 Δt(秒), 传给 tick_host。六车的采样时刻与'
                                          '下发时刻都由它决定: 每个节拍 = 一个采样周期, 上一周期'
                                          '算出的 μ 在下一个节拍下发(零阶保持 + 一拍延迟)。'
                                          '★ 本副本的 Δt = 0.1。看 carN_cycle.txt 的'
                                          'levels 列(每周期实际完成的层数)是否 = max_iter。'
                                          '★ 下界由物理决定: 每层至少一次车↔车 uk 往返(真机 ~7 ms/层),'
                                          '9 层要 Δt ≥ ~0.05 s。'
                                          '改它不用重编译; 真机上还要明显小于底盘桥的 0.4 s 看门狗。'
                                          '⚠ 真机轮次屏障档的论文条件要求释放间隔 ≤ 101.5 ms。'),
        DeclareLaunchArgument('Ds', default_value='0.76',
                              description='安全半径 Ds(米; 论文 D)。参数组② = 0.76。'
                                          '★ Ds + wifi = 互动半径 R, 两者的和决定"谁和谁相连" —— '
                                          '改了必须重跑准备(agent 锁存参数)。'),
        DeclareLaunchArgument('wifi', default_value='0.04',
                              description='通讯余量 wifi_distance(米)⇒ 互动半径 R = Ds + wifi。'
                                          '参数组② = 0.04 ⇒ R = 0.80(论文 R)。'),
        DeclareLaunchArgument('K_a', default_value='0.285',
                              description='论文 alpha(K_a = K_b)。参数组② = 0.285。'),
        DeclareLaunchArgument('Limit_velocity', default_value='0.07',
                              description='论文 v_breve(代码里 v̄/ṽ 合并成这一个)。参数组② = 0.07。'),
        DeclareLaunchArgument('spin_wait_us', default_value='0',
                              description='等待邻居 uk 时的短促自旋窗口(µs)。0 = 关闭(离线默认, '
                                          '干净 CPU 下没必要, 让 guard 循环去抢网格即可); '
                                          '真机脚本传 8000(快版实测值)以消掉接收侧的 5 ms 网格。'),
        DeclareLaunchArgument('aim_stall_s', default_value='0.5',
                              description='盲发守卫阈值(**秒**, 默认 0.5): 连续这么久一次迭代都没'
                                          '完成 ⇒ 手上只剩没经过避碰约束的 v*, 改发零停车'
                                          '(见 car_agent.cpp 文件头)。车端按节拍里的 Δt 自动折算'
                                          '成周期个数 —— Δt 很小时"5 个周期"只有几十毫秒, 会误触发。'),
        DeclareLaunchArgument('drop_uk_prob', default_value='0.0',
                              description='故障注入(仅供离线自测): 按此概率丢弃邻居的 uk 消息。'
                                          '本架构下表现是"那个周期少算几层"(下一拍自动重来), '
                                          '**不会**像旧架构那样全队永久卡死。默认 0 = 关闭。'),
        OpaqueFunction(function=_setup),
    ])
