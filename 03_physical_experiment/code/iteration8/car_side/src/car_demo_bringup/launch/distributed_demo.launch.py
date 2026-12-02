"""distributed_demo.launch.py — 六车分布式一致避碰演示: 地面端(仅地面站启动)

⚠ 本文件属于 ros2_car_ws_v2_iter8_tac_roundbar_nc4 —— 「六车·每轮 8 次对偶更新·论文动态步长·
  **轮次屏障 + 冻结位置广播** + 快版通讯机制·**参数组②(第九批值)**」版(2026-11-11)。
  血统: iter8_tac_roundbar(2026-09-19) → iter9_tac_roundbar(M=10, 09-20) → iter7_tac_roundbar(M=8) → 本副本。
  本副本相对上一版的三点改动:
   (1) **参数组②(与第九批逐值相同)**: Ds 0.76 / wifi 0.04(⇒ 互动半径 R = Ds + wifi = **0.80** = 论文 R)/
       alpha = K_a = K_b = 0.285 / v_breve = Limit_velocity = 0.07 /
       v_bar = 0.073 / Maxiter = 8；tau 0.4 不变。
   (2) **目标表换成用户 2026-11-11 的新表**(与程序一逐字相同, 见 goal_host.cpp)。
   (3) 论文 M=8：从 λ=0 冷启动后执行 8 次对偶/控制更新。
  ★ 通讯机制(沿用快版): uk BEST_EFFORT / stall_resend_ms 30 / tick 内循环 / 等待期自旋。
  时间结构(**轮次屏障**, 没有固定 Δt): 每台车跑满一整轮(M 层)就往 /round_done{i} 报一条,
  地面站 tick_host 收齐六台才**采一次位姿快照并冻结重发**(/Sync_tick = PoseArray, poses[0] =
  周期号, poses[1..N] = 六车同一拍位置)⇒ 采样时刻 = 六车里**最慢那一轮**跑完的时刻。
  ⚠ 论文条件 ② 要求采样周期 Δt ≤ **101.5 ms**(n=2, Ds 0.76 / wifi 0.04 / α 0.285 / ṽ 0.07 /
  v̄ 0.073 / ē 0.003 / D_0 0.6)。本档的释放间隔必须保持在这个量级; **出现 0.5 s 屏障超时的那一拍
  不满足论文假设**(判据: tick_host 日志里「屏障超时」应几乎不出现)。
  运行方式:
    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4        # ① 准备(换工作区 + 重启 agent)
    bash ~/桌面/小车修改/start_demo.sh                      # ② 起演示(脚本由 ① 生成)
    bash ~/桌面/小车修改/exp.sh 6 --iter8 --roundbar --nc4 --collect 标签   # ③ 收数据

部署架构(与老 ROS1 一致, 车车局部通信):
  - 车载端: 每台车载 NUC 上由 car_deploy_cache_roundbar/scripts/ 那套(gen_car_scripts.sh 生成)
    运行各自的 car_agent(分布式安全控制器), chassis_bridge 常驻 —— agent 之间经
    /Samples_Car{id}、/uk_message{id} 直接互发中间变量, 并各自订阅地面站的 /Sync_tick。
  - 本文件只启动地面端: tick_host(**轮次屏障节拍源**) + goal_host(标称指令 /Target_pose:
    4 组 × 6 车目标 + 实验参数) + record_poses/record_vsafes(数据记录) + keyboard(独立终端)。
  - natnet_client 另行启动(见 natnet.launch.py 或手工 setsid), 发布
    /syx_car_1..6/pose_stamped(Motive 刚体 "syx car 1".."syx car 6", ID 20~25)。

用法:
  ros2 launch car_demo_bringup distributed_demo.launch.py
  ros2 launch car_demo_bringup distributed_demo.launch.py car_ids:='[1, 2]'   # 只带前两车
  ros2 launch car_demo_bringup distributed_demo.launch.py max_iter:=8         # 改 M

★ tick_period(默认 0.1 s)在屏障模式下**不再是采样周期** —— 采样由 /round_done 收齐触发;
  它只作为 tick_host 内部的参考/兜底量。真正要盯的是**释放间隔**(tick_host 日志里的时间差,
  或车端 carN_step.txt 里相邻轮的时间差), 它必须 ≤ 100 ms(论文条件 ②)。
  ⚠ 屏障超时 barrier_timeout_s 默认 0.5 s = 逃生阀: 有车掉线时照样放行, 但那一拍的采样周期
  变成 0.5 s, 不满足论文假设 ⇒ 现场看到超时提示就该重做一次。

操作(键盘终端, 键盘必须在地面站):
  ENTER 或 ↑ 使能六车(未使能不发指令); ↑/↓/←/→ 切换 4 组目标;
  BACKSPACE 停(急停, 再 ENTER 恢复)。
  四组目标的具体坐标见 goal_host.cpp 的 kDefaultGoals(上/下/左/右 各 6 个点);
  每次按键时各车从**当前位置**出发驶向本组自己的目标(算法无"起点"概念)。
  ★ 第一拍: 使能后车**立刻**按 P 控制器的理想控制输入起步(论文的 v(t_0)=v*(t_0)),
    之后每个采样周期才用"上一周期优化结果"驱动 —— 与论文实验完全一致。

标定/镜像: 各车 heading_offset_deg / correctpi3 / yaw_sign 在车端(distributed_car.launch.py
  默认表, 或 tools/gen_car_scripts.sh 生成的 run_agent{N}.sh), 不在这里。

⚠ 参与车数必须与在线的 agent 数一致: agent 从 /Target_pose 的 N 槽定规模; **tick_host 的
  n_cars 必须与 car_ids 一致**, 否则永远收不齐轮次报告(只能走 0.5 s 屏障超时)。
⚠ 车端必须是**轮次屏障版** car_agent(~/car_side_ws_roundbar): 它多发布 /round_done{i};
  旧版(只订阅 Int64 的 /Sync_tick)与这里的 PoseArray **话题类型不匹配** ⇒ 收不到节拍 ⇒ 车不动。
"""
import ast

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    car_ids = ast.literal_eval(context.launch_configurations['car_ids'])
    if not isinstance(car_ids, list) or not car_ids:
        raise RuntimeError('car_ids 必须是非空列表')
    n_cars = len(car_ids)
    tick_period = float(context.launch_configurations['tick_period'])
    if tick_period <= 0.0 or tick_period > 0.25:
        raise RuntimeError(
            f'tick_period={tick_period} 不合理: 必须 > 0 且 ≤ 0.25 '
            f'(底盘桥看门狗 0.4 s 靠每个节拍下发的 vsafe 喂, 见文件头)')

    # 默认即当前真机刚体名(Motive 里 "syx car N" -> 话题 /syx_car_N/pose_stamped)
    raw_topics = context.launch_configurations['pose_topics'].strip()
    pose_topics = ast.literal_eval(raw_topics) if raw_topics else \
        [f'/syx_car_{i}/pose_stamped' for i in car_ids]
    if len(pose_topics) != n_cars:
        raise RuntimeError(
            f'pose_topics({len(pose_topics)} 个)与 car_ids({n_cars} 台)数量不一致')

    nodes = [
        # ---- ★ 全局节拍源 + 统一位置快照(本副本核心, 见 tick_host.cpp 文件头) ----
        # 每 tick_period 秒向 /Sync_tick 发一条 geometry_msgs/PoseArray:
        #   poses[0] = 周期序号 + 布局版本; poses[1..N] = 六台车**同一拍**的世界系位置。
        #   n_cars / pose_topics **必须传**: 不传就退化成真机刚体名默认表。
        #   burst=1: 一条消息带 N 台车位置, 连发 3 份是 3 倍空口流量, 而 QoS 是 RELIABLE。
        # 它一直在发(不判断实验是否开始), 与 goal_host / keyboard 完全解耦。
        # 六车收到节拍 = 新的采样时刻: 先下发上一周期的 μ, 再按本拍快照开新周期。
        Node(package='ground_station', executable='tick_host',
             name='tick_host', output='screen',
             parameters=[{'period': tick_period, 'burst': 1,
                          'n_cars': n_cars, 'pose_topics': pose_topics}]),
        # ---- 标称指令发布(4 组 × n_cars 个目标 + 实验参数, 10 Hz) ----
        Node(package='ground_station', executable='goal_host',
             name='goal_host', output='screen',
             # ★ 参数组②(第九批值, 2026-11-11)实验参数 —— 与车端正式演示逐值一致:
             #   Ds + wifi = 0.76 + 0.04 = 0.80 = 论文 R; alpha = K_a = K_b = 0.285;
             #   v_breve = Limit_velocity = 0.07; Maxiter = 9(每轮 9 层 = 初始化 + 8 次迭代)。
             #   ⚠ 与 goal_host.cpp 里的默认值必须一致(改一处就改两处)。
             parameters=[{'n_cars': n_cars,
                          'Ds': float(context.launch_configurations['Ds']),
                          'wifi_distance': float(context.launch_configurations['wifi']),
                          'K_a': float(context.launch_configurations['K_a']),
                          'Limit_velocity': float(
                              context.launch_configurations['Limit_velocity']),
                          'v_bar': float(context.launch_configurations['v_bar']),
                          'Maxiter': int(context.launch_configurations['max_iter'])}]),
        # ---- 数据记录(与老代码同格式, 本机 ~/logfile/ 下) ----
        # ⚠ record_poses 必须显式传 pose_topics, 否则退化成订阅 /Car{i}/pose_stamped
        #   (假位姿话题名)而收不到位姿 —— 文件只有表头且不报错, 很容易误判成"车没动"。
        Node(package='ground_station', executable='record_poses',
             name='record_poses', output='screen',
             parameters=[{'n_cars': n_cars, 'pose_topics': pose_topics}]),
        Node(package='ground_station', executable='record_vsafes',
             name='record_vsafes', output='screen',
             parameters=[{'n_cars': n_cars}]),
    ]
    # ---- 键盘节点(独立终端, 需要 raw 模式 stdin; 方向键事件广播给车端 agent) ----
    inner = (
        'source /opt/ros/jazzy/setup.bash && '
        'export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && '
        'source "$HOME/桌面/小车修改/ros2_car_ws_v2_iter8_tac_roundbar_nc4/install/setup.bash" && '
        'echo "=== 分布式演示键盘(地面站, 六车·迭代8次(M=9)·动态步长·轮次屏障+冻结位置广播版) ===" && '
        'echo "  ENTER/UP  : 使能六车(未使能前车不动)" && '
        'echo "  ↑ ↓ ← →   : 切换目标组(上/下/左/右) —— 六车各驶向本组自己的点" && '
        'echo "  BACKSPACE : 停(急停)" && '
        'echo "  (轮次屏障: 六车都跑满一轮才采一次位姿快照+下发; 使能后第一拍即按 P 控制器初值起步)" && '
        'ros2 run ground_station keyboard; '
        'echo "keyboard 已退出"; read -p "按回车关闭本终端"'
    )
    nodes.append(ExecuteProcess(cmd=['gnome-terminal', '--', 'bash', '-c', inner],
                                output='screen'))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_ids', default_value='[1, 2, 3, 4, 5, 6]'),
        # 留空 = 按车号生成 /syx_car_N/pose_stamped
        DeclareLaunchArgument('pose_topics', default_value=''),
        # 采样周期 Δt(秒): 六车的采样时刻与下发时刻都由它决定(见文件头)。改它不用重编译。
        DeclareLaunchArgument('tick_period', default_value='0.1',
                              description='屏障模式下**不是采样周期**(采样由六车 /round_done 收齐'
                                          '触发), 只作 tick_host 内部参考/兜底量。本副本 = 0.1。'
                                          '要盯的是释放间隔(须 ≤ 101.5 ms, 论文条件②)。'),
        DeclareLaunchArgument('max_iter', default_value='8',
                              description='每轮执行 Maxiter 次对偶更新。论文参数 M=8。'),
        DeclareLaunchArgument('Ds', default_value='0.76',
                              description='安全半径 Ds(米; 论文 D)。参数组② = 0.76。'),
        DeclareLaunchArgument('wifi', default_value='0.04',
                              description='通讯余量 ⇒ 互动半径 R = Ds + wifi = 0.80。参数组②。'),
        DeclareLaunchArgument('K_a', default_value='0.285',
                              description='论文 alpha(K_a = K_b)。参数组② = 0.285。'),
        DeclareLaunchArgument('Limit_velocity', default_value='0.07',
                              description='论文 v_breve。参数组② = 0.07。'),
        DeclareLaunchArgument('v_bar', default_value='0.073',
                              description='标称控制器圆盘速度上限。论文参数 = 0.073。'),
        OpaqueFunction(function=_setup),
    ])
