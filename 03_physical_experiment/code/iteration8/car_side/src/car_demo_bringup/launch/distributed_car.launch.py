"""distributed_car.launch.py — 车载端分布式 agent(在每台车载 NUC 上各跑一份)

    ros2 launch car_demo_bringup distributed_car.launch.py car_id:=1
    (pose_topic / heading_offset_deg / correctpi3 / yaw_sign / tick_topic 可覆盖;
     默认值按车号查 _DEFAULTS 表, 即 2026-11-10 重建刚体后的重标定值)

⚠ 本文件属于 ros2_car_ws_v2_iter4_tac_fixed —— 「固定采样周期 Δt 全局节拍」版。
  agent 多订阅一个 /Sync_tick(tick_topic): 地面站的 tick_host 每 Δt 发一条, 六车收到节拍
  = 新的采样时刻 —— 先把**上一周期**算出的 μ 下发, 再采位姿、重建 QP、开始本轮的 M 层迭代。
  完整说明见 car_agent.cpp / tick_host.cpp 文件头。tick_topic 只是让"节拍话题名"可换, 真机
  一律用默认值 /Sync_tick(与 distributed_demo.launch.py 里 tick_host 发的一致)。

部署架构(与老 ROS1 一致):
  - 分布式安全控制 agent 跑在车上: 本文件 + chassis_bridge(桥由 run_bridge{1,2}.sh
    以 root 常驻, 与本 launch 分开)。
  - 地面站负责: natnet_client 发布 OptiTrack 位姿、tick_host 发全局节拍、goal_host 发布
    /Target_pose(标称目标+实验参数)、keyboard、数据记录 —— 见 distributed_demo.launch.py。
  - agent 订阅本车位姿话题(地面站 natnet 跨网发布), 与另一台车的 agent 经
    /Samples_Car{id}、/uk_message{id} 话题在车车之间直接广播/接收(不经地面站),
    完整运行分布式对偶迭代后发布 /car{id}_vsafe, 由本机桥串口下发。
  - 必须 export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET 后再启动。

刚体对应表(2026-09-12 实测, Motive 中名字 -> 车轮号 -> OptiTrack ID):
  car1: syx car 1 / ID 20 / 192.168.1.71   car2: syx car 2 / ID 21 / 192.168.1.72
  car3: syx car 3 / ID 22 / 192.168.1.73   car4: syx car 4 / ID 23 / 192.168.1.74
  car5: syx car 5 / ID 24 / 192.168.1.75   car6: syx car 6 / ID 25 / 192.168.1.76
heading_offset_deg / correctpi3 / yaw_sign: 2026-09-12 六车全部重新标定(闭环验收
  tools/axis_check.py, |ε| ≤ 2.3°), 见下表与指南 §3.5。
  镜像底盘 car3/car4/car5(+vy 偏车头 -90° 即向右): 必须 correctpi3=-1 **且**
  yaw_sign=-1 —— 只用 correctpi3=-1 配合成 offset 是"仅在标定当时朝向下成立"的
  应急解(所需 offset 随车头朝向以 -2× 漂移, 实测已证实)。原理见指南 §3.7。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node

# car_id -> (默认刚体位姿话题, heading_offset_deg, correctpi3, yaw_sign)
# 后三项 = 2026-11-10 重建刚体后重新整定值(镜像车 yaw_sign=-1); 见指南 §3.5。
_DEFAULTS = {
    1: ('/syx_car_1/pose_stamped', -86.4, 1.0, 1.0),    # car1 NUC @192.168.1.71, ID 20
    2: ('/syx_car_2/pose_stamped', -93.5, 1.0, 1.0),    # car2 NUC @192.168.1.72, ID 21
    3: ('/syx_car_3/pose_stamped', -88.1, -1.0, -1.0),  # car3 NUC @192.168.1.73, ID 22 镜像
    4: ('/syx_car_4/pose_stamped', -86.9, -1.0, -1.0),  # car4 NUC @192.168.1.74, ID 23 镜像
    5: ('/syx_car_5/pose_stamped', 93.0, -1.0, -1.0),   # car5 NUC @192.168.1.75, ID 24 镜像(板反装 ~180°)
    6: ('/syx_car_6/pose_stamped', -93.1, 1.0, 1.0),    # car6 NUC @192.168.1.76, ID 25
}
_OFFSET_SENTINEL = -999.0   # heading_offset_deg / correctpi3 / yaw_sign 的"未显式给出"哨兵


def _setup(context):
    car_id = int(context.launch_configurations['car_id'])
    pose_topic = context.launch_configurations['pose_topic']
    offset_deg = float(context.launch_configurations['heading_offset_deg'])
    correctpi3 = float(context.launch_configurations['correctpi3'])
    yaw_sign = float(context.launch_configurations['yaw_sign'])
    # 改进项④/②: 主循环频率与采样重发间隔。默认 200 / 4.0 与既有部署逐位等价
    # (divisor = loop_hz*period/1000 = 0.8 → 取整为 1 → 逐 tick 重发, 同原版)。
    loop_hz = int(context.launch_configurations['loop_hz'])
    sample_period_ms = float(context.launch_configurations['sample_period_ms'])
    # 对偶步长: "paper" = 论文第三章 W⁻¹(t_k)(本工作区默认) | "const" = 旧常数 τ_λ。
    # ⚠ 六台车必须同值(同一条链路两端步长不同 ⇒ λ 位错开)。A/B 对照用 tools/set_step_mode.sh。
    step_mode = context.launch_configurations['step_mode']
    # K_b 钉住(2026-09-16 第四批实验值 0.185 = 论文 alpha): 不钉住时 agent 会自动取
    # Maxiter 槽(K_b 没有协议槽, 只能在这里钉, 见 car_agent.cpp 文件头)。
    k_b_override = float(context.launch_configurations['k_b_override'])
    # ---- 全局节拍(本副本新增, 见文件头) ----
    tick_topic = context.launch_configurations['tick_topic']
    # ★ 本副本新增: 轮次标志位话题(每跑满一整轮发一条带轮号的 Int64, 见 car_agent.cpp 文件头
    #   「轮次标志位」)。留空 = /round_done<车号> —— 与地面站 tick_host 的 round_topic_prefix
    #   默认值配对, 所以**真机一律不用传**(车端脚本一个字没改)。
    round_flag_topic = context.launch_configurations['round_flag_topic']
    # ⚠⚠ **必须在这里转类型** —— launch_configurations 里永远是**字符串**。直接把
    #   'true' 塞进参数就是 "parameter 'idle_feed' has invalid type: ... is of type {bool},
    #   setting it to {string} is not allowed" ⇒ 六台 agent **一启动就 exit -6**,
    #   现象是"演示起来了但一辆车都不动"(与 spin_wait_us 那个坑同一类)。
    #   离线彩排发现不了它: rehearsal launch 自己造参数字典, 不走这条转发路径。
    idle_feed = context.launch_configurations['idle_feed'].strip().lower() in \
        ('true', '1', 'yes', 'on')
    feed_timeout_s = float(context.launch_configurations['feed_timeout_s'])
    # Δt 本身**不在车端**: 车只是"收到一次节拍算一个周期", 节拍多快由地面站 tick_host 定
    # (仿真里是 launch 参数 tick_period, 真机改 tick_host.cpp 的默认值)。车端这两个参数只管
    # "听哪个话题"与"多久没进展就停"。
    aim_stall_cycles = int(context.launch_configurations['aim_stall_cycles'])
    # ★快版(改动5b) 等待邻居 uk 时的短促自旋窗口(µs)。**必须 float** —— 写成 '8000'
    #   字符串会让 rclcpp 抛 "parameter 'spin_wait_us' has invalid type" ⇒ 六台 agent
    #   全部起不来(exit -6), 现象是"演示起来了但一辆车都不动", 极易误判成车坏了。
    #   8000 = 真机定标值(1/2 邻居 P90 = 86~95 ms); 离线用 0(关闭, 单机自旋纯浪费)。
    #   step/orig/fixed 旧二进制不声明这个参数 ⇒ 传下去只是被忽略(无害)。
    spin_wait_us = float(context.launch_configurations['spin_wait_us'])

    topic_default, offset_default, corr_default, ys_default = _DEFAULTS.get(
        car_id, ('', 0.0, 1.0, 1.0))
    if not pose_topic:
        if topic_default:
            pose_topic = topic_default
        else:
            pose_topic = f'/Rigid_Body_{car_id:03d}/pose_stamped'
    if offset_deg == _OFFSET_SENTINEL:
        offset_deg = offset_default
    if correctpi3 == _OFFSET_SENTINEL:
        correctpi3 = corr_default
    if yaw_sign == _OFFSET_SENTINEL:
        yaw_sign = ys_default

    node = Node(
        package='car_agent', executable='car_agent',
        name=f'car{car_id}_node', output='screen',
        parameters=[{'car_id': car_id,
                     'pose_topic': pose_topic,
                     'heading_offset_deg': offset_deg,
                     'correctpi3': correctpi3,
                     'yaw_sign': yaw_sign,
                     'loop_hz': loop_hz,
                     'sample_period_ms': sample_period_ms,
                     'step_mode': step_mode,
                     'K_b_override': k_b_override,
                     'tick_topic': tick_topic,
                     'round_flag_topic': round_flag_topic,
                     'idle_feed': idle_feed,
                     'feed_timeout_s': feed_timeout_s,
                     'aim_stall_cycles': aim_stall_cycles,
                     'spin_wait_us': spin_wait_us}])
    print(f'distributed_car.launch: car{car_id} pose_topic={pose_topic} '
          f'heading_offset_deg={offset_deg} correctpi3={correctpi3} yaw_sign={yaw_sign} '
          f'loop_hz={loop_hz} sample_period_ms={sample_period_ms} step_mode={step_mode} '
          f'K_b_override={k_b_override} tick_topic={tick_topic} '
          f'aim_stall_cycles={aim_stall_cycles} spin_wait_us={spin_wait_us} '
          f'round_flag_topic={round_flag_topic or "(auto: /round_doneN)"} '
          f'idle_feed={"开" if idle_feed else "关"} feed_timeout_s={feed_timeout_s}')
    return [node]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_id', default_value='1'),
        DeclareLaunchArgument('pose_topic', default_value=''),
        DeclareLaunchArgument('heading_offset_deg', default_value=str(_OFFSET_SENTINEL)),
        DeclareLaunchArgument('correctpi3', default_value=str(_OFFSET_SENTINEL)),
        DeclareLaunchArgument('yaw_sign', default_value=str(_OFFSET_SENTINEL)),
        DeclareLaunchArgument('loop_hz', default_value='200',
                              description='主循环频率。200=既有基线; 500/1000=改进项④, '
                                          '须同时确认 sample_period_ms 使采样分频生效'),
        DeclareLaunchArgument('sample_period_ms', default_value='4.0',
                              description='改进项②: 采样重发最小间隔(ms)。分频比 = '
                                          'loop_hz*此值/1000 四舍五入, 1 即逐 tick(=原版)。'),
        DeclareLaunchArgument('step_mode', default_value='paper',
                              description='对偶步长: paper=论文 W⁻¹(t_k)(默认) | const=旧常数 τ_λ。'
                                          '六台车必须同值; A/B 对照用 tools/set_step_mode.sh'),
        DeclareLaunchArgument('k_b_override', default_value='0.285',
                              description='K_b 显式覆盖(-1=自动=Maxiter 槽值)。'
                                          '**第九批(2026-11-10)** 钉成 0.285(= 论文 alpha = K_a; '
                                          '自动值 = Maxiter 槽值 9, 是错的)。'
                                          '真值优先取车上的 ~/kb_override.txt(run_agentN_*.sh 读后传进来)。'),
        DeclareLaunchArgument('spin_wait_us', default_value='8000',
                              description='★快版(改动5b): 等待邻居 uk 时短促自旋的窗口(µs), '
                                          '0=关闭。8000 = 真机定标值(1/2 邻居 P90 = 86~95 ms); '
                                          '离线自检/仿真传 0。⚠ 必须传 float(默认值即 float 字面量)。'),
        DeclareLaunchArgument('idle_feed', default_value='true',
                              description='★本副本: 等待期 vsafe 心跳。true(默认)= 空转的那几拍按 '
                                          'loop_hz 重发最后一条 vsafe(只为喂底盘桥的 0.4 s watchdog) '
                                          '—— 轮次屏障的两拍间隔可能比 0.4 s 长。false = 逐位退回 '
                                          'fixed_snap 的行为(A/B 用)。⛔ 不改变任何控制量。'),
        DeclareLaunchArgument('feed_timeout_s', default_value='1.0',
                              description='★本副本: 心跳上限(秒)。距最后一条节拍超过它就**停止** '
                                          'vsafe 心跳 ⇒ 底盘桥的 0.4 s watchdog 停车。没有它, '
                                          '"节拍源死了"会变成"拿着最后一条指令一直走"(把失效模式 '
                                          '从「停」改成「盲跑」)。0 = 不限(不建议)。'),
        DeclareLaunchArgument('round_flag_topic', default_value='',
                              description='★本副本: 轮次标志位话题(每跑满一整轮发一条 Int64=轮号, '
                                          '地面站 tick_host 收齐六台才发下一拍)。**留空 = '
                                          '/round_done<车号>**, 与地面站默认前缀配对 ⇒ 真机不用传; '
                                          '只有把两套车端放同一 DDS 域做 A/B 时才需要改。'),
        DeclareLaunchArgument('tick_topic', default_value='/Sync_tick',
                              description='(本副本)全局节拍话题: 地面站 tick_host 每 Δt 发一条, '
                                          '六车收到 = 新的采样时刻(先下发上一周期的 μ, 再采位姿开新周期)。'
                                          '真机一律用默认值; 只有把仿真与真机放同一域做对照时才需要改。'),
        DeclareLaunchArgument('aim_stall_cycles', default_value='5',
                              description='(本副本)盲发守卫: 连续这么多个周期一次迭代都没完成 ⇒ 手上'
                                          '只剩未经过避碰约束的 v*, 改发零停车(见 car_agent.cpp 文件头)。'),
        OpaqueFunction(function=_setup),
    ])
