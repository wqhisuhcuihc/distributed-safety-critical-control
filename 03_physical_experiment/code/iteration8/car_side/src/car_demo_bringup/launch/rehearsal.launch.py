"""rehearsal.launch.py — 单机全链路自测(假位姿,全程不触碰真串口)

    ros2 launch car_demo_bringup rehearsal.launch.py [car_ids:='[1,2,3,4,5,6]']

节点: 每车一对 socat pty + fake_mocap(按 /car{i}_vsafe 积分) + controller_host +
      N× car_agent + N× chassis_bridge(串口 = pty,安全隔离 /dev/ttyUSB0) +
      keyboard(独立终端) + 可选记录器(record:=true)。

自测流程(键盘终端):
    1. 等 ~5 s 让 fake_mocap 出位姿、host 就绪;
    2. 按 UP: host 保持发首组预瞄点,各车收敛向其靠拢
       (可另开终端: ros2 topic echo /uk_message6 观察轮次计数 0..Maxiter-1 循环);
    3. 按 ENTER: 预瞄点沿环运动,车跟随;
    4. 按 BACKSPACE: 全部归零复位(fake_mocap 回初始位);
    5. Ctrl-C 单个 car_agent 进程: 对应桥 ~2 s 内补零(watchdog)。
pty 输出: /tmp/car_demo_tty{id}V1,可用 tools/serial_frame_check.py 校验帧格式。
"""
import ast
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    car_ids = ast.literal_eval(context.launch_configurations['car_ids'])
    record = context.launch_configurations['record']
    pkg_share = get_package_share_directory('car_demo_bringup')
    geometry_yaml = os.path.join(pkg_share, 'config', 'ring_centers.yaml')

    if not isinstance(car_ids, list) or not car_ids:
        raise RuntimeError('car_ids 必须是非空列表')

    actions = []

    # 每车一对 pty: V0 接桥(socat 写端), V1 供串口帧校验脚本读取
    for cid in car_ids:
        v0 = f'/tmp/car_demo_tty{cid}V0'
        v1 = f'/tmp/car_demo_tty{cid}V1'
        for link in (v0, v1):
            if os.path.exists(link):
                try:
                    os.unlink(link)
                except OSError:
                    pass
        actions.append(ExecuteProcess(
            cmd=['socat', '-d', '-d',
                 f'pty,raw,echo=0,link={v0}',
                 f'pty,raw,echo=0,link={v1}'],
            output='log'))

    actions += [
        Node(package='fake_mocap', executable='fake_mocap',
             name='fake_mocap', output='screen', parameters=[geometry_yaml]),
        Node(package='ground_station', executable='controller_host',
             name='controller_host', output='screen', parameters=[geometry_yaml]),
        Node(package='ground_station', executable='record_poses',
             name='car_pose_recorder_node', output='screen',
             parameters=[{'n_cars': len(car_ids)}],
             condition=IfCondition(record)),
        Node(package='ground_station', executable='record_vsafes',
             name='car_vsafe_recorder_node', output='screen',
             parameters=[{'n_cars': len(car_ids)}],
             condition=IfCondition(record)),
        ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-c',
                 'ros2 run ground_station keyboard; '
                 'echo "keyboard 已退出"; read -p "按回车关闭本终端"'],
            output='screen'),
    ]

    for cid in car_ids:
        actions.append(Node(
            package='car_agent', executable='car_agent',
            name=f'car{cid}_node', output='screen',
            parameters=[{'car_id': cid,
                         'pose_topic': f'/Car{cid}/pose_stamped'}]))
        actions.append(Node(
            package='chassis_bridge', executable='chassis_bridge',
            name=f'board_serial{cid}', output='screen',
            parameters=[{'car_id': cid,
                         'port': f'/tmp/car_demo_tty{cid}V0'}]))
    print('rehearsal.launch: 车号', car_ids,
          '; 帧校验: python3 tools/serial_frame_check.py /tmp/car_demo_tty{id}V1')
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_ids', default_value='[1, 2, 3, 4, 5, 6]'),
        DeclareLaunchArgument('record', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
