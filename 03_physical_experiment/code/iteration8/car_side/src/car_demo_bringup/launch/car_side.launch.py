"""car_side.launch.py — 车载端(跑在每台车载电脑上)

    ros2 launch car_demo_bringup car_side.launch.py \
        car_ids:='[6]' [pose_topics:='["/Rigid_Body_009/pose_stamped"]'] [bridge_ports:='["/dev/ttyUSB0"]']

为每辆车启动: car_agent(car{id}_node, 订阅 pose_topic) + chassis_bridge(board_serial{id})。
  * car_ids:    本机承载的车号列表(Python 列表语法)
  * pose_topics: 与 car_ids 对齐的位姿话题列表;留空 [] 时按车号自动生成
                "/Rigid_Body_{id:03d}/pose_stamped"(csl 风格的刚体命名示例),
                真机请与 Motive 中刚体实际名字核对(natnet_client 按刚体名发布)。
  * bridge_ports: 与 car_ids 对齐的串口列表;留空 [] 时: 单车默认 /dev/ttyUSB0,
                多车默认 /dev/null(不会驱动任何下位机,请显式指定!)

注意: agent 使能前持续发布零 vsafe;桥内另有 2 s watchdog;BACKSPACE 为急停。
"""
import ast

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch_ros.actions import Node


def _setup(context):
    car_ids = ast.literal_eval(context.launch_configurations['car_ids'])
    pose_topics = ast.literal_eval(context.launch_configurations['pose_topics'])
    bridge_ports = ast.literal_eval(context.launch_configurations['bridge_ports'])

    if not isinstance(car_ids, list) or not car_ids:
        raise RuntimeError('car_ids 必须是非空列表, 如 car_ids:=\'[6]\'')
    n = len(car_ids)

    if pose_topics and len(pose_topics) != n:
        raise RuntimeError('pose_topics 长度须与 car_ids 一致')
    if not pose_topics:
        pose_topics = [f'/Rigid_Body_{i:03d}/pose_stamped' for i in car_ids]

    if bridge_ports and len(bridge_ports) != n:
        raise RuntimeError('bridge_ports 长度须与 car_ids 一致')
    if not bridge_ports:
        if n == 1:
            bridge_ports = ['/dev/ttyUSB0']
        else:
            bridge_ports = ['/dev/null'] * n
            print('WARN(car_side.launch): 多车但未指定 bridge_ports, 串口默认 /dev/null,'
                  ' 不会驱动任何下位机! 真机请显式传 bridge_ports.')

    nodes = []
    for i in range(n):
        cid = car_ids[i]
        nodes.append(Node(
            package='car_agent', executable='car_agent',
            name=f'car{cid}_node', output='screen',
            parameters=[{'car_id': cid, 'pose_topic': pose_topics[i]}]))
        nodes.append(Node(
            package='chassis_bridge', executable='chassis_bridge',
            name=f'board_serial{cid}', output='screen',
            parameters=[{'car_id': cid, 'port': bridge_ports[i]}]))
        print(f'car_side.launch: car{cid} pose_topic={pose_topics[i]} port={bridge_ports[i]}')
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_ids', default_value='[6]'),
        DeclareLaunchArgument('pose_topics', default_value='[]'),
        DeclareLaunchArgument('bridge_ports', default_value='[]'),
        OpaqueFunction(function=_setup),
    ])
