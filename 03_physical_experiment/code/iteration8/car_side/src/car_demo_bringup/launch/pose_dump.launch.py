"""pose_dump.launch.py — 调试工具: 每个话题开一个终端实时 echo

    ros2 launch car_demo_bringup pose_dump.launch.py \
        topics:='["/Target_pose", "/uk_message6", "/Samples_Car6", "/car6_vsafe"]'
"""
import ast

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction


def _setup(context):
    topics = ast.literal_eval(context.launch_configurations['topics'])
    if not isinstance(topics, list):
        raise RuntimeError('topics 必须是非空字符串列表')
    procs = []
    for t in topics:
        procs.append(ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-c',
                 f'ros2 topic echo {t}; read -p "按回车关闭"'],
            output='screen'))
    return procs


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'topics',
            default_value='["/Target_pose", "/uk_message6", "/car6_vsafe"]'),
        OpaqueFunction(function=_setup),
    ])
