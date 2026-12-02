"""ground.launch.py — 地面端(跑在地面/演示电脑上)

    ros2 launch car_demo_bringup ground.launch.py [use_fake_mocap:=false] [record:=false]

启动: controller_host(圆环演示主机) + keyboard(独立终端,按键只发 /Car/key)。
可选: fake_mocap(假位姿,自测/无 Motive 演示用)、记录器。
用法(配合键盘终端):
    UP -> 发送首组预瞄点并保持(等车收敛); ENTER -> 预瞄点运动; BACKSPACE -> 停。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg_share = get_package_share_directory('car_demo_bringup')
    geometry_yaml = os.path.join(pkg_share, 'config', 'ring_centers.yaml')

    use_fake_mocap = LaunchConfiguration('use_fake_mocap')
    record = LaunchConfiguration('record')
    n_cars = LaunchConfiguration('n_cars')

    keyboard_term = ExecuteProcess(
        cmd=['gnome-terminal', '--', 'bash', '-c',
             'ros2 run ground_station keyboard; '
             'echo "keyboard 已退出"; read -p "按回车关闭本终端"'],
        output='screen',
    )

    nodes = [
        DeclareLaunchArgument('use_fake_mocap', default_value='false'),
        DeclareLaunchArgument('record', default_value='false'),
        DeclareLaunchArgument('n_cars', default_value='6'),

        Node(package='ground_station', executable='controller_host',
             name='controller_host', output='screen',
             parameters=[geometry_yaml]),

        Node(package='fake_mocap', executable='fake_mocap',
             name='fake_mocap', output='screen',
             parameters=[geometry_yaml],
             condition=IfCondition(use_fake_mocap)),

        Node(package='ground_station', executable='record_poses',
             name='car_pose_recorder_node', output='screen',
             parameters=[{'n_cars': n_cars}],
             condition=IfCondition(record)),
        Node(package='ground_station', executable='record_vsafes',
             name='car_vsafe_recorder_node', output='screen',
             parameters=[{'n_cars': n_cars}],
             condition=IfCondition(record)),
    ]

    return LaunchDescription([*nodes, keyboard_term])
