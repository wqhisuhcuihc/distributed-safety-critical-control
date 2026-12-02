"""recorders.launch.py — 记录节点(格式与 ROS1 相同,旧分析脚本可继续用)

    ros2 launch car_demo_bringup recorders.launch.py n_cars:=6
输出(默认): $HOME/logfile/car_poses_wide.txt 与 $HOME/logfile/record_vsafe.txt
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    n_cars = LaunchConfiguration('n_cars')
    return LaunchDescription([
        DeclareLaunchArgument('n_cars', default_value='6'),

        Node(package='ground_station', executable='record_poses',
             name='car_pose_recorder_node', output='screen',
             parameters=[{'n_cars': n_cars}]),
        Node(package='ground_station', executable='record_vsafes',
             name='car_vsafe_recorder_node', output='screen',
             parameters=[{'n_cars': n_cars}]),
    ])
