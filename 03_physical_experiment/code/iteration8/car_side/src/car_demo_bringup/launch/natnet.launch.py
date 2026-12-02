"""natnet.launch.py — OptiTrack NatNet 客户端(真机联调用)

    ros2 launch car_demo_bringup natnet.launch.py server_address:=<Motive IP>

发布: /<Motive刚体名>/pose_stamped(原始 NatNet 坐标)。
Motive 刚体命名注意: 名字有空格会被替换为下划线;agent 的 pose_topic 参数
必须与发布话题一致(见 car_side.launch.py 的 pose_topics 参数说明)。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('server_address', default_value=''),
        DeclareLaunchArgument('local_address', default_value=''),
        DeclareLaunchArgument('discovery_timeout', default_value='30.0'),
        DeclareLaunchArgument('use_timestamps', default_value='true'),

        Node(package='natnet_client', executable='natnet_node',
             name='natnet_node', output='screen',
             parameters=[{
                 'server_address': LaunchConfiguration('server_address'),
                 'local_address': LaunchConfiguration('local_address'),
                 'discovery_timeout': LaunchConfiguration('discovery_timeout'),
                 'use_timestamps': LaunchConfiguration('use_timestamps'),
                 'world_frame_id': 'world',
             }]),
    ])
