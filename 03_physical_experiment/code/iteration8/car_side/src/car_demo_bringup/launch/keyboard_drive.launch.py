"""keyboard_drive.launch.py — 地面站键盘遥控/调试节点(独立终端)

    ros2 launch car_demo_bringup keyboard_drive.launch.py \
        car_id:=6 [linear_level:=10.0] [angular_level:=1.0] [mirror_x:=1.0]

用法场景: 别的车只跑 car_side(或只跑 chassis_bridge)时,本机按键直驱该车,
用于调试串口/方向/运动;不带 agent、不带 Motive 也能让车动。

    car_id      : 目标车号;0 = 纯事件键模式(替代旧版 keyboard,按键全转发 /Car/key)
    mirror_*    : 实车方向与约定相反时翻符号(±1),不用改代码重编译

按键(键码与原版 keyboard.h 一致): 方向键开车、+/- 调速档、. / , 原地转、
空格清零本车、BACKSPACE 急停(全员,同时转发 /Car/key)、ENTER 转发使能事件。
松键 0.5 s 死手自动清零。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _setup(context):
    car_id = context.launch_configurations['car_id']
    linear_level = context.launch_configurations['linear_level']
    angular_level = context.launch_configurations['angular_level']
    mirror_x = context.launch_configurations['mirror_x']
    mirror_y = context.launch_configurations['mirror_y']

    # 独立终端跑 keyboard_drive(termios raw 需占用 stdin)
    inner = (
        f'ros2 run ground_station keyboard_drive --ros-args '
        f'-p car_id:={car_id} -p linear_level:={linear_level} '
        f'-p angular_level:={angular_level} -p mirror_x:={mirror_x} '
        f'-p mirror_y:={mirror_y}; '
        'echo "keyboard_drive 已退出"; read -p "按回车关闭本终端"'
    )
    return [
        ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-c', inner],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_id', default_value='0'),
        DeclareLaunchArgument('linear_level', default_value='10.0'),
        DeclareLaunchArgument('angular_level', default_value='1.0'),
        DeclareLaunchArgument('mirror_x', default_value='1.0'),
        DeclareLaunchArgument('mirror_y', default_value='1.0'),
        OpaqueFunction(function=_setup),
    ])
