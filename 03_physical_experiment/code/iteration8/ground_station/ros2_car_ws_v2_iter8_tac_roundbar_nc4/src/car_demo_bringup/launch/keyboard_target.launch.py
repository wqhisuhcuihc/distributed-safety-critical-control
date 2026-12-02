"""keyboard_target.launch.py — 键盘定点闭环控制节点(独立终端)

    ros2 launch car_demo_bringup keyboard_target.launch.py \
        car_id:=17 pose_topic:=/Rigid_Body_99_087/pose_stamped  # 例子
        targets:='[1.0,1.0,-1.0,-1.0,-1.0,1.0,1.0,-1.0]'          # [上,下,左,右] 各 (x,y)

用法: 远端该车只跑 chassis_bridge + 本地(或别机)natnet_client 提供位姿时,
方向键 = 选世界系目标点, 节点闭环控制车到达后停稳(死区+驻留判定)。
坐标系: 世界 x = natnet x, 世界 y = -natnet z(见 frame_convention.hpp);
刚体安装朝向与车头不一致 -> heading_offset_deg:=180(等价老 correctpi3)。

按键: 方向键选点; SPACE 清除目标; R 状态; BACKSPACE 急停(全员); ENTER 使能事件。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration


def _setup(context):
    args = [
        f'car_id:={context.launch_configurations["car_id"]}',
        f'pose_topic:={context.launch_configurations["pose_topic"]}',
        f'targets:={context.launch_configurations["targets"]}',
        f'Kp_lin:={context.launch_configurations["Kp_lin"]}',
        f'vmax:={context.launch_configurations["vmax"]}',
        f'kp_yaw:={context.launch_configurations["kp_yaw"]}',
        f'tol:={context.launch_configurations["tol"]}',
        f'heading_offset_deg:={context.launch_configurations["heading_offset_deg"]}',
    ]
    inner = (
        'ros2 run ground_station keyboard_target --ros-args -p ' +
        ' -p '.join(args) + '; '
        'echo "keyboard_target 已退出"; read -p "按回车关闭本终端"'
    )
    return [
        ExecuteProcess(
            cmd=['gnome-terminal', '--', 'bash', '-c', inner],
            output='screen',
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('car_id', default_value='6'),
        # pose_topic 默认空 -> 自动 "/Rigid_Body_{id:03d}/pose_stamped"; 刚体名特殊必须显式传
        DeclareLaunchArgument('pose_topic', default_value=''),
        DeclareLaunchArgument('targets',
            default_value='[1.0,1.0,-1.0,-1.0,-1.0,1.0,1.0,-1.0]'),
        DeclareLaunchArgument('Kp_lin', default_value='0.8'),
        DeclareLaunchArgument('vmax', default_value='60.0'),
        DeclareLaunchArgument('kp_yaw', default_value='0.0'),
        DeclareLaunchArgument('tol', default_value='0.06'),
        DeclareLaunchArgument('heading_offset_deg', default_value='0.0'),
        OpaqueFunction(function=_setup),
    ])
