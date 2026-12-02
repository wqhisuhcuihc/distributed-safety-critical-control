#!/bin/bash
# start_keyboard.sh — 只补一个键盘终端(演示栈已经在跑的时候用)
#
# 用法:  bash tools/start_keyboard.sh
#
# 为什么单独有它:
#   distributed_demo.launch.py 只在**启动那一次**弹一个键盘终端; 那个窗口一关
#   (或回车/Ctrl-C), keyboard 节点就退出了 —— 但 goal_host 与两个记录器还在跑、
#   数据还在写。此时**别重起整个演示栈**(记录器会把这一次的数据覆盖掉!),
#   用本脚本把键盘补回来就行, 接着按 ↑↓←→ / BACKSPACE。
#
# 与 launch 的关系: 本脚本发的命令与 distributed_demo.launch.py 里内嵌的那条逐字一致,
#   跑的是**原版工作区** install 里的 ground_station/keyboard(地面站两版代码相同,
#   车端才分新版/原版)。所以演示栈是从哪个工作区起的都不影响。
set -u
WS="$HOME/桌面/小车修改/ros2_car_ws_v2"

if [ ! -f "$WS/install/setup.bash" ]; then
  echo "  ✗ 找不到 $WS/install/setup.bash"; exit 1
fi
if pgrep -f "[g]round_station keyboard" >/dev/null 2>&1; then
  echo "  已经有一个 keyboard 在跑(终端可能还开着), 不重复启动。"
  exit 0
fi
if ! pgrep -f "[g]oal_hos[t]" >/dev/null 2>&1; then
  echo "  ⚠ 没看到 goal_host —— 演示栈似乎没在跑; 那请直接起整个演示栈, 而不是只补键盘。"
fi

setsid nohup gnome-terminal -- bash -c "source /opt/ros/jazzy/setup.bash && \
  export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET && \
  unset ROS_DOMAIN_ID && \
  source '$WS/install/setup.bash' && \
  echo '=== 分布式演示键盘(地面站, 六车) ===' && \
  echo '  ENTER/UP  : 使能六车(未使能前车不动)' && \
  echo '  ↑ ↓ ← →   : 切换目标组(上/下/左/右) —— 六车各驶向本组自己的点' && \
  echo '  BACKSPACE : 停(急停)' && \
  ros2 run ground_station keyboard; \
  echo 'keyboard 已退出'; read -p '按回车关闭本终端'" >/dev/null 2>&1 < /dev/null &

sleep 3
if pgrep -f "[g]round_station keyboard" >/dev/null 2>&1; then
  echo "  ✅ 键盘终端已弹出: 找屏幕上那个写着「=== 分布式演示键盘(地面站, 六车) ===」的窗口"
  echo "     在这个窗口里按 ENTER/↑ 使能、↑↓←→ 换组、BACKSPACE 急停(鼠标先点一下该窗口)"
else
  echo "  ⚠ 3 s 内没看到 keyboard 节点起来。检查: DISPLAY 是否指向当前图形会话、"
  echo "     gnome-terminal 是否能弹窗(可手动跑: gnome-terminal -- bash -c 'ros2 run ground_station keyboard')"
fi
