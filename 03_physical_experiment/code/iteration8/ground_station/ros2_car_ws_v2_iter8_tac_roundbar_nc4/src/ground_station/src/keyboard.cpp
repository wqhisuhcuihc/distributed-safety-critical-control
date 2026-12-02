// ============================================================================
// keyboard.cpp — 键盘事件发布节点(ROS1 -> ROS2 移植)
//
// 源: pyytest_ground_ws/src/controller/src/keyboard.cpp(同款 keyboard.h 在
//     两个 ROS1 workspace 中多处复制)。把按下的键(仅已识别的)发到 /Car/key
//     (std_msgs/Char),节点内不做任何控制逻辑 —— 各消费端自行处理。
// 需要在一个独立终端里运行(termios raw 模式占用 stdin)。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/keyboard.h"

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <cstdio>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

// 原始模式: 退出前恢复终端(原版每次 Event 都 tcsetattr,此处额外保证退出干净)
struct TerminalGuard
{
  termios saved{};
  bool has = false;
  ~TerminalGuard()
  {
    if (has) tcsetattr(0, TCSANOW, &saved);
  }
};

// 修复(移植引入的隐患): poll 必须先有 raw 模式才能逐字节读到按键 —— KB.Event()
// 是"读到时才置 raw",而规范模式下无回车的按键(方向键 UP=ESC[A)凑不满一行,
// poll 永不触发 → 首键被吞。进循环前一次性置 raw,行为与原 ROS1 意图一致。
void setRawOnce()
{
  termios tio{};
  if (tcgetattr(0, &tio) != 0) return;
  tio.c_lflag &= ~(ICANON | ECHO);
  tio.c_cc[VEOL] = 1;
  tio.c_cc[VEOF] = 2;
  tcsetattr(0, TCSANOW, &tio);
}

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("keyboard");
  auto pub = node->create_publisher<std_msgs::msg::Char>("/Car/key", qosReliable(1));

  TerminalGuard guard;
  if (tcgetattr(0, &guard.saved) == 0) guard.has = true;
  setRawOnce();   // 必须先于 poll 置 raw(见函数注释)

  puts("  Enter   : RUN ");
  puts("BACKSPACE : STOP ");

  KB keyboard;
  pollfd pfd{0, POLLIN, 0};

  while (rclcpp::ok()) {
    int rc = poll(&pfd, 1, 100);          // 100 ms 轮询以便检查 rclcpp::ok()
    if (rc > 0 && (pfd.revents & POLLIN)) {
      char data = keyboard.Event();       // stdin 已有数据,不会阻塞
      if (keyboard.isOK) {
        std_msgs::msg::Char msg;
        msg.data = data;
        pub->publish(msg);
        keyboard.isOK = false;
      }
    }
    rclcpp::spin_some(node);
  }
  printf("Keyboard, exit.\n");
  rclcpp::shutdown();
  return 0;
}
