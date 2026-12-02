// ============================================================================
// chassis_bridge.cpp — 下位机(MCU)串口发送桥(ROS1 -> ROS2 移植)
//
// 源: pyytest_ws5/src/example_package/src/serial.cpp(TX-only,50 Hz 无条件发送)
// 帧格式逐字节一致(serial.cpp L41-71):
//   0xAB 0xB1 | float32 LE vx, vy, vw | checksum = Σ12字节payload % 256 | 0xB2 0xDC
//   共 17 字节;vx/vy 单位 cm/s(= agent 的 100*u),vw 为航向修正量(agent 的 150*(0-yaw))。
// 门控与 serial.cpp 相同:
//   订阅 /car{id}_vsafe 仅在使能时更新 cmd;初始使能(serial.cpp:11 kb_rev_flag=true,
//   真正的启停闸在 agent —— 禁用时 agent 持续发布零 Twist);
//   ENTER -> 使能;BACKSPACE -> 禁用并清零 cmd(serial.cpp:22-29)。
// 新增改进(原版没有,注释标注):
//   * watchdog_timeout(默认 2 s): 超过该时长未收到新 vsafe 则清零,
//     防止 agent 进程死亡后最后一条指令滞留在线;
//   * zero_on_shutdown(默认 true): 退出前补发一帧零。
// 实现: C++ POSIX termios(原版依赖 ROS1 版 wjwwood serial 库,此处 TX-only 无需外部依赖)。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/char.hpp>

#include <fcntl.h>
#include <termios.h>
#include <unistd.h>

#include <cstdint>
#include <cstring>
#include <string>
#include <vector>

namespace {

constexpr int kKeyEnter = 10;
constexpr int kKeyBackspace = 127;

// 帧头尾(serial.cpp:42-43)
constexpr uint8_t kHead[2] = {0xAB, 0xB1};
constexpr uint8_t kEnd[2] = {0xB2, 0xDC};
constexpr size_t kFrameLen = 17;  // 头2 + payload12 + 校验1 + 尾2

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

// 打开串口并按 8N1/baud 配置;tcsetattr 失败仅告警不退出(便于用 /dev/null 等测试)
// 返回 fd,-1 表示失败
int openSerial(const std::string& port, int baud)
{
  int fd = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) return -1;

  termios tio{};
  if (tcgetattr(fd, &tio) != 0) {
    ::close(fd);
    return -1;
  }
  speed_t speed = B115200;
  switch (baud) {
    case 9600: speed = B9600; break;
    case 19200: speed = B19200; break;
    case 38400: speed = B38400; break;
    case 57600: speed = B57600; break;
    case 115200: speed = B115200; break;
    case 230400: speed = B230400; break;
    case 460800: speed = B460800; break;
    case 921600: speed = B921600; break;
    default: break;  // 未知波特率按 115200
  }
  cfsetispeed(&tio, speed);
  cfsetospeed(&tio, speed);
  cfmakeraw(&tio);
  tio.c_cflag |= (CLOCAL | CREAD);
  tio.c_cflag &= ~(CSTOPB | PARENB);
  tio.c_cflag |= CS8;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;
  if (tcsetattr(fd, TCSANOW, &tio) != 0) {
    // 不退出: /dev/null 等伪设备允许写入即可
  }
  return fd;
}

}  // namespace

struct BoardCmd  // 对应 serial.cpp:13-17
{
  float vx;
  float vy;
  float vw;
};

class ChassisBridge : public rclcpp::Node
{
public:
  ChassisBridge() : Node("chassis_bridge")
  {
    int car_id = this->declare_parameter<int>("car_id", 2);
    port_ = this->declare_parameter<std::string>("port", "/dev/ttyUSB0");
    baud_ = this->declare_parameter<int>("baud", 115200);
    rate_hz_ = this->declare_parameter<double>("rate", 50.0);
    watchdog_timeout_ = this->declare_parameter<double>("watchdog_timeout", 2.0);  // 新增
    zero_on_shutdown_ = this->declare_parameter<bool>("zero_on_shutdown", true);   // 新增

    std::string vsafe_topic = "/car" + std::to_string(car_id) + "_vsafe";
    vsafe_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
      vsafe_topic, qosReliable(5),
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) { velocityCb(msg); });
    key_sub_ = this->create_subscription<std_msgs::msg::Char>(
      "/Car/key", qosReliable(1),
      [this](const std_msgs::msg::Char::SharedPtr msg) { keyCb(msg); });

    RCLCPP_INFO(this->get_logger(), "Chassis bridge for car %d: %s @ %d baud, %g Hz",
                car_id, port_.c_str(), baud_, rate_hz_);
  }

  int run()
  {
    fd_ = openSerial(port_, baud_);
    if (fd_ < 0) {
      RCLCPP_ERROR(this->get_logger(), "无法打开串口 %s(检查设备/权限);节点退出",
                   port_.c_str());
      return -1;
    }
    RCLCPP_INFO(this->get_logger(), "Serial port %s opened", port_.c_str());

    last_update_ = this->now();

    rclcpp::Rate rate(rate_hz_);
    while (rclcpp::ok()) {
      rclcpp::spin_some(this->shared_from_this());

      // 新增 watchdog: 长时间无新指令 -> 清零(防 agent 死亡后旧指令滞留)
      if (watchdog_timeout_ > 0.0 &&
          (this->now() - last_update_).seconds() > watchdog_timeout_) {
        cmd_ = {0.0f, 0.0f, 0.0f};
      }
      if (!transmit(cmd_)) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
                             "[CarBoard] Error in transmit.");
      }
      rate.sleep();
    }
    if (zero_on_shutdown_) {   // 新增: 退出前补一帧零
      transmit({0.0f, 0.0f, 0.0f});
      usleep(50000);
    }
    ::close(fd_);
    fd_ = -1;
    return 0;
  }

private:
  void velocityCb(const geometry_msgs::msg::Twist::SharedPtr msg)
  {
    if (!kb_rev_flag_) return;   // serial.cpp:31-38
    cmd_.vx = msg->linear.x;
    cmd_.vy = msg->linear.y;
    cmd_.vw = msg->angular.z;
    last_update_ = this->now();
  }

  void keyCb(const std_msgs::msg::Char::SharedPtr msg)  // serial.cpp:22-29
  {
    if (msg->data == kKeyEnter) {
      kb_rev_flag_ = true;
    } else if (msg->data == kKeyBackspace) {
      kb_rev_flag_ = false;
      cmd_ = {0.0f, 0.0f, 0.0f};
    }
  }

  bool transmit(const BoardCmd& cmd)
  {
    // 对应 serial.cpp L41-71,逐字节一致
    uint8_t binary_data[12];
    std::memcpy(&binary_data[0], &cmd.vx, sizeof(float));  // 小端 IEEE754(x86/ARM 原生)
    std::memcpy(&binary_data[4], &cmd.vy, sizeof(float));
    std::memcpy(&binary_data[8], &cmd.vw, sizeof(float));

    uint8_t checksum = 0;
    for (size_t i = 0; i < sizeof(binary_data); ++i) checksum += binary_data[i];
    checksum %= 256;

    std::vector<uint8_t> packet;
    packet.reserve(kFrameLen);
    packet.insert(packet.end(), kHead, kHead + 2);
    packet.insert(packet.end(), binary_data, binary_data + 12);
    packet.push_back(checksum);
    packet.insert(packet.end(), kEnd, kEnd + 2);

    ssize_t n = ::write(fd_, packet.data(), packet.size());
    return n == static_cast<ssize_t>(packet.size());
  }

  // ---------- 状态(对应 serial.cpp 全局) ----------
  bool kb_rev_flag_ = true;                 // serial.cpp:11(初始使能)
  BoardCmd cmd_ = {0.0f, 0.0f, 0.0f};       // 最新指令(回调线程与发送循环同线程,无需锁)
  rclcpp::Time last_update_;

  // ---------- 参数 ----------
  std::string port_;
  int baud_ = 115200;
  double rate_hz_ = 50.0;
  double watchdog_timeout_ = 2.0;
  bool zero_on_shutdown_ = true;

  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr vsafe_sub_;
  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr key_sub_;

  int fd_ = -1;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ChassisBridge>();
  int rc = node->run();
  rclcpp::shutdown();
  return rc;
}
