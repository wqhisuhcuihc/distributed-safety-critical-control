// ============================================================================
// keyboard_target.cpp — 地面站键盘定点闭环控制节点(新增,仿老 ROS1 键盘定点演示)
//
// 用途: 拿到 OptiTrack 实时位姿后,在 4 个预设目标点之间用键盘闭环遥控单辆车:
//       方向键 = 选目标点(世界系坐标),节点订阅该车位姿,跑闭环位置控制
//       (世界误差 -> 车体系速度指令,老 car 算法同构的 P 控制),发 /car{id}_vsafe。
//       远端该车只运行 chassis_bridge 即可(桥把 vsafe 经串口帧送到 MCU)。
//
// 坐标系(与 frame_convention / natnet_pose_math 一致,唯一出处见
//   car_demo_common 头文件注释): 位姿话题是 natnet 原始坐标,
//   世界 x = pose.x, 世界 y = -pose.z, 航向 yaw = atan2(2(qw*qy+qz*qx), 1-2(qx^2+qy^2))。
//   "heading_offset_deg" 参数处理刚体安装朝向与车头不一致(差 180° 就填 180,等价老 correctpi3)。
//
// 参数:
//   car_id           目标车号(决定 /car{id}_vsafe;默认 pose_topic 由车号推导)
//   pose_topic       该车位姿话题(默认 "/Rigid_Body_{car_id:03d}/pose_stamped")
//   targets          8 个 double:[up_x,up_y, down_x,down_y, left_x,left_y, right_x,right_y](米)
//   Kp_lin           线性 P 增益 [1/s],默认 0.8(=1 m 误差给 0.8 m/s)
//   vmax             线性限速 cm/s(默认 60,与旧 Limit_velocity 0.6 m/s 一致)
//   kp_yaw           角向 P 增益(0=不转,保持当前朝向纯平移;>0 时转向前进方向,
//                    MCU 单位未标定,先小值试)
//   tol              到位死区(米)
//   hold_s           连续进入死区多久算到位(停)
//   heading_offset_deg  yaw 补偿(度)
//
// 按键: 方向键选点;空格=清除目标并清零;R=打印状态;BACKSPACE=急停(清零+全员 /Car/key);
//       ENTER=转发使能事件。无目标/无位姿/已到位时自动发零(桥 2 s watchdog 双保险)。
// 启动: 独立终端(termios raw),launch 用 gnome-terminal 拉起。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/keyboard.h"  // 键码与原版一致: 方向键 65-68 等

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>
#include <vector>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

struct TerminalGuard
{
  termios saved{};
  bool has = false;
  ~TerminalGuard()
  {
    if (has) tcsetattr(0, TCSANOW, &saved);
  }
};

// 进循环前一次性置 raw(与 keyboard_drive 相同的移植修复,见其文件头注释)
void setRawOnce()
{
  termios tio{};
  if (tcgetattr(0, &tio) != 0) return;
  tio.c_lflag &= ~(ICANON | ECHO);
  tio.c_cc[VEOL] = 1;
  tio.c_cc[VEOF] = 2;
  tcsetattr(0, TCSANOW, &tio);
}

// 角度差归一到 (-pi, pi]
double wrapAngle(double a)
{
  while (a > M_PI) a -= 2.0 * M_PI;
  while (a <= -M_PI) a += 2.0 * M_PI;
  return a;
}

}  // namespace

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<rclcpp::Node>("keyboard_target");

  const int car_id = node->declare_parameter<int>("car_id", 6);
  const std::string pose_topic =
      node->declare_parameter<std::string>("pose_topic", "");
  const auto target_xy =
      node->declare_parameter<std::vector<double>>("targets",
          std::vector<double>{1.0, 1.0, -1.0, -1.0, -1.0, 1.0, 1.0, -1.0});
  const double kp_lin = node->declare_parameter<double>("Kp_lin", 0.8);
  const double vmax = node->declare_parameter<double>("vmax", 60.0);     // cm/s
  const double kp_yaw = node->declare_parameter<double>("kp_yaw", 0.0);  // 0=不转
  const double tol = node->declare_parameter<double>("tol", 0.06);       // m
  const double hold_s = node->declare_parameter<double>("hold_s", 0.4);
  const double heading_offset_deg =
      node->declare_parameter<double>("heading_offset_deg", 0.0);

  const std::string sub_topic = pose_topic.empty()
      ? "/Rigid_Body_" + std::to_string(car_id) + "_pose_stamped"
      : pose_topic;
  // 注意: 空串推导只处理标准名 "Rigid Body {id:03d}"(空格转下划线);名字不同必须显式传 pose_topic

  auto pub_vsafe = node->create_publisher<geometry_msgs::msg::Twist>(
      "/car" + std::to_string(car_id) + "_vsafe", qosReliable(5));
  auto pub_key = node->create_publisher<std_msgs::msg::Char>("/Car/key", qosReliable(1));

  // ---- 状态 ----
  bool has_pose = false;
  double px = 0.0, py = 0.0, yaw = 0.0;       // 世界系位姿 + 航向
  auto last_pose = std::chrono::steady_clock::now();

  auto sub_pose = node->create_subscription<geometry_msgs::msg::PoseStamped>(
      sub_topic, qosReliable(2),
      [&](const geometry_msgs::msg::PoseStamped::SharedPtr m) {
        const auto& p = m->pose.position;
        const auto& q = m->pose.orientation;
        px = p.x;                       // 世界 x = natnet x(唯一出处 car_demo_common)
        py = -p.z;                      // 世界 y = -natnet z
        yaw = std::atan2(2.0 * (q.w * q.y + q.z * q.x),
                         1.0 - 2.0 * (q.x * q.x + q.y * q.y));
        has_pose = true;
        last_pose = std::chrono::steady_clock::now();
      });

  // 4 个目标点 [上, 下, 左, 右] 的 (x, y);越界/长度不足按 0 补
  auto pt = [&](int i) -> std::pair<double, double> {
    const double x = (i * 2 < static_cast<int>(target_xy.size())) ? target_xy[i * 2] : 0.0;
    const double y = (i * 2 + 1 < static_cast<int>(target_xy.size())) ? target_xy[i * 2 + 1] : 0.0;
    return {x, y};
  };

  puts("====================================================");
  printf("定点闭环: 遥控车 %d  位姿话题: %s\n", car_id, sub_topic.c_str());
  const auto t_up = pt(0), t_down = pt(1), t_left = pt(2), t_right = pt(3);
  printf("  UP=(%5.2f,%5.2f)  DOWN=(%5.2f,%5.2f)\n", t_up.first, t_up.second,
         t_down.first, t_down.second);
  printf("  LEFT=(%5.2f,%5.2f)  RIGHT=(%5.2f,%5.2f)  (米, 世界系)\n",
         t_left.first, t_left.second, t_right.first, t_right.second);
  printf("  控制: P=%g 1/s, 限速 %.0f cm/s, 死区 %.2f m; 朝向补偿 %.0f 度\n",
         kp_lin, vmax, tol, heading_offset_deg);
  puts("  方向键=选目标点并闭环行驶; 空格=清除目标停车; R=打印状态");
  puts("  ENTER=转发使能事件; BACKSPACE=急停(清零 + 全员 /Car/key)");
  puts("  松键不需要按住: 目标点自动行驶, 到点自动停(死区内持续 hold 后停)");
  puts("====================================================");

  TerminalGuard guard;
  if (tcgetattr(0, &guard.saved) == 0) guard.has = true;
  setRawOnce();

  KB keyboard;
  pollfd pfd{0, POLLIN, 0};

  bool target_set = false;                // 当前是否有目标
  double tx = 0.0, ty = 0.0;              // 目标(世界系,米)
  double cmd_x = 0.0, cmd_y = 0.0, cmd_w = 0.0;  // 车体系 cm/s + 角速度
  bool arrived = false;
  auto arrive_since = std::chrono::steady_clock::now();

  auto publish_zero = [&]() {
    geometry_msgs::msg::Twist t;
    t.linear.x = 0.0; t.linear.y = 0.0; t.angular.z = 0.0;
    pub_vsafe->publish(t);
  };

  auto print_state = [&]() {
    printf("[R] 位姿: (%.2f, %.2f) yaw %.1f deg %s | 目标: %s (%.2f, %.2f) | 误差: %.2f m\n",
           px, py, yaw * 180.0 / M_PI, has_pose ? "" : "(无位姿!)",
           target_set ? "有" : "无", tx, ty,
           target_set ? std::hypot(tx - px, ty - py) : 0.0);
  };

  // ---- 控制循环: 50 Hz,spin_some + tick 交错(与 agent 同构)----
  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    // 1) 键盘事件
    int rc = poll(&pfd, 1, 20);
    if (rc > 0 && (pfd.revents & POLLIN)) {
      char data = keyboard.Event();
      if (!keyboard.isOK) continue;
      keyboard.isOK = false;
      const int k = data;
      switch (k) {
        case UP:   tx = t_up.first;    ty = t_up.second;    break;
        case DOWN: tx = t_down.first;  ty = t_down.second;  break;
        case LEFT: tx = t_left.first;  ty = t_left.second;  break;
        case RIGHT:tx = t_right.first; ty = t_right.second; break;
        case SPACEBAR:
          target_set = false; arrived = false;
          puts("[SPACE] 目标清除, 停车");
          break;
        case ENTER: {
          std_msgs::msg::Char m;
          m.data = static_cast<char>(ENTER);
          pub_key->publish(m);
          printf("ENTER -> /Car/key(使能事件)\n");
          continue;                       // 不改变运动状态
        }
        case BACKSPACE: {
          target_set = false; arrived = false;
          publish_zero();
          std_msgs::msg::Char m;
          m.data = static_cast<char>(BACKSPACE);
          pub_key->publish(m);
          puts("BACKSPACE -> 清零 + /Car/key(全员急停)");
          break;
        }
        case R:
          print_state();
          continue;
        default:
          continue;                       // 未映射键忽略
      }
      if (k == UP || k == DOWN || k == LEFT || k == RIGHT) {
        target_set = true;
        arrived = false;
        printf("目标点 -> (%.2f, %.2f)  误差 %.2f m\n", tx, ty,
               has_pose ? std::hypot(tx - px, ty - py) : 0.0);
      }
    }

    // 2) 控制律(仅当有目标 + 位姿新鲜时)
    const auto now = std::chrono::steady_clock::now();
    const bool pose_fresh = has_pose &&
        (now - last_pose) < std::chrono::duration<double>(0.5);
    if (target_set && pose_fresh) {
      const double ex = tx - px, ey = ty - py;
      const double dist = std::hypot(ex, ey);

      if (!arrived && dist < tol) {
        if (arrive_since.time_since_epoch().count() == 0) arrive_since = now;
        if ((now - arrive_since) > std::chrono::duration<double>(hold_s)) {
          arrived = true;
          target_set = false;
          publish_zero();
          printf(">> 到位 (%.2f, %.2f), 停车(误差 %.0f mm)\n", tx, ty, dist * 1000.0);
        }
      } else if (!arrived) {
        arrive_since = {};          // 出了死区, 重新计时
      }

      if (target_set) {
        // 世界系期望速度: 纯 P, 整体限幅(误差小自然减速), 单位先按 米/秒
        double vwx = std::clamp(kp_lin * ex, -(vmax / 100.0), vmax / 100.0);
        double vwy = std::clamp(kp_lin * ey, -(vmax / 100.0), vmax / 100.0);

        const double ya = yaw + heading_offset_deg * M_PI / 180.0;
        const double c = std::cos(ya), s = std::sin(ya);
        // 世界 -> 车体系(旋转 -ya): 车体系 +x = 车头
        cmd_x = (c * vwx + s * vwy) * 100.0;   // cm/s
        cmd_y = (-s * vwx + c * vwy) * 100.0;
        cmd_w = 0.0;
        if (kp_yaw > 0.0) {                    // 可选: 转向目标方向(角度闭环)
          const double head_des = std::atan2(ey, ex);
          cmd_w = kp_yaw * wrapAngle(head_des - ya);
        }
        geometry_msgs::msg::Twist t;
        t.linear.x = cmd_x; t.linear.y = cmd_y; t.angular.z = cmd_w;
        pub_vsafe->publish(t);
      }
    } else {
      // 无目标 / 位姿丢失 / 已到位: 持续发零(喂桥 watchdog, 防滞留)
      static bool was_busy = false;
      if (target_set || was_busy) {
        publish_zero();
        was_busy = false;
      }
      if (target_set && !pose_fresh && has_pose) {
        printf("[!] 位姿超时(0.5 s 无新帧, 可能遮挡), 已停车\n");
        target_set = false;
        publish_zero();
      }
    }

    rclcpp::spin_some(node);
    // Ctrl-C 后 context 失效, rate.sleep() 会抛异常并 abort(同 keyboard_drive)
    try {
      rate.sleep();
    } catch (const std::exception &) {
      break;
    }
  }

  try {
    publish_zero();            // 已 shutdown 时可能发不出去: 吞掉异常, 由桥 watchdog 兜底
  } catch (const std::exception &) {}
  puts("keyboard_target, exit.");
  rclcpp::shutdown();
  return 0;
}
