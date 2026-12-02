// ============================================================================
// keyboard_drive.cpp — 地面站键盘遥控/调试节点(新增,原 ROS1 无手动直驱功能)
//
// 用途: 别的车部署好小车端代码后,本机作地面站,用键盘远程调试单辆车。
//   远端该车只需运行 chassis_bridge(订阅 /car{id}_vsafe),桥初始即使能,
//   指令直接经串口帧到达 MCU —— 不需要 agent/主机/Motive 即可试车与标方向。
//
// 两种模式(参数 car_id 切换,键码与原版 keyboard.h 逐字一致):
//
//   * 直驱模式 car_id>0(调试新车默认):
//       方向键 UP/DOWN/LEFT/RIGHT → 发 /car{id}_vsafe(vx/vy,单位 cm/s,
//          体坐标系: +x 前进、+y 向左 —— 方向不对就改对应 mirror_* 参数);
//       数字键盘 + / - → 抬/降当前速度档位(linear_step,默认 10 cm/s);
//       . / ,          → 原地正/反转(angular.z = ±angular_level,MCU 单位未标定,
//                         先用小值试);空格 → 本车立刻清零;
//       ENTER          → 转发 /Car/key(全员使能事件,若远端同时跑着 agent 会响应);
//       BACKSPACE      → 本车清零 + 转发 /Car/key(全员急停,老版语义)。
//       松键死手保护: 500 ms 内无按键自动清零(老系统没有,新增的安全网)。
//       注意: 直驱模式下列车不要同时跑 car_agent —— agent 与直驱写同一 vsafe
//       话题会互相打架;直驱时远端只开桥。
//
//   * 事件键模式 car_id=0(纯老版键盘,替代旧 keyboard.cpp):
//       所有已识别按键(含方向键)原样转发到 /Car/key,由远端 agent / 地面主机
//       自行解释(UP=开始、ENTER=运行、BACKSPACE=停 —— 老版语义)。
//
// 启动: 需要独立终端(termios raw 占用 stdin),launch 用 gnome-terminal 拉起。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/keyboard.h"  // 键码与原版一致: 方向键 65-68、43/45、44/46、ENTER=10 等

#include <poll.h>
#include <termios.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <string>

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

// 循环开始前就把 stdin 置为 raw 模式(关键: KB.Event() 是"读到时才置 raw",
// 而 poll 在规范模式下要凑满一行才触发 —— 方向键等无回车的按键会被吞掉,
// 造成 poll/raw 互相等待。先置 raw 后每个字节立即可读。)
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
  auto node = std::make_shared<rclcpp::Node>("keyboard_drive");

  const int car_id = node->declare_parameter<int>("car_id", 0);          // 0=纯事件键模式
  const double linear_level_0 = node->declare_parameter<double>("linear_level", 10.0);  // cm/s
  const double linear_step = node->declare_parameter<double>("linear_step", 10.0);
  const double linear_max = node->declare_parameter<double>("linear_max", 100.0);
  const double angular_level = node->declare_parameter<double>("angular_level", 1.0);
  const double mirror_x = node->declare_parameter<double>("mirror_x", 1.0);  // 方向不对改符号
  const double mirror_y = node->declare_parameter<double>("mirror_y", 1.0);
  // 松键自动归零窗口。不能小于终端的按键重复延迟(X11 默认 500~660 ms): 按住方向键时
  // 靠"重复字符"续命, 若窗口比重复延迟短, 按住期间也会插进一帧零 —— 车会"走一下、顿一下",
  // 看起来就是"运动不稳、时快时慢"(2026-09-13 复查发现, 原默认 0.5 s 偏短)。取 1.0 s;
  // 桥本身还有 2 s watchdog 兜底, 所以放宽到 1 s 不降低安全性。
  const double deadman_s = node->declare_parameter<double>("deadman_s", 1.0);
  // 底盘两轴不正交补偿(度, 2026-09-13 新增): 某些车的 +vy 方向并不严格垂直于 +vx,
  // 而是偏向车头 skew_deg 度。此时按 ←/→ 车会走成斜线(前后方向串扰) —— 见 kb_car6.sh。
  // 给该车填实测值(用 tools/calib_analyze.py 读脉冲日志里的"相对 α 偏"偏离 90° 的量),
  // 节点即在横向指令里减去 tan(skew)·|vy| 的前向分量, 并按 1/cos(skew) 补回速度大小。
  // 0 = 不做补偿(底盘正交, 1~5 号车的值)。
  const double skew_deg = node->declare_parameter<double>("skew_deg", 0.0);

  auto pub_key = node->create_publisher<std_msgs::msg::Char>("/Car/key", qosReliable(1));
  auto pub_vsafe = (car_id > 0)
      ? node->create_publisher<geometry_msgs::msg::Twist>(
            "/car" + std::to_string(car_id) + "_vsafe", qosReliable(5))
      : nullptr;

  puts("====================================================");
  if (car_id > 0) {
    printf("直驱模式: 遥控车 %d  (/car%d_vsafe, 单位 cm/s)\n", car_id, car_id);
    puts("  方向键  : 前后左右(体坐标系, vx/vy)   . / , : 原地正反转");
    printf("  +/-    : 调速档(当前 %.0f cm/s, 步 %.0f)   空格: 本车清零\n",
           linear_level_0, linear_step);
    puts("  ENTER   : 全员使能事件(别与 agent 同开!)  BACKSPACE: 急停(全员)");
    printf("  松键 %.1f s 自动清零(死手保护) —— 长距离测试请**按住**方向键不放\n",
           deadman_s);
    if (std::fabs(skew_deg) > 0.01) {
      printf("  底盘不正交补偿: skew_deg=%.1f°(←/→ 会扣掉 %.3f×|vy| 的前向分量)\n",
             skew_deg, std::tan(skew_deg * M_PI / 180.0));
    }
  } else {
    puts("事件键模式(替代旧版 keyboard): 按键原样转发 /Car/key");
  }
  puts("  方向键键值: UP=65 DOWN=66 RIGHT=67 LEFT=68(方向键共 3 字节,取末字节)");
  puts("====================================================");

  // 参数(运行时可变)
  auto linear_level = linear_level_0;
  if (linear_level > linear_max) linear_level = linear_max;

  TerminalGuard guard;
  if (tcgetattr(0, &guard.saved) == 0) guard.has = true;
  setRawOnce();   // 必须先于 poll 置 raw(见函数注释)

  KB keyboard;
  pollfd pfd{0, POLLIN, 0};

  // 等车端订阅者匹配(2026-09-12 实测): 本节点是新起的 DDS participant, 与车上桥之间
  // 的 discovery 需要时间(实测 >2 s); 在这之前发布的指令会被静默丢弃 —— 现象是
  // "刚启动时按几下没反应, 再按才动"。这里最多等 15 s; 等待期间已置 raw 的按键会
  // 留在终端缓冲里, 之后照常处理。
  if (pub_vsafe) {
    const auto t_start = std::chrono::steady_clock::now();
    size_t nsub = 0;
    while (rclcpp::ok() && (nsub = pub_vsafe->get_subscription_count()) == 0) {
      rclcpp::spin_some(node);
      if (std::chrono::duration<double>(
              std::chrono::steady_clock::now() - t_start).count() > 15.0) break;
      std::this_thread::sleep_for(std::chrono::milliseconds(100));
    }
    if (nsub > 0) {
      printf("[已连上车端: /car%d_vsafe 匹配到 %zu 个订阅者, 可以按键了]\n",
             car_id, nsub);
    } else {
      printf("[警告] 15 s 内没匹配到 /car%d_vsafe 的车端订阅者 —— 车多半不会动"
             "(查: 车端桥是否在跑 / 网络 / ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET)\n",
             car_id);
    }
  }

  // 直驱状态
  double level = linear_level;
  double lx = 0.0, ly = 0.0, lw = 0.0;          // 当前指令(cm/s、角速度)
  bool driving = false;                          // 死手保护窗口内
  auto last_key = std::chrono::steady_clock::now();

  // 期望体速度(沿车头 lx、车头左方 ly)-> 实际下发的底盘指令(含镜像与不正交补偿)。
  // 底盘把指令 (a,b) 实际走成 a·x̂ + b·ŷ, 而 ŷ 偏车头 skew_deg 度
  // (即 ŷ = sinδ·x̂ + cosδ·n̂, n̂ = 车头左方)。要真正走出 (lx, ly), 需发
  //   a = lx − ly·tanδ,   b = ly / cosδ
  // skew_deg=0 时退化为 a=lx、b=ly(与老版本一致)。
  auto mix = [&](double dlx, double dly, double & ox, double & oy) {
    const double sk = skew_deg * M_PI / 180.0;
    const double by = dly * mirror_y;                     // 镜像底盘: 把"左"翻成 -vy
    ox = (dlx - by * std::tan(sk)) * mirror_x;            // 补偿项默认假定 mirror_x=+1
    oy = by / std::cos(sk);
  };

  auto pub_twist = [&, last_warn = std::chrono::steady_clock::now()]() mutable {
    if (pub_vsafe) {
      if (pub_vsafe->get_subscription_count() == 0) {   // 丢了就别让操作者猜
        const auto t_now = std::chrono::steady_clock::now();
        if (std::chrono::duration<double>(t_now - last_warn).count() > 1.0) {
          last_warn = t_now;
          puts("⚠ 车端没有订阅者, 该指令已丢(车不会动) —— 查车端桥/网络");
        }
      }
      double ox = 0.0, oy = 0.0;
      mix(lx, ly, ox, oy);
      geometry_msgs::msg::Twist t;
      t.linear.x = ox;
      t.linear.y = oy;
      t.angular.z = lw;
      pub_vsafe->publish(t);
    }
  };

  rclcpp::Rate rate(50);
  while (rclcpp::ok()) {
    int rc = poll(&pfd, 1, 50);                // 50 ms 轮询(检查 ok + 死手)
    if (rc > 0 && (pfd.revents & POLLIN)) {
      char data = keyboard.Event();            // stdin 已有数据,不会阻塞
      if (!keyboard.isOK) continue;            // 未识别键(含方向键前导 27/91)忽略
      keyboard.isOK = false;
      const int k = data;

      if (car_id > 0) {
        // ---- 直驱模式 ----
        switch (k) {
          case UP:    lx = level; ly = 0.0; lw = 0.0; break;
          case DOWN:  lx = -level; ly = 0.0; lw = 0.0; break;
          case LEFT:  lx = 0.0; ly = level; lw = 0.0; break;
          case RIGHT: lx = 0.0; ly = -level; lw = 0.0; break;
          case DOT:   lx = 0.0; ly = 0.0; lw = angular_level; break;   // . 正转
          case COMMA: lx = 0.0; ly = 0.0; lw = -angular_level; break;  // , 反转
          case PLUS:
            level += linear_step;
            if (level > linear_max) level = linear_max;
            printf("速度档 -> %.0f cm/s\n", level);
            break;
          case MINUS:
            level -= linear_step;
            if (level < 0.0) level = 0.0;
            printf("速度档 -> %.0f cm/s\n", level);
            break;
          case SPACEBAR:                        // 本车立刻清零
            lx = 0.0; ly = 0.0; lw = 0.0; driving = true;
            puts("[SPACE] 本车清零");
            break;
          case ENTER: {                         // 转发: 全员使能事件(谨慎)
            std_msgs::msg::Char m;
            m.data = static_cast<char>(ENTER);
            pub_key->publish(m);
            printf("ENTER -> /Car/key(使能事件, 车 %d)\n", car_id);
            break;
          }
          case BACKSPACE: {                     // 本车清零 + 全员急停
            lx = 0.0; ly = 0.0; lw = 0.0; driving = true;
            std_msgs::msg::Char m;
            m.data = static_cast<char>(BACKSPACE);
            pub_key->publish(m);
            printf("BACKSPACE -> 本车清零 + /Car/key(全员急停)\n");
            break;
          }
          case R: {
            double ox = 0.0, oy = 0.0;
            mix(lx, ly, ox, oy);
            printf("[R] 期望: x=%.1f y=%.1f w=%.1f | 实际下发(含镜像/不正交): x=%.2f y=%.2f | 档 %.0f cm/s\n",
                   lx, ly, lw, ox, oy, level);
            break;
          }
          default:
            continue;                           // 未映射键不发指令
        }
        if (k != PLUS && k != MINUS && k != ENTER && k != R) {
          driving = true;                       // 更新了运动指令,进入死手窗口
          last_key = std::chrono::steady_clock::now();
        }
        pub_twist();
      } else {
        // ---- 事件键模式: 老版键盘行为,原样转发 ----
        std_msgs::msg::Char m;
        m.data = static_cast<char>(k);
        pub_key->publish(m);
      }
    }

    // 死手保护: 直驱中且超时 -> 清零(每次只发一帧零,之后停止发布)
    if (car_id > 0 && driving) {
      const auto now = std::chrono::steady_clock::now();
      if (now - last_key > std::chrono::duration<double>(deadman_s)) {
        lx = 0.0; ly = 0.0; lw = 0.0;
        driving = false;
        pub_twist();
        if (deadman_s < 1.5) {          // 1.5 s 以上是操作者自己调大的, 就别再提醒
          printf("松键 %.1f s, 死手清零(若您此刻正按住方向键, 说明终端按键重复太慢 ——"
                 "重跑时加 -p deadman_s:=2.0)\n", deadman_s);
        } else {
          puts("松键, 死手清零");
        }
      } else {
        pub_twist();                            // 窗口内 50 Hz 持续发,喂饱远端 2 s watchdog
      }
    }

    rclcpp::spin_some(node);
    // Ctrl-C 时 rclcpp 的信号处理会 shutdown context,此后 rate.sleep() 抛
    // "context cannot be slept with because it's invalid" 并直接 abort
    // (2026-09-12 实测),捕获后跳出循环正常收尾
    try {
      rate.sleep();
    } catch (const std::exception &) {
      break;
    }
  }

  // 退出前最后一帧零(桥也有 2 s watchdog + 退出零帧兜底,双保险)
  lx = 0.0; ly = 0.0; lw = 0.0;
  try {
    pub_twist();               // 已 shutdown 时可能发不出去: 吞掉异常, 由桥 watchdog 兜底
  } catch (const std::exception &) {}
  puts("keyboard_drive, exit.");
  rclcpp::shutdown();
  return 0;
}
