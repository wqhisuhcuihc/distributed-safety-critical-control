// ============================================================================
// goal_host.cpp - target and experiment-parameter publisher
//
// Formal configuration:
//   N=6, Nc=3, D0=0.60 m, D=0.76 m, R=0.80 m
//   alpha=0.285, v_breve=0.07 m/s, v_bar=0.073 m/s
//   e_bar=0.003, M=8 updates
//
// The node publishes four target formations through /Target_pose. The same
// PoseArray carries the scalar experiment parameters in the reserved pose
// fields. Agents latch these parameters from the first message after startup,
// so the agents must be restarted whenever the parameters change.
//
// Keyboard mapping:
//   UP/DOWN/LEFT/RIGHT  select target formation
//   ENTER                enable agents
//   BACKSPACE            stop all robots
//
// Compatibility token:
//   --nc4 is the launcher name of this workspace. It does not set Nc.
// ============================================================================
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/frame_convention.hpp"
#include "car_demo_common/keyboard.h"  // 键值常量: UP/DOWN/LEFT/RIGHT

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdio>
#include <string>
#include <vector>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

// 组号 0..3 对应键 ↑, ↓, ←, →
const char* kGroupKeyName[4] = {"UP(上)", "DOWN(下)", "LEFT(左)", "RIGHT(右)"};

// ---- 4 组目标 × 6 车 × (x, y),世界系绝对坐标(米; x=东、y=北) ----
// 组内顺序: car1x car1y car2x car2y ... car6x car6y(每组 12 个数)。
// ⚠ 数值由用户给定,其中若干"不对称"是刻意为之,勿擅自改成对称。
constexpr int kDefCars = 6;    // 默认参与车数(也是 n_agents_max_ 之内的常用值)
constexpr int kDefGroups = 4;  // 固定 4 组,对应四个方向键
// 2026-09-13 用户两次修订(按叙述顺序依次施加):
//   ① car5 的"下"组笔误: (-1.5, 1.7) -> (-1.5, -1.7);
//   ② 用户发现原表把 x/y 轴弄反了, 全部四组、六车的 (x, y) 一律对换成 (y, x)。
// 组内顺序仍是 car1x car1y car2x car2y ... car6x car6y。
// 2026-09-15 修订(用户要求, 缩小场地): 全部坐标 ×0.8 后四舍五入到 0.1 m。
//   用户系 (x, y)(上/下/左/右, 顺序 car1..car6):
//     上  (-0.1,2.0) (0.1,-2.0) (-1.6,1.4) (1.2,1.7) (1.6,-1.4) (-1.2,-1.7)
//     下  (-0.1,-2.0) (0.1,2.0) (1.2,1.4) (-1.6,1.7) (-1.2,-1.4) (1.6,-1.7)
// 2026-09-15 晚 修订(用户新表): **只有左/右两组**换成下面这次用户给的坐标
//   (用户给的已是 0.1 精度的场地坐标, 直接采用, **不再做 ×0.8**); 上/下两组不变。
//     左  (1.0,1.4) (-0.1,0.4) (-0.1,2.0) (-1.0,-1.4) (0.1,-0.4) (0.1,-2.0)
//     右  (-1.0,1.4) (-0.1,-2.0) (-0.1,-0.4) (1.0,-1.4) (0.1,2.0) (0.1,0.4)
//   2026-09-15 第三次修订: 左/右的 car1、car4 再挪 0.2(用户系 x 1.2->1.0)。
//   下面表里存的是对换后的 (y, x)(与 ①② 同一约定)。
// ★ 2026-09-19 用户新表(换小车位置): **这次给的数就是下面这一列的坐标系**(即 (x, y) 世界系,
//   与 09-15 那次的"用户系"相反)⇒ **不再做对换、不再做 ×0.8, 照抄**。判据: 新给的 48 个数里
//   46 个与当时表里逐字相同(上/左 两组整行相同), 只有两处动过 ——
//     下 car2 (2.00, 0.10) -> **(1.95, 0.10)**   右 car5 (2.00, 0.10) -> **(2.00, 0.40)**
//   ⚠ 若日后发现该按"用户系"理解(即还要对换), 那整张表都要转置 —— 见 git 外的本注释即可回溯。
//     用户新表原文(上/下/左/右, 顺序 car1..car6):
//       上  (2.00,-0.10) (-2.00,0.10) (1.40,-1.60) (1.70,1.20) (-1.40,1.60) (-1.70,-1.20)
//       下  (-2.00,-0.10) (1.95,0.10) (1.40,1.20) (1.70,-1.60) (-1.40,-1.20) (-1.70,1.60)
//       左  (1.40,1.00) (0.40,-0.10) (2.00,-0.10) (-1.40,-1.00) (-0.40,0.10) (-2.00,0.10)
//       右  (1.40,-1.00) (-2.00,-0.10) (-0.40,-0.10) (-1.40,1.00) (2.00,0.40) (0.40,0.10)
// ★ 2026-09-20 用户再改两处(仍按 (x, y) 世界系, 不对换; 只有 car3 的第二个数动了 0.05):
//     上 car3 (1.40, -1.60) -> **(1.40, -1.55)**     下 car3 (1.40, 1.20) -> **(1.40, 1.25)**
//     (当时与 `ros2_car_ws_v2_iter8_tac_roundbar` 逐字相同; **本副本已换成下面的 11-11 新表**,
//      与 iter7/iter8/iter9 三个 roundbar 档现在**共用同一张表**。)
// ★★★ 2026-11-11 用户新表(参数组②, 与程序一逐字相同): 仍按 **(x, y) 世界系, 照抄不对换**。
//     用户给的是两张"起点/终点"表, 合计 8 行数据; 按用户说明**每两行 = 一套构型**:
//       上 = 表1 起点 x/y  下 = 表1 终点 x/y  左 = 表2 起点 x/y  右 = 表2 终点 x/y。
//     与 11-10 表相比只是小幅微调(car2/car3/car4/car5/car6 各动 0.1 左右):
//       上  (-2.0,-0.1) ( 2.0, 0.1) ( 1.4, 1.3) ( 1.8,-1.7) (-1.4,-1.2) (-1.8, 1.6)
//     11-11 晚按用户要求再调两处: 上 car2 (2.1,0.1)->(2.0,0.1)、上 car4 (1.8,-1.6)->(1.8,-1.7)。
//       下  ( 2.1,-0.1) (-2.1, 0.1) ( 1.5,-1.7) ( 1.8, 1.3) (-1.5, 1.7) (-1.8,-1.3)
//       左  ( 1.4, 1.0) ( 0.5,-0.1) ( 2.1,-0.1) (-1.4,-1.0) (-0.4, 0.1) (-2.1, 0.1)
//       右  ( 1.5,-1.1) (-2.1,-0.1) (-0.4,-0.1) (-1.5, 1.1) ( 2.1, 0.4)  ( 0.4, 0.1)
//     ⚠ 这套表同时定义"初始位置"和"目标位置": 现场先把六车摆到某一组, 再按键走向另一组
//       (标准连跑: 上→下 / 右→左 / 左→右, 见 tools/auto_*.sh 的 --then 用法)。
//     ★ 初始条件校核(论文: 两两初始间距 ≥ D_0 + 2√n v̄ Δt, n=2, v̄=0.073, Δt≤0.1 ⇒ 0.6206 m):
//       四组内两两最小间距 = 上 1.253 / 下 1.432 / 左 0.922 / 右 0.825 m ⇒ 全部满足。
const double kDefaultGoals[kDefGroups][2 * kDefCars] = {
    /* 上 */ { -2.0, -0.1,    2.0,  0.1,    1.4,  1.3,    1.8, -1.7,   -1.4, -1.2,   -1.8,  1.6},
    /* 下 */ {  2.1, -0.1,   -2.1,  0.1,    1.5, -1.7,    1.8,  1.3,   -1.5,  1.7,   -1.8, -1.3},
    /* 左 */ {  1.4,  1.0,    0.5, -0.1,    2.1, -0.1,   -1.4, -1.0,   -0.4,  0.1,   -2.1,  0.1},
    /* 右 */ {  1.5, -1.1,   -2.1, -0.1,   -0.4, -0.1,   -1.5,  1.1,    2.1,  0.4,    0.4,  0.1},
};

}  // namespace

class GoalHost : public rclcpp::Node
{
public:
  GoalHost() : Node("goal_host")
  {
    // ---- 参与车数 ----
    // 只在地面端设一次;车端 car_agent 从 poses[0].position.z 读它(car_agent.cpp:354),
    // 所以这一个参数就是"本次演示几辆车"的唯一开关。
    N_ = this->declare_parameter<int>("n_cars", kDefCars);
    if (N_ < 1 || N_ > 8) {   // 8 = 车端 n_agents_max_ 默认上限
      RCLCPP_WARN(this->get_logger(), "n_cars=%d 超出 [1,8],改用默认 %d", N_, kDefCars);
      N_ = kDefCars;
    }

    // ---- 实验参数(默认与 controller_host/ground.cpp 一致; 2026-11-11 参数组②, 沿用第九批值) ----
    lambda_default_ = this->declare_parameter<double>("lambda_default", 0.0);
    tau_lambda_ = this->declare_parameter<double>("tau_lambda", 0.4);       // 步长 0.6 -> 0.4
    // ★ 2026-11-11 参数组②: Ds 0.76 + wifi 0.04 ⇒ 互动半径 R = Ds + wifi = **0.80**(论文 R)
    Ds_ = this->declare_parameter<double>("Ds", 0.76);
    wifi_distance_ = this->declare_parameter<double>("wifi_distance", 0.04);
    //   判据是 dist-Ds>此值 ⇒ 实际互动半径 = Ds+此值 = 0.76+0.04 = 0.80(论文 R=0.80)
    //   ★ 本批 R(0.80) > Ds(0.76), 该 Wi-Fi 余量为**正**(+0.04): 刚进互动半径时避碰阈值
    //     还没被违反, α(D-d) 从 0 平滑长起来 = 0.285x(0.76-d)。
    t_cal_ = this->declare_parameter<double>("t_cal", 0.20);
    // ★ 2026-11-11 参数组②: alpha = K_a = K_b = 0.285(K_b 无协议槽, 由车端 ~/kb_override.txt 钉同一个值)
    K_a_ = this->declare_parameter<double>("K_a", 0.285);
    // 论文 M=8：每轮执行 8 次对偶更新。
    max_iter_ = this->declare_parameter<int>("Maxiter", 8);
    // v_breve 限制 QP 速度盒；v_bar 限制标称控制器的圆盘速度。
    limit_velocity_ = this->declare_parameter<double>("Limit_velocity", 0.07);
    v_bar_ = this->declare_parameter<double>("v_bar", 0.073);

    // ---- 目标组(扁平: 每组 2*N_ 个数,组内 car1x car1y ... carN x carN y) ----
    // 顺序: 上、下、左、右(用户定义,世界系绝对坐标; 2026-09-13 已 x/y 对换,见 kDefaultGoals 注释)
    const std::size_t stride = static_cast<std::size_t>(2 * N_);
    std::vector<double> def;
    def.reserve(stride * kDefGroups);
    for (int g = 0; g < kDefGroups; ++g) {
      for (int i = 0; i < N_; ++i) {
        const int src = std::min(i, kDefCars - 1);   // n_cars≠6 时按车号顺序取默认坐标
        def.push_back(kDefaultGoals[g][2 * src]);
        def.push_back(kDefaultGoals[g][2 * src + 1]);
      }
    }
    if (N_ != kDefCars) {
      RCLCPP_WARN(this->get_logger(),
                  "n_cars=%d 与内置目标表的 %d 车不一致: 已按车号顺序截取/重复默认坐标;"
                  " 建议显式传 goal_groups(每组 %zu 个数)", N_, kDefCars, stride);
    }

    std::vector<double> v =
        this->declare_parameter<std::vector<double>>("goal_groups", def);
    // ⚠ 步长必须随车数走(2*N_),不能写死 4。旧代码用 "% 4" + "/4" 会把六车的 48 个数
    //   判为合法,再切成 12 组 × 2 车 —— 每辆车跟踪的都是别人家的坐标,且不报任何错。
    if (v.size() != stride * static_cast<std::size_t>(kDefGroups)) {
      RCLCPP_WARN(this->get_logger(),
                  "goal_groups 长度 %zu 非法: 应为 4 组 × %d 车 × 2 坐标 = %zu 个数"
                  "(每组 car1x car1y ... car%dx car%dy),已回退默认表",
                  v.size(), N_, stride * static_cast<std::size_t>(kDefGroups), N_, N_);
      v = def;
    }
    groups_.resize(kDefGroups);
    for (std::size_t g = 0; g < static_cast<std::size_t>(kDefGroups); ++g) {
      groups_[g].assign(v.begin() + g * stride, v.begin() + (g + 1) * stride);
    }

    key_sub_ = this->create_subscription<std_msgs::msg::Char>(
      "/Car/key", qosReliable(1),
      std::bind(&GoalHost::keyCb, this, std::placeholders::_1));
    target_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
      "/Target_pose", qosReliable(2));

    // 10 Hz 持续广播当前组(agent 的 target_update_mode=every_message 会实时跟踪)
    timer_ = this->create_wall_timer(std::chrono::milliseconds(100),
                                     [this]() { publishTarget(); });

    printGroups();
    publishTarget();   // 启动即广播组 0(上);agent 未使能不动作
  }

private:
  void keyCb(const std_msgs::msg::Char::SharedPtr msg)
  {
    int g = -1;
    switch (msg->data) {
      case UP:    g = 0; break;
      case DOWN:  g = 1; break;
      case LEFT:  g = 2; break;
      case RIGHT: g = 3; break;
      default: return;   // ENTER/BACKSPACE 等由各 car_agent 自行处理
    }
    if (g >= static_cast<int>(groups_.size())) return;
    group_ = g;
    RCLCPP_INFO(this->get_logger(), "切换到 组%d %s: %s", g,
                groupKeyName(static_cast<std::size_t>(g)).c_str(),
                groupStr(groups_[static_cast<std::size_t>(g)]).c_str());
    publishTarget();
  }

  void publishTarget()
  {
    geometry_msgs::msg::PoseArray arr;
    arr.header.stamp = this->now();
    arr.header.frame_id = car_demo::kWorldFrameId;
    arr.poses.resize(N_);

    // ---- 1..N 车目标: 只写 position.x/y ----
    const std::vector<double>& g = groups_[static_cast<std::size_t>(group_)];
    for (int i = 1; i <= N_; ++i) {
      arr.poses[i - 1].position.x = g[2 * (i - 1)];
      arr.poses[i - 1].position.y = g[2 * (i - 1) + 1];
    }

    // ---- 实验参数槽(与 controller_host::writeExperimentParams 逐槽一致) ----
    // 写在目标之后: 参数只占 position.z 与 orientation,不会覆盖上面的 x/y。
    arr.poses[0].position.z = static_cast<double>(N_);
    arr.poses[0].orientation.x = lambda_default_;
    arr.poses[0].orientation.y = tau_lambda_;
    arr.poses[0].orientation.z = Ds_;
    arr.poses[0].orientation.w = wifi_distance_;

    if (N_ >= 2) {   // N_=1 时没有 poses[1];本演示恒 ≥2,防御性判断
      arr.poses[1].position.z = t_cal_;
      arr.poses[1].orientation.x = K_a_;
      arr.poses[1].orientation.y = static_cast<double>(max_iter_);
      arr.poses[1].orientation.z = limit_velocity_;
      arr.poses[1].orientation.w = v_bar_;
    }

    target_pub_->publish(arr);
  }

  // 组名: kGroupKeyName 只有 4 项,组数 >4 时不能直接索引(越界读)
  std::string groupKeyName(std::size_t g) const
  {
    return (g < 4) ? std::string(kGroupKeyName[g]) : ("组" + std::to_string(g));
  }

  // "car1=(x, y) car2=(x, y) ..." —— 键回调日志与 printGroups 共用
  std::string groupStr(const std::vector<double>& g) const
  {
    std::string s;
    char buf[48];
    for (int i = 1; i <= N_; ++i) {
      std::snprintf(buf, sizeof(buf), "%scar%d=(%.2f, %.2f)", (i == 1 ? "" : " "),
                    i, g[2 * (i - 1)], g[2 * (i - 1) + 1]);
      s += buf;
    }
    return s;
  }

  void printGroups()
  {
    RCLCPP_INFO(this->get_logger(), "目标组表: %d 组 × %d 车(n_cars=%d)", kDefGroups, N_, N_);
    for (std::size_t g = 0; g < groups_.size(); ++g) {
      RCLCPP_INFO(this->get_logger(), "组 %zu (%s): %s", g,
                  groupKeyName(g).c_str(), groupStr(groups_[g]).c_str());
    }
  }

  // ---- 参数/状态 ----
  // 历史: 第一批 Ds 0.5 / wifi 0.6 / K_a 0.3 / Limit 0.2 / tau 0.6;
  //       第二批 Ds 0.45 / wifi 0.05(半径 0.50) / K_a 0.05 / Limit 0.1 / tau 0.4。
  //       第三批 Ds 1.333 / wifi -0.683(半径 0.65, R<Ds) / K_a 0.1 / Limit 0.09 / tau 0.4。
  // 2026-09-16 第四批: Ds 0.8 / wifi 0.05(半径 0.85) / K_a 0.185 / Limit 0.6 / tau 0.4。
  // 2026-09-16 第五批: Ds 0.67 / wifi 0.08(半径 0.75=R) / K_a=K_b 0.52 / Limit 0.08。
  // ★ 2026-11-11 参数组②(沿用第九批值): **Ds 0.76(论文 D)、wifi_distance 0.04
  //   ⇒ 互动半径 Ds+wifi = 0.80(论文 R=0.80, 余量为正 +0.04)**、
  //   alpha = K_a 0.285、v_breve = Limit_velocity 0.07、v_bar = 0.073; tau 0.4 不变。
  //   ⚠ K_b = 0.285 只由**车端** ~/kb_override.txt 钉住(不钉住时自动 = Maxiter 槽 = 8, 差一个
  //     数量级), 本文件改不到它; 改 K_b 用 tools/set_kb_override.sh 写完**必须重启 agent**。
  //   ⚠ Ds/wifi/K_a/Limit/M 这五个值同时决定"哪两台车相连"(判据 dist − Ds > wifi ⇒ 太远)
  //     与 |G_i|² 步长, 改了必须重编 ground_station 并重跑准备(agent 锁存参数)。
  int N_ = kDefCars;
  double lambda_default_ = 0.0;
  double tau_lambda_ = 0.4;
  // 论文参数：Ds 0.76 / wifi 0.04(R=0.80) / K_a 0.285 /
  // v_breve 0.07 / v_bar 0.073 / Maxiter 8（8 次更新）。
  //   t_cal 仍是 0.20: 快照模式下**车端已经不做任何前馈补偿**(见 car_agent.cpp 文件头),
  //   这个槽照发只是为了协议兼容 —— 改它不影响任何行为。
  double Ds_ = 0.76;
  double wifi_distance_ = 0.04;
  double t_cal_ = 0.20;
  double K_a_ = 0.285;
  int max_iter_ = 8;
  double limit_velocity_ = 0.07;
  double v_bar_ = 0.073;
  std::vector<std::vector<double>> groups_;   // [组][car1x car1y ... carN x carN y]
  int group_ = 0;

  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr key_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GoalHost>());
  rclcpp::shutdown();
  return 0;
}
