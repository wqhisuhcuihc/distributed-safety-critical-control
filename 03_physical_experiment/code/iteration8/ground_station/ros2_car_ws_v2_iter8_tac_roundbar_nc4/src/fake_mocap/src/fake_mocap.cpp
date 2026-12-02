// ============================================================================
// fake_mocap.cpp — 假位姿节点(新增,仅自测用;真机联调不启动)
//
// 在话题层面模仿 natnet_client: 按「刚体名/pose_stamped」发布 PoseStamped,
// 坐标即 NatNet 原始坐标(竖直分量为 0)——因此 agent 用 natnet_pose_math.hpp
// 解算后恰好还原本节点的内部世界状态 (x_w, y_w, yaw_w):
//     pose.position = (x_w, 0, -y_w),orientation = (0, sin(yaw/2), 0, cos(yaw/2))
//
// mode = "follow_vsafe"(默认): 订阅各车 /car{i}_vsafe 做运动学积分:
//     x += linear.x/100 * dt;y += linear.y/100 * dt      (vsafe 为世界系 cm/s,
//     由算法构造方式保证: u 由世界系目标与自位姿算出后 ×100,见 car.cpp:223-231/323-324)
//     yaw += yaw_rate_gain * angular.z * dt              (angular.z 的 MCU 单位映射未知,
//     yaw_rate_gain 是标定占位,默认 0.01 -> 时间常数 ~0.7 s;符号与稳定性结构与真车一致)
//   agent 未使能时持续发布零 Twist,本体自然静止;无额外门控。
// mode = "prescribed": 本体沿环运动(与预瞄点路径一致),用于脱离 agent 测试记录器/显示。
// 假设已在头注释与 README 中声明;真实尺度(100 cm/s、150 航向增益)与 yaw 符号
// 需真机标定(见 frame_convention.hpp)。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/demo_geometry.hpp"
#include "car_demo_common/frame_convention.hpp"
#include "car_demo_common/keyboard.h"  // BACKSPACE

#include <cmath>
#include <random>
#include <string>
#include <vector>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

struct Body
{
  double x = 0.0, y = 0.0, yaw = 0.0;      // 世界系状态; yaw = 刚体(marker)航向
  double mirror = 1.0;                     // 底盘 x 相对 marker x 是否镜像(±1)
  geometry_msgs::msg::Twist last_cmd;      // 最近一次 vsafe
  double init_x = 0.0, init_y = 0.0, init_yaw = 0.0;
};

}  // namespace

class FakeMocap : public rclcpp::Node
{
public:
  FakeMocap() : Node("fake_mocap")
  {
    mode_ = this->declare_parameter<std::string>("mode", "follow_vsafe");
    n_bodies_ = this->declare_parameter<int>("n_bodies", 6);
    double hz = this->declare_parameter<double>("rate", 100.0);
    yaw_rate_gain_ = this->declare_parameter<double>("yaw_rate_gain", 0.01);
    noise_std_ = this->declare_parameter<double>("noise_std", 0.0);
    reset_on_backspace_ = this->declare_parameter<bool>("reset_on_backspace", true);
    mirrors_ = this->declare_parameter<std::vector<double>>(
        "mirrors", std::vector<double>{});   // 空 = 按车号自动(≤3 号 -> -1,与 agent correctpi3 默认同规则)
    pose_topics_ = this->declare_parameter<std::vector<std::string>>(
        "pose_topics", std::vector<std::string>{});
    std::vector<double> initial_poses = this->declare_parameter<std::vector<double>>(
        "initial_poses", std::vector<double>{});
    // 与 controller_host 共享的几何参数(默认同源: demo_geometry.hpp)
    car_demo::PreviewGeometry def;
    geometry_.traj_radius = this->declare_parameter<double>(
        "traj_radius", def.traj_radius);
    geometry_.v_ring = this->declare_parameter<std::vector<double>>(
        "v_ring", def.v_ring);
    {
      std::vector<double> flat;
      for (const auto& c : def.ring_centers) {
        flat.push_back(c.first);
        flat.push_back(c.second);
      }
      std::vector<double> v = this->declare_parameter<std::vector<double>>(
          "ring_centers", flat);
      if (v.size() >= 2 && v.size() % 2 == 0) {
        geometry_.ring_centers.clear();
        for (size_t i = 0; i + 1 < v.size(); i += 2) {
          geometry_.ring_centers.emplace_back(v[i], v[i + 1]);
        }
      }
    }
    if (n_bodies_ < 1 || n_bodies_ > 8) n_bodies_ = 6;

    // 位姿发布(与 natnet_client 对齐: RELIABLE)
    for (int i = 1; i <= n_bodies_; ++i) {
      std::string topic = (pose_topics_.size() >= static_cast<size_t>(n_bodies_))
          ? pose_topics_[i - 1]
          : "/Car" + std::to_string(i) + "/pose_stamped";
      pubs_.push_back(this->create_publisher<geometry_msgs::msg::PoseStamped>(
        topic, qosReliable(2)));

      // 默认初始位姿: 环上 t=0 预瞄点径向 90% 处,航向 0(对齐世界 +x)
      geometry_msgs::msg::Pose sp = car_demo::ringHoldStartPose(geometry_, i);
      Body b;
      b.x = sp.position.x;
      b.y = sp.position.y;
      b.mirror = (mirrors_.size() >= static_cast<size_t>(n_bodies_))
          ? mirrors_[i - 1]
          : ((i <= 3) ? -1.0 : 1.0);   // 与 agent correctpi3 默认规则一致
      b.init_x = b.x;
      b.init_y = b.y;
      if (initial_poses.size() >= static_cast<size_t>(3 * n_bodies_)) {
        b.x = initial_poses[3 * (i - 1)];
        b.y = initial_poses[3 * (i - 1) + 1];
        b.yaw = initial_poses[3 * (i - 1) + 2];
        b.init_x = b.x; b.init_y = b.y; b.init_yaw = b.yaw;
      }
      bodies_.push_back(b);

      vsafe_subs_.push_back(this->create_subscription<geometry_msgs::msg::Twist>(
        "/car" + std::to_string(i) + "_vsafe", qosReliable(5),
        [this, i](const geometry_msgs::msg::Twist::SharedPtr msg) {
          bodies_[i - 1].last_cmd = *msg;
        }));
    }

    key_sub_ = this->create_subscription<std_msgs::msg::Char>(
      "/Car/key", qosReliable(1),
      [this](const std_msgs::msg::Char::SharedPtr msg) {
        if (reset_on_backspace_ && msg->data == BACKSPACE) {
          for (auto& b : bodies_) {
            b.x = b.init_x; b.y = b.init_y; b.yaw = b.init_yaw;
            b.last_cmd = geometry_msgs::msg::Twist{};
          }
        }
      });

    period_ = std::chrono::microseconds(static_cast<int64_t>(1e6 / hz));
    last_tick_ = this->now();
    start_ = this->now();
    timer_ = this->create_wall_timer(period_, [this]() { tick(); });
    RCLCPP_INFO(this->get_logger(),
      "fake_mocap: %d 个刚体, mode=%s, %g Hz, yaw_rate_gain=%g, noise_std=%g",
      n_bodies_, mode_.c_str(), hz, yaw_rate_gain_, noise_std_);
  }

private:
  void tick()
  {
    rclcpp::Time now = this->now();
    double dt = (now - last_tick_).seconds();
    if (dt <= 0.0) dt = 1e-4;
    last_tick_ = now;

    double t_run = (now - start_).seconds();

    std::normal_distribution<double> noise(0.0, noise_std_);
    for (int i = 0; i < n_bodies_; ++i) {
      Body& b = bodies_[i];
      if (mode_ == "follow_vsafe") {
        // vsafe 是【底盘系】指令(cm/s)。镜像语义与 agent 的 correctpi3 一致:
        // 旧代码只对 linear.x 取反(car.cpp/car1.cpp vsafe.linear.x = correctpi3*100*u[0],
        // linear.y 不翻转)= 底盘 x 反装(反射),并非整机 180° 旋转 —— 因此积分时
        // 只把 vx 乘以 mirror,再按 marker 航向 yaw 旋转到世界系:
        //   在 yaw->0 稳态:v_world = (mirror*vx, vy)/100 = u(agent 期望),自洽稳定。
        double vbx = b.mirror * b.last_cmd.linear.x / 100.0;
        double vby = b.last_cmd.linear.y / 100.0;
        b.x += (std::cos(b.yaw) * vbx - std::sin(b.yaw) * vby) * dt;
        b.y += (std::sin(b.yaw) * vbx + std::cos(b.yaw) * vby) * dt;
        b.yaw += yaw_rate_gain_ * b.last_cmd.angular.z * dt;   // marker 航向动力学
      } else {  // "prescribed": 沿预瞄点路径运动(供记录器/显示测试)
        geometry_msgs::msg::Pose p = car_demo::previewPose(geometry_, i + 1, t_run);
        b.x = p.position.x;
        b.y = p.position.y;
        b.yaw = 0.0;
      }

      geometry_msgs::msg::PoseStamped msg;
      msg.header.stamp = now;
      msg.header.frame_id = car_demo::kWorldFrameId;
      msg.pose.position.x = b.x + (noise_std_ > 0.0 ? noise(gen_) : 0.0);
      msg.pose.position.y = 0.0;
      msg.pose.position.z = -(b.y + (noise_std_ > 0.0 ? noise(gen_) : 0.0));
      double s = std::sin(b.yaw / 2.0), c = std::cos(b.yaw / 2.0);
      msg.pose.orientation.x = 0.0;
      msg.pose.orientation.y = s;
      msg.pose.orientation.z = 0.0;
      msg.pose.orientation.w = c;
      pubs_[i]->publish(msg);
    }
  }

  std::string mode_ = "follow_vsafe";
  int n_bodies_ = 6;
  double yaw_rate_gain_ = 0.01;
  double noise_std_ = 0.0;
  bool reset_on_backspace_ = true;
  std::vector<std::string> pose_topics_;
  std::vector<double> mirrors_;
  car_demo::PreviewGeometry geometry_;
  std::vector<Body> bodies_;
  std::vector<rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr> pubs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> vsafe_subs_;
  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr key_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::chrono::microseconds period_{10000};
  rclcpp::Time last_tick_;
  rclcpp::Time start_;
  std::mt19937 gen_{42};
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<FakeMocap>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
