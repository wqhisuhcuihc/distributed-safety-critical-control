// ============================================================================
// controller_host.cpp — 地面演示主机(ROS1 -> ROS2 移植)
//
// 源: pyytest_ground_ws/src/controller/src/ground.cpp(活动版,3 环 x 2 车 = 6 车
//     运动预瞄点演示)。几何与实验参数全部参数化;轨道与编码槽位语义保持
//     与 ground.cpp 一致(槽位真值表见计划文档 §6)。
//
// 相对原版的两处显式调整(注释写明):
//   1. 圆环圆心默认值换算到新坐标系(旧帧 (x,y) -> 新帧 (y,-x),见
//      car_demo_common/frame_convention.hpp):
//        旧 {(0.00,0.18),(-0.15,-0.09),(0.15,-0.09)}
//        新 {(0.18,0.00),(-0.09,0.15),(-0.09,-0.15)}
//   2. writeExperimentParams 把 poses[1].orientation.w 显式写 0(原版从不写,
//      残留 poses[1] 目标四元数 cos(yaw/2) 垃圾值);当 encode_maxiter_slot="w"
//      时 Maxiter 写入 .w(前馈主机/ws5 车端配对兼容),默认 "y"(与 ground.cpp
//      一致,Maxiter 写入 .y)。
// 键盘状态机(ground.cpp:107-145): UP -> 持续发送 t=0 首组预瞄点(等待收敛);
//   ENTER -> 从 ENTER 时刻起 t 增长,预瞄点沿环运动;BACKSPACE -> 停止发布。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <std_msgs/msg/char.hpp>

#include "car_demo_common/demo_geometry.hpp"
#include "car_demo_common/frame_convention.hpp"
#include "car_demo_common/keyboard.h"  // 键值常量: UP/ENTER/BACKSPACE

#include <string>
#include <vector>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

enum class PreviewState { kWaitUp, kHoldFirstPoint, kRunPreview };

}  // namespace

class ControllerHost : public rclcpp::Node
{
public:
  ControllerHost() : Node("controller_host")
  {
    // ---- 实验参数(对应 ground.cpp:34-41) ----
    N_ = this->declare_parameter<int>("N", 6);
    rate_hz_ = this->declare_parameter<double>("rate", 10.0);
    lambda_default_ = this->declare_parameter<double>("lambda_default", 0.0);
    tau_lambda_ = this->declare_parameter<double>("tau_lambda", 0.4);
    Ds_ = this->declare_parameter<double>("Ds", 0.6);
    wifi_distance_ = this->declare_parameter<double>("wifi_distance", 2.5);
    t_cal_ = this->declare_parameter<double>("t_cal", 0.20);
    K_a_ = this->declare_parameter<double>("K_a", 3.0);
    Maxiter_ = this->declare_parameter<int>("Maxiter", 5);
    limit_velocity_ = this->declare_parameter<double>("Limit_velocity", 0.6);
    encode_maxiter_slot_ = this->declare_parameter<std::string>(
        "encode_maxiter_slot", "y");   // "y"(ground.cpp 行为) | "w"(前馈主机/ws5 车端兼容)

    // ---- 轨迹几何(对应 ground.cpp:60-84,默认=新坐标系换算值) ----
    car_demo::PreviewGeometry def;  // 默认值源,保证两端(fake_mocap)同步
    geometry_.traj_radius = this->declare_parameter<double>(
        "traj_radius", def.traj_radius);
    geometry_.v_ring = this->declare_parameter<std::vector<double>>(
        "v_ring", def.v_ring);
    {
      // 参数系统不支持嵌套数组: 用 2N 长度扁平数组 [cx0, cy0, cx1, cy1, ...]
      std::vector<double> flat;
      for (const auto& c : def.ring_centers) {
        flat.push_back(c.first);
        flat.push_back(c.second);
      }
      std::vector<double> v = this->declare_parameter<std::vector<double>>(
          "ring_centers", flat);
      if (v.size() < 2 || (v.size() % 2) != 0) {
        RCLCPP_WARN(this->get_logger(), "ring_centers 长度须为偶数,忽略自定义值");
      } else {
        geometry_.ring_centers.clear();
        for (size_t i = 0; i + 1 < v.size(); i += 2) {
          geometry_.ring_centers.emplace_back(v[i], v[i + 1]);
        }
      }
    }

    key_sub_ = this->create_subscription<std_msgs::msg::Char>(
      "/Car/key", qosReliable(1),
      std::bind(&ControllerHost::keyCb, this, std::placeholders::_1));
    target_pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
      "/Target_pose", qosReliable(2));

    RCLCPP_INFO(this->get_logger(),
      "controller_host: N=%d Maxiter=%d Ds=%.2f wifi=%.2f t_cal=%.2f K_a=%.0f "
      "Limit=%.2f traj_radius=%.2f maxiter_slot=%s",
      N_, Maxiter_, Ds_, wifi_distance_, t_cal_, K_a_, limit_velocity_,
      geometry_.traj_radius, encode_maxiter_slot_.c_str());
    RCLCPP_INFO(this->get_logger(),
      "操作: UP=发送并保持首组预瞄点(等待车收敛)  ENTER=预瞄点开始沿环运动  "
      "BACKSPACE=停止发布(仅 HOLD/RUN 态有效)");
  }

  double rateHz() const { return rate_hz_; }

  void spinOnce()   // 由 main 中 Rate+spin_some 交替调用(10 Hz,同 ground.cpp)
  {
    if (state_ == PreviewState::kHoldFirstPoint) {
      publishTarget(0.0);
    } else if (state_ == PreviewState::kRunPreview) {
      double t = (this->now() - motion_start_).seconds();
      publishTarget(t);
    }
    // kWaitUp 不发布(ground.cpp:270-277 注释说明可改为持续发 t=0)
  }

private:
  void keyCb(const std_msgs::msg::Char::SharedPtr msg)
  {
    switch (msg->data) {
      case UP:
        state_ = PreviewState::kHoldFirstPoint;
        RCLCPP_INFO(this->get_logger(), "UP: 发送首组预瞄点并保持");
        break;
      case ENTER:
        if (state_ == PreviewState::kHoldFirstPoint) {
          motion_start_ = this->now();
          state_ = PreviewState::kRunPreview;
          RCLCPP_INFO(this->get_logger(), "ENTER: 预瞄点开始运动");
        } else if (state_ == PreviewState::kWaitUp) {
          RCLCPP_WARN(this->get_logger(), "ENTER 忽略: 请先按 UP 发送初始预瞄点");
        }
        break;
      case BACKSPACE:
        state_ = PreviewState::kWaitUp;
        RCLCPP_INFO(this->get_logger(), "BACKSPACE: 停止发布,复位");
        break;
      default:
        break;
    }
  }

  void publishTarget(double t)
  {
    geometry_msgs::msg::PoseArray arr;
    arr.header.stamp = this->now();
    arr.header.frame_id = car_demo::kWorldFrameId;
    arr.poses.resize(N_);
    for (int i = 1; i <= N_; ++i) {                    // 1 基车号
      arr.poses[i - 1] = car_demo::previewPose(geometry_, i, t);
    }
    writeExperimentParams(arr);
    target_pub_->publish(arr);
  }

  // 对应 ground.cpp:193-205;槽位打包逐槽位保持
  void writeExperimentParams(geometry_msgs::msg::PoseArray& arr)
  {
    auto& p0 = arr.poses[0];
    p0.position.z = static_cast<double>(N_);           // 参与演示智能体数量
    p0.orientation.x = lambda_default_;
    p0.orientation.y = tau_lambda_;
    p0.orientation.z = Ds_;
    p0.orientation.w = wifi_distance_;

    auto& p1 = arr.poses[1];
    p1.position.z = t_cal_;
    p1.orientation.x = K_a_;
    // Maxiter 槽位: 默认 "y"(ground.cpp:203),可选 "w"(ws5 车端解码位置)
    p1.orientation.y = (encode_maxiter_slot_ == "w") ? 0.0 : static_cast<double>(Maxiter_);
    p1.orientation.z = limit_velocity_;
    // 原版从不写 .w,残留 poses[1] 目标四元数垃圾值;此处显式清零
    p1.orientation.w = (encode_maxiter_slot_ == "w") ? static_cast<double>(Maxiter_) : 0.0;
  }

  // ---- 参数 ----
  int N_ = 6;
  double rate_hz_ = 10.0;
  double lambda_default_ = 0.0;
  double tau_lambda_ = 0.4;
  double Ds_ = 0.6;
  double wifi_distance_ = 2.5;
  double t_cal_ = 0.20;
  double K_a_ = 3.0;
  int Maxiter_ = 5;
  double limit_velocity_ = 0.6;
  std::string encode_maxiter_slot_ = "y";
  car_demo::PreviewGeometry geometry_;

  // ---- 状态 ----
  PreviewState state_ = PreviewState::kWaitUp;
  rclcpp::Time motion_start_;

  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr key_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr target_pub_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<ControllerHost>();
  rclcpp::Rate rate(node->rateHz());
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);
    node->spinOnce();
    rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
