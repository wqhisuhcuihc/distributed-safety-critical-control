// ============================================================================
// natnet_pose_math.hpp — NatNet 原始位姿 -> 演示世界坐标 解算
//
// 本文件是全系统唯一取自 car_by_csl 的代码(car_by_csl 其余逻辑一律不作为
// 参考)。逐行对应:
//   car_by_csl/ros2_robots-master/src/demo_car_control/src/car_controller_node.cpp
//   lines 69-83:
//     x_meas = pose.position.x
//     y_meas = -pose.position.z
//     ... yaw_meas = atan2(2.0*(qw*qy + qz*qx), 1.0 - 2.0*(qx*qx + qy*qy));
// 坐标系说明见 frame_convention.hpp。
//
// 刻意不移植的部分(注释写明理由):
//   * SimpleKF 速度估计 + 航向解卷绕 + header.stamp 差分 —— 那套逻辑服务于
//     car_controller_node 自己的速度闭环;本系统的 agent 算法从不测量速度
//     (以 last_u 自报速度为前馈,t_cal 静态建模延迟),ROS1 原版同样忽略
//     消息时间戳,故无需也不应引入。
// ============================================================================
#pragma once

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <cmath>

namespace car_demo {

// natnet 原始坐标 -> 世界 (x_w, y_w, yaw_w)
// yaw_w 定义: 车头沿世界 +x 时为 0,逆时针为正(范围 (-pi, pi])
inline void natnetToWorld(const geometry_msgs::msg::PoseStamped& msg,
                          double& x_w, double& y_w, double& yaw_w)
{
  // 对应 car_controller_node.cpp:71-72
  x_w = msg.pose.position.x;
  y_w = -msg.pose.position.z;

  // 对应 car_controller_node.cpp:75-83
  double qx = msg.pose.orientation.x;
  double qy = msg.pose.orientation.y;
  double qz = msg.pose.orientation.z;
  double qw = msg.pose.orientation.w;

  yaw_w = std::atan2(
      2.0 * (qw * qy + qz * qx),
      1.0 - 2.0 * (qx * qx + qy * qy));
}

}  // namespace car_demo
