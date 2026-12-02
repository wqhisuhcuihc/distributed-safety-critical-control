// ============================================================================
// demo_geometry.hpp — 圆环预瞄点演示几何
//
// 对应 ROS1 pyytest_ground_ws/src/controller/src/ground.cpp 的场地与轨迹参数
// (L53-88、generatePreviewPose L157-188),取值与原版一致,仅把常量参数化。
// controller_host(地面主机)与 fake_mocap(自测假位姿)共用本头文件,
// 几何参数改一处,两端同步。
//
// 注意:原版使用 const double PI = 3.14(非 M_PI),为保持几何语义逐位一致,
// 此处沿用 3.14(误差 ~1.6e-4 rad,仅影响相位)。
//
// car_index 按「1..N 号车」语义调用:ring_id = (car_index-1)/2,
// local_id  = (car_index-1)%2 —— 与 ground.cpp 0 基索引 i=0..N-1 等价。
// ============================================================================
#pragma once

#include <geometry_msgs/msg/pose.hpp>

#include <cmath>
#include <utility>
#include <vector>

namespace car_demo {

struct PreviewGeometry
{
  // 场地直径 2.4 m 半径 1.2 m 的注释保留自原版;三个圆环轨迹半径均为 0.5 m(注释),
  // 实际代码中 traj_radius=1.8 为「预瞄点超前量」,见原 ground.cpp 注释。
  double traj_radius = 1.8;
  std::vector<double> v_ring = {0.20, 0.40, 0.60};       // 各环预瞄点线速度 m/s
  std::vector<std::pair<double, double>> ring_centers = {  // 各环圆心(新坐标系!)
    { 0.18, 0.00 },
    {-0.09, 0.15},
    {-0.09, -0.15}};
  double ring_lag = 0.2;   // 每环相位滞后系数: theta 额外 -ring_id*0.2*PI
  double pi = 3.14;        // 与原版 const double PI = 3.14 保持一致

  // 车号 car_index(1 基,1..N);t 为运动时间(秒),t=0 即初始预瞄点
  double thetaOf(int car_index, double t) const
  {
    int ring_id = (car_index - 1) / 2;
    int local_id = (car_index - 1) % 2;
    if (static_cast<size_t>(ring_id) >= v_ring.size()) return 0.0;  // 防御
    double omega = v_ring[ring_id] / traj_radius;
    double phase_offset = local_id * pi;
    return omega * t + phase_offset - ring_id * ring_lag * pi;
  }
};

// 生成第 car_index 号车的预瞄点 pose。
// orientation.x/y 恒为 0(对应 ground.cpp:182-183 —— 该槽位在旧 ws5 agent 中
// 被当作 vr 前馈读取,置 0 即惰性);orientation.z/w 为 yaw = theta + PI/2 的
// 四元数,仅供记录/显示,无任何节点消费。
inline geometry_msgs::msg::Pose previewPose(
    const PreviewGeometry& g, int car_index, double t)
{
  geometry_msgs::msg::Pose pose;
  int ring_id = (car_index - 1) / 2;
  if (static_cast<size_t>(ring_id) >= g.ring_centers.size()) return pose;

  double theta = g.thetaOf(car_index, t);
  double cx = g.ring_centers[ring_id].first;
  double cy = g.ring_centers[ring_id].second;

  pose.position.x = cx + g.traj_radius * std::cos(theta);
  pose.position.y = cy + g.traj_radius * std::sin(theta);
  pose.position.z = 0.0;

  double yaw = theta + g.pi / 2.0;   // 默认朝向=轨迹切线方向
  pose.orientation.x = 0.0;
  pose.orientation.y = 0.0;
  pose.orientation.z = std::sin(yaw / 2.0);
  pose.orientation.w = std::cos(yaw / 2.0);
  return pose;
}

// fake_mocap 默认初始位姿: 沿车所在径向取半径的 frac 倍(t=0 预瞄点方向),
// 让车从环内起步追赶预瞄点(fake_mocap 中可被 initial_poses 参数覆盖)
inline geometry_msgs::msg::Pose ringHoldStartPose(
    const PreviewGeometry& g, int car_index, double frac = 0.9)
{
  geometry_msgs::msg::Pose p = previewPose(g, car_index, 0.0);
  int ring_id = (car_index - 1) / 2;
  double cx = g.ring_centers[ring_id].first;
  double cy = g.ring_centers[ring_id].second;
  p.position.x = cx + frac * (p.position.x - cx);
  p.position.y = cy + frac * (p.position.y - cy);
  return p;
}

}  // namespace car_demo
