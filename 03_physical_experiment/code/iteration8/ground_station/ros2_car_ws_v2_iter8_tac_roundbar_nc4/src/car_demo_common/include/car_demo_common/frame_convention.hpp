// ============================================================================
// frame_convention.hpp — 坐标系约定的唯一说明点(移植新系统)
//
// 本文件是全系统唯一记录「OptiTrack/NatNet 原始坐标 → 演示世界坐标」约定
// 的地方。任何镜像/旋转/符号问题,请先读这里,再决定改哪里。
//
// 【新约定(本系统采用,移植自 car_by_csl demo_car_control::car_controller_node.cpp
//   的位姿解算方法,见 natnet_pose_math.hpp)】
//   世界 x = natnet x
//   世界 y = -natnet z
//   航向 yaw = atan2(2*(qw*qy + qz*qx), 1 - 2*(qx^2 + qy^2))   // 绕 natnet +Y 的平面航向
//   竖直轴(natnet +Y)不使用,运动平面即 natnet X-Z 平面。
//
// 【旧约定(已弃用,原 ROS1 mocap_optitrack 发布 /CarX/pose 时的坐标变换,
//   见 pyytest_ground_ws mocap_datapackets.cpp get_ros_pose())】
//   世界 (x,y,z) = (z_motive, x_motive, y_motive),四元数用 (0.5,0.5,0.5,0.5) 共轭旋转。
//
// 【新旧关系】
//   两者运动平面相同、竖轴相同,旧世界 = 新世界绕竖轴旋转 +90°:
//   点映射 旧 (x_old, y_old) -> 新 (x_new, y_new) = (y_old, -x_old)。
//   因此旧演示圆环圆心(ground.cpp: {(0,0.18),(-0.15,-0.09),(0.15,-0.09)})
//   在新帧下为 {(0.18,0),(-0.09,0.15),(-0.09,-0.15)} —— 即 launch 参数默认值。
//
// 【真机标定提醒】
//   "车头朝世界 +x 时 yaw≈0" 的符号约定取决于刚体上 Marker 的摆放方向,
//   真机首次联调必须做一次方向检查:若运动方向镜像或航向反馈反向,
//   通过 agent 参数 correctpi3(单轴镜像)或 yaw_gain 符号修正,无需改本文件。
// ============================================================================
#pragma once

#include <string>

namespace car_demo {

// 世界坐标系 frame_id(与 natnet_client 的 world_frame_id 参数一致)
inline const std::string kWorldFrameId = "world";

}  // namespace car_demo
