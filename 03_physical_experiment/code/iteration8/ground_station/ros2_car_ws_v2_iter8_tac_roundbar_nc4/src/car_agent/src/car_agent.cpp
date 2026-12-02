// ============================================================================
// car_agent.cpp - distributed TAC controller for the six-robot experiment
//
// Formal configuration:
//   N=6, Nc=3, D0=0.60 m, D=0.76 m, R=0.80 m
//   alpha=0.285, v_breve=0.07 m/s, v_bar=0.073 m/s
//   e_bar=0.003, M=8 updates
//
// Each enabled cycle:
//   1. receive one frozen six-robot pose snapshot from /Sync_tick;
//   2. solve the distributed dual/primal TAC updates for M steps;
//   3. publish per-step dual messages to active neighbours;
//   4. apply the converged safe velocity through /carN_vsafe;
//   5. report the completed round through /round_doneN.
//
// The chassis bridge applies a serial watchdog. If a pose snapshot or
// neighbour exchange becomes invalid, the agent withholds the safe command
// and the bridge stops the chassis.
//
// Telemetry:
//   ~/logfile/carN.txt       one row per distributed update
//   ~/logfile/carN_step.txt  adaptive-step diagnostics
//   ~/logfile/carN_cycle.txt per-round timing and completion data
// ============================================================================
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/twist.hpp>
// (原 <geometry_msgs/msg/vector3.hpp> 已去掉: /uk_message 改用 Pose 承载 |G_i|², 见文件头)
#include <std_msgs/msg/char.hpp>
#include <std_msgs/msg/int64.hpp>   // /Sync_tick(本副本新增的全局节拍源, 见文件头)

#include "car_demo_common/natnet_pose_math.hpp"
#include "car_demo_common/frame_convention.hpp"
#include "car_demo_common/keyboard.h"  // 键值常量 UP/ENTER/BACKSPACE

#include <algorithm>
#include <array>
#include <chrono>   // 改动 5b: 等待期自旋窗口(见 waitSpin)
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <filesystem>
#include <fstream>
#include <iomanip>  // carN_step.txt 的定长小数(setprecision; 步长轨迹用, 见文件头)
#include <random>   // 仅用于 drop_uk_prob 故障注入(离线自测, 默认关闭)
#include <sstream>
#include <string>
#include <thread>   // 改动 5b: 自旋窗口里的 sleep_for
#include <vector>

// 哨兵/零数组(显式变量,规避 vector::assign 的聚合花括号歧义)
const std::array<float, 2> kUkSentinel = {9.9f, 9.9f};
const std::array<float, 3> kAbZero = {0.0f, 0.0f, 0.0f};

namespace {

// 与 ROS1 一致的平铺全局话题/队列深度 (见计划 QoS 表: 全部 RELIABLE)
rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

// ★ 快版改动 3: uk 专用 QoS —— BEST_EFFORT(详见文件头「快版通讯机制」)。
//   uk 是唯一走在迭代关键路径上的高频消息(每层一条 + 等待期重发), RELIABLE 的 writer 要维护
//   历史、等 ACK、必要时重传, **历史一满 write() 就会阻塞**(Fast DDS 默认 max_blocking_time
//   100 ms), 阻塞点正好落在 tick 里 —— 一次就够把一个采样周期顶穿。可靠性并没有丢: 算法本来
//   就有应用层兜底(停滞重发 stall_resend_ms_ 补丢包)。同理, 位姿订阅早就因为同样的理由用了
//   BEST_EFFORT(见下面 pose_sub_ 那段 2026-09-05 的注释)。
//   ⚠ BEST_EFFORT 的 writer 与 RELIABLE 的 reader **不匹配**(DDS 规范: offered ≥ requested)
//     ⇒ **六台车必须同时换**; `ros2 topic echo` 默认 RELIABLE, 要看 uk 得加
//     `--qos-reliability best_effort`。
rclcpp::QoS qosRealtime(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).best_effort();
}

// ★ 改动 B2(2026-09-20, 见文件头「改动 B」): uk 的**队列深度**(读端与写端同一个值)。
//   原来是 10 —— 每条 uk 只在"本车没在 spin 的那段时间"里排队, 而本车每轮末尾要 flush 三份
//   日志、建 QP、写文件, 那几十毫秒里 5 个邻居最多能推来 5×9 = 45 条 ⇒ KeepLast(10) 的读端
//   会**丢掉最旧的那一批**; 而屏障是按 (周期号,层号) 取值的, 缺哪一层就永久缺哪一层(只能等
//   30~50 ms 的重发闸门) —— 实测的起步尖峰就是这个形状。uk 是 60 B 的小消息, 深度给到 200
//   不花任何代价(200×60 B ≈ 12 KB), 却让"忙几十毫秒"不再变成"丢一层"。
//   写端同理: 停滞重发是连着发 10 条(uk[0..k]), 深度 10 正好顶在容量上。
constexpr std::size_t kUkQueueDepth = 200;

float norm2d(float x, float y)  // 对应 car.cpp norm_calculate
{
  return std::sqrt(x * x + y * y);
}

void circleLimit(float& x, float& y, float ub)  // 对应 car.cpp circle_limit
{
  float k = std::min(ub / std::sqrt(x * x + y * y), 1.0f);
  x = k * x;
  y = k * y;
}

// 论文 |G_i(t_k)|² = 2 + λ_max(Σ_{r∈N_i} Aᵀ_ir A_ir) 的二维闭式(见文件头)。
// 入参是"邻居方向外积之和" M = [[m00,m01],[m01,m11]](对称 PSD, trace = 活跃邻居数)。
// 2×2 对称阵最大特征值 = (trace + √(disc)) / 2, disc = (m00−m11)² + 4·m01²。
float g2FromDirectionSum(float m00, float m01, float m11)
{
  const float tr = m00 + m11;
  const float disc = std::sqrt(std::max(0.0f, (m00 - m11) * (m00 - m11) + 4.0f * m01 * m01));
  return 0.5f * (tr + disc) + 2.0f;   // +2: G_i 里的 I₂、−I₂ 两块
}

}  // namespace

class CarAgent : public rclcpp::Node
{
public:
  CarAgent() : Node("car_agent")
  {
    // ---------- 参数 ----------
    car_id_ = this->declare_parameter<int>("car_id", 6);
    n_agents_max_ = this->declare_parameter<int>("n_agents_max", 6);
    Kp_ = static_cast<float>(this->declare_parameter<double>("Kp", 0.4));
    vsafe_scale_ = static_cast<float>(this->declare_parameter<double>("vsafe_scale", 100.0));
    yaw_gain_ = static_cast<float>(this->declare_parameter<double>("yaw_gain", 150.0));
    correctpi3_ = static_cast<float>(this->declare_parameter<double>(
        "correctpi3", (car_id_ <= 3) ? -1.0 : 1.0));  // car1.cpp:315 本意; ws5 死代码修正见文件头
    heading_offset_deg_ = this->declare_parameter<double>(
        "heading_offset_deg", 0.0);   // 板 yaw -> 车头方位的标定偏置(真机必填,见文件头)
    // 镜像底盘专用(见文件头"镜像底盘"段): +1 = 正常车 ψ=yaw+offset;
    // −1 = 镜像车 ψ=−yaw+offset。镜像车必须用 −1 —— 用 +1 配合成 offset 只能在
    // 标定时的那个朝向下成立(所需 offset 随车头朝向以 −2× 漂移,实测已证实)。
    yaw_sign_ = static_cast<float>(this->declare_parameter<double>("yaw_sign", 1.0));
    maxiter_slot_ = this->declare_parameter<std::string>("maxiter_slot", "y");  // "y" | "w"
    max_iter_fallback_ = this->declare_parameter<int>("max_iter_fallback", 8);
    target_update_mode_ = this->declare_parameter<std::string>(
        "target_update_mode", "every_message");   // "every_message" | "latch_first"
    // vr 前馈默认关闭: 主机把实验参数打包进 poses[0]/poses[1](覆盖了 1、2 号车目标
    // 的 orientation 槽位: o.x=K_a、o.y=Maxiter),若按 ws5 语义读 vr 会得到参数值垃圾
    // (如 2 号车读到 vr=(3,5) 被顶到限速)。新系统默认关;仅当使用前馈主机且其自行
    // 处理了 poses[0]/poses[1] 槽位冲突时才开启。
    read_vr_ = this->declare_parameter<bool>("read_vr", false);
    K_b_override_ = static_cast<float>(this->declare_parameter<double>("K_b_override", -1.0));
    loop_hz_ = this->declare_parameter<int>("loop_hz", 200);
    // 改进项②: 采样重发的最小间隔(ms),把准备阶段的采样广播速率与 loop_hz 解耦。
    // 换算成 tick 分频比: loop_hz=200 → 1(逐 tick, 与原版等价), 500 → 2, 1000 → 4。
    // 详见 sampleDue()。
    sample_period_ms_ = this->declare_parameter<double>("sample_period_ms", 4.0);
    sample_divisor_ = std::max(1, static_cast<int>(std::lround(loop_hz_ * sample_period_ms_ / 1000.0)));
    // 对偶步长: "paper" = 论文 W⁻¹(t_k)(默认) | "const" = 旧常数 τ_λ(见文件头)。
    // ⚠ 六台车必须同值 —— 同一条链路两端步长不同会让 λ 位错开。
    step_mode_ = this->declare_parameter<std::string>("step_mode", "paper");
    paper_step_ = (step_mode_ != "const");
    if (step_mode_ != "paper" && step_mode_ != "const") {
      RCLCPP_WARN(this->get_logger(), "step_mode='%s' 非法(只有 paper|const), 按 paper 处理",
                  step_mode_.c_str());
      paper_step_ = true;
    }
    // 轮次中止看门狗 —— **本副本已无用处**(见文件头): 节拍架构下每个节拍强制开新周期, 旧架构
    // 那种"一条 uk 丢了 ⇒ 全队互等 ⇒ 永久卡死"不可能发生。参数保留只为兼容老的 launch/脚本
    // 传参(传了不报错, 但没有任何作用)。
    round_abort_ms_ = this->declare_parameter<double>("round_abort_ms", 500.0);
    if (round_abort_ms_ != 500.0) {
      RCLCPP_INFO(this->get_logger(),
        "round_abort_ms=%.0f 已传入, 但在本副本里**不生效**(节拍架构的周期由 /Sync_tick 强制"
        "开始, 不需要中止看门狗; 见 car_agent.cpp 文件头)", round_abort_ms_);
    }
    // 故障注入(仅供离线自测, 见文件头): ukCb 按此概率丢弃邻居的 uk 消息, 用来在几秒内
    // 复现"丢一条 uk ⇒ 全队永久卡死"。**默认 0 = 关闭, 真机演示必须保持 0**。
    drop_uk_prob_ = this->declare_parameter<double>("drop_uk_prob", 0.0);
    if (drop_uk_prob_ > 0.0) {
      RCLCPP_WARN(this->get_logger(),
        "⚠ drop_uk_prob=%.4f > 0: 正在**主动丢弃**邻居 uk 消息(故障注入, 仅供离线自测)! "
        "真机演示必须把它设为 0。", drop_uk_prob_);
    }
    // ---- 本副本新增: 固定采样周期 Δt 的全局节拍(全部说明见文件头「本副本改动」) ----
    // 车端只订阅节拍, **不产生**节拍 —— 唯一的节拍源是地面站的 tick_host(六车共用一个钟)。
    tick_topic_ = this->declare_parameter<std::string>("tick_topic", "/Sync_tick");
    // ★ 统一位置快照(见文件头「统一位置快照」): 所有车的位置**只**从节拍消息里取; false =
    //   逐位退回旧路(自身 natnet 帧 + 邻居采样 + t_cal 前馈补偿)—— 只用于单变量 A/B,
    //   真机演示保持 true(否则"六台车判断完全一致"这条性质就没了)。
    snapshot_mode_ = this->declare_parameter<bool>("snapshot", true);
    // 采样屏障(等齐所有邻居带本拍周期号的 /Samples_CarN 才建 QP): snapshot 模式下位置不再来自
    // 那条路 ⇒ 屏障纯冗余, 默认关。Δt 很小时它值一整个往返(4~5 ms)。true = 退回旧行为。
    wait_samples_ = this->declare_parameter<bool>("wait_samples", false);
    // ★ 本副本新增: 轮次标志位话题(每跑满一轮发一条**带轮号**的标志, 见文件头「轮次标志位」)。
    //   留空 = 默认 /round_done<车号> —— 与地面站 tick_host 的 round_topic_prefix 默认值一致,
    //   于是**车端启动脚本一个字都不用改**(话题名跟着 car_id 走, 与 /Samples_CarN 同一习惯)。
    round_flag_topic_ = this->declare_parameter<std::string>("round_flag_topic", "");
    // ★ 本副本新增: 等待期 vsafe 心跳(见文件头)。轮次屏障版的两拍间隔可能 > 桥的 0.4 s
    //   watchdog(等最慢那台 / 屏障超时 0.5 s) ⇒ 空转时按 loop_hz 重发最后那一条。
    idle_feed_ = this->declare_parameter<bool>("idle_feed", true);
    // 心跳上限: 距最后一条节拍超过这么久 ⇒ 停心跳(让桥的 watchdog 停车, 见文件头)
    feed_timeout_s_ = this->declare_parameter<double>("feed_timeout_s", 1.0);
    if (feed_timeout_s_ < 0.0) feed_timeout_s_ = 1.0;
    // 盲发守卫阈值。
    //   · 显式传 aim_stall_cycles > 0 ⇒ 按"周期个数"计(旧语义, 逐位兼容)。
    //   · 否则用 aim_stall_s(秒)÷ Δt 自动换算(Δt 从节拍消息 poses[0].position.z 读)——
    //     Δt=0.01 时 5 个周期只有 50 ms, 网络抖一下就误触发; 按 0.5 s 计才合理。
    aim_stall_cycles_ = this->declare_parameter<int>("aim_stall_cycles", 0);
    aim_stall_s_ = this->declare_parameter<double>("aim_stall_s", 0.5);
    if (aim_stall_cycles_ > 0) aim_stall_cycles_eff_ = aim_stall_cycles_;
    if (aim_stall_s_ <= 0.0) aim_stall_s_ = 0.5;
    // ★ 快版改动 4: 停滞重发阈值(ms)从硬编码 100 ms 提成参数, 默认 30 —— 阈值 100 ms 意味着
    //   "只要丢了一条 uk 这一层就必然等 ≥100 ms"; 30 ms 让丢包恢复(重发 + 一次往返 ~10 ms)
    //   落在预算内。健康时根本不触发(每层只等 ~10 ms), 重发本身是幂等的。
    stall_resend_ms_ = static_cast<int>(this->declare_parameter<double>("stall_resend_ms", 30.0));
    if (stall_resend_ms_ < 1) stall_resend_ms_ = 1;
    // ★ 快版改动 5b: 等待邻居 uk 时的**短促自旋窗口**(µs)。0 = 关闭(退回改动 5 的行为: 撞屏障
    //   立刻交回主循环, 白等 1/loop_hz 的网格)。真机脚本传 8000, 离线默认 3000。
    spin_wait_us_ = static_cast<int>(this->declare_parameter<double>("spin_wait_us", 3000.0));
    if (spin_wait_us_ < 0) spin_wait_us_ = 0;
    // ★ 改动 B0(2026-09-20, 见文件头「改动 B」): 收方主动补 uk —— 卡在某层超过 uk_req_ms
    //   就点名向缺的那台要, 之后每 uk_req_period_ms 再要一次, 同一 (周期号,层号,车号) 最多
    //   uk_req_max 次(对方真在后面时请求一定没人答, 靠这三个上限把白占的带宽钉死)。
    //   uk_req_ms < 0 ⇒ 整个 B0 关闭(退回改动前的行为, 单变量 A/B 用)。
    uk_req_ms_ = this->declare_parameter<double>("uk_req_ms", 8.0);
    uk_req_period_ms_ = this->declare_parameter<double>("uk_req_period_ms", 5.0);
    uk_req_max_ = this->declare_parameter<int>("uk_req_max", 8);
    if (uk_req_period_ms_ < 1.0) uk_req_period_ms_ = 1.0;
    if (uk_req_max_ < 1) uk_req_max_ = 1;
    // 自身位姿的"可信期"(秒): 超过这么久没收到新位姿 ⇒ 本拍不开周期、也不下发, 让底盘桥
    // 的 0.4 s 看门狗把车停住。natnet 是 240 Hz, 0.2 s 相当于容忍连丢 48 帧 —— 只在位姿流
    // 真断了(刚体被遮挡 / 地面站停了)时才触发。见文件头「停, 而不是盲跑」。
    pose_stale_s_ = this->declare_parameter<double>("pose_stale_s", 0.2);
    // 周期统计文件(本副本新增, 见文件头): "auto" = 跟着 carN.txt 的名字走(<它>_cycle.txt)。
    cycle_log_file_ = this->declare_parameter<std::string>("cycle_log_file", "auto");
    std::string pose_topic = this->declare_parameter<std::string>("pose_topic", "");
    std::string target_topic = this->declare_parameter<std::string>("target_topic", "/Target_pose");
    std::string key_topic = this->declare_parameter<std::string>("key_topic", "/Car/key");
    log_file_ = this->declare_parameter<std::string>("log_file", "auto");
    // 动态步长轨迹(本工作区新增; 见文件头「动态步长轨迹文件」)。auto = 只在 paper 步长下
    // 记录 —— 于是 const 步长的三个场景(四车/六车 M=5/iter6)一个字节都不写, 输出与以前
    // 逐字节相同; paper 步长的本场景自动得到 carN_step.txt。
    step_trace_mode_ = this->declare_parameter<std::string>("step_trace", "auto");
    step_trace_file_ = this->declare_parameter<std::string>("step_trace_file", "auto");
    if (step_trace_mode_ != "auto" && step_trace_mode_ != "on" && step_trace_mode_ != "off") {
      RCLCPP_WARN(this->get_logger(), "step_trace='%s' 非法(只有 auto|on|off), 按 auto 处理",
                  step_trace_mode_.c_str());
      step_trace_mode_ = "auto";
    }
    step_trace_on_ = (step_trace_mode_ == "on") ||
                     (step_trace_mode_ == "auto" && paper_step_ && log_file_ != "off");

    if (car_id_ < 1 || car_id_ > n_agents_max_) {
      RCLCPP_ERROR(this->get_logger(), "car_id(%d) 超出 [1, n_agents_max(%d)]", car_id_, n_agents_max_);
    }

    N_ = n_agents_max_;          // 收到 /Target_pose 前使用六车配置。
    max_iter_ = max_iter_fallback_;
    allocStateVectors();
    last_publish_time_ = this->now();   // 对应 car.cpp:181

    // ---------- 位姿订阅(新契约: natnet /<刚体名>/pose_stamped,原 /CarX/pose 已弃用) ----------
    if (pose_topic.empty()) {
      RCLCPP_WARN(this->get_logger(),
        "pose_topic 未设置: 本节点无法获取自身位姿,采样交换将永不完成! "
        "示例: --ros-args -p pose_topic:=/Rigid_Body_009/pose_stamped");
    } else {
      // 位姿订阅用 BEST_EFFORT keep_last 2(部署适配,见文件头「真机适配」一节):
      // 车载 agent 跨 Wi-Fi 订阅地面站 natnet 的 240 Hz RELIABLE 位姿流,若用
      // RELIABLE 会对每帧做 ACK/重传,多车在场时可靠传输风暴会堵死链路
      // (实测 2026-09-05: 双车订阅后 pose/vsafe 记录全链路冻结)。姿态丢帧
      // 无碍(每次回调取最新帧),BEST_EFFORT 与发布端 RELIABLE 兼容。
      auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(2)).best_effort();
      pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topic, pose_qos,
        std::bind(&CarAgent::selfPoseCb, this, std::placeholders::_1));
    }

    // ---------- 订阅/发布(话题名内嵌 car_id,与 ROS1 平铺命名一致) ----------
    target_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      target_topic, qosReliable(2),
      std::bind(&CarAgent::targetPoseCb, this, std::placeholders::_1));
    key_sub_ = this->create_subscription<std_msgs::msg::Char>(
      key_topic, qosReliable(1),
      std::bind(&CarAgent::keyCb, this, std::placeholders::_1));

    // 全局节拍源(地面站 tick_host; 见文件头)。**节拍与六台车的位置在同一条消息里**(PoseArray,
    // 见文件头「统一位置快照」)。回调只把消息**暂存**下来, 真正的动作全在 tick() 里做 ——
    // 状态机只在一处推进, 也保证"序号 + 位置"这一对数据是原子的(单线程, 回调与 tick 不会并发)。
    tick_sub_ = this->create_subscription<geometry_msgs::msg::PoseArray>(
      tick_topic_, qosReliable(3),
      std::bind(&CarAgent::tickCb, this, std::placeholders::_1));

    samples_pub_ = this->create_publisher<geometry_msgs::msg::Pose>(
      "/Samples_Car" + std::to_string(car_id_), qosReliable(2));
    // uk 用 Pose 承载(见文件头): position.x/y=u, position.z=k, orientation.x=|G_i|²
    // ★ 快版改动 3: RELIABLE → BEST_EFFORT(理由见 qosRealtime() 上面那段注释)
    uk_pub_ = this->create_publisher<geometry_msgs::msg::Pose>(
      "/uk_message" + std::to_string(car_id_), qosRealtime(kUkQueueDepth));
    // ★ 改动 B0(2026-09-20, 见文件头「改动 B」): uk 补发请求 —— **全队共用一条广播话题**,
    //   一条消息只点一台车的名(position.z = 被要的车号, position.x/y = 周期号/层号),
    //   所以一次请求只会收到一条应答(不是五个邻居各回一遍)。请求本身极小、且被三个上限
    //   (门槛/间隔/次数)钉住; 丢了也无所谓 —— 没等到应答就按间隔再要一次。
    uk_req_pub_ = this->create_publisher<geometry_msgs::msg::Pose>(
      "/uk_req", qosRealtime(kUkQueueDepth));
    vsafe_pub_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "/car" + std::to_string(car_id_) + "_vsafe", qosReliable(5));
    // ★ 轮次标志位(本副本新增, 见文件头): 一轮一条的**低频**消息 ⇒ RELIABLE(qosRealtime 是为了
    //   躲开"可靠传输风暴", 那是 240 Hz 位姿流/高频 uk 的教训, 与这里无关)。地面站订它,
    //   收齐六台后才发下一拍节拍。丢一条的后果 = 地面站等不到屏障(由屏障超时兜住)。
    round_flag_pub_ = this->create_publisher<std_msgs::msg::Int64>(
      round_flag_topic_.empty() ? ("/round_done" + std::to_string(car_id_)) : round_flag_topic_,
      qosReliable(10));

    for (int j = 1; j <= n_agents_max_; j++) {   // 对应 car.cpp:153-171
      if (j == car_id_) continue;
      std::string s = std::to_string(j);
      sample_subs_.push_back(this->create_subscription<geometry_msgs::msg::Pose>(
        "/Samples_Car" + s, qosReliable(2),
        [this, j](const geometry_msgs::msg::Pose::SharedPtr msg) { sampleCb(msg, j); }));
      uk_subs_.push_back(this->create_subscription<geometry_msgs::msg::Pose>(
        "/uk_message" + s, qosRealtime(kUkQueueDepth),  // ★ 快版改动 3 + 改动 B2(深度 200)
        [this, j](const geometry_msgs::msg::Pose::SharedPtr msg) { ukCb(msg, j); }));
    }
    // ★ 改动 B0: 补发请求的订阅(全队共用一条, 见上面 create_publisher 处的注释)
    uk_req_sub_ = this->create_subscription<geometry_msgs::msg::Pose>(
      "/uk_req", qosRealtime(kUkQueueDepth),
      std::bind(&CarAgent::ukReqCb, this, std::placeholders::_1));

    openLog();
    openStepLog();    // 动态步长轨迹(见文件头); step_trace_on_ 为假时是空操作
    openCycleLog();   // 周期统计(本副本新增, 见文件头)

    RCLCPP_INFO(this->get_logger(),
      "Car %d node started: loop_hz=%d n_agents_max=%d Kp=%.2f correctpi3=%.0f "
      "yaw_sign=%.0f heading_offset_deg=%.2f maxiter_slot=%s fallback=%d K_b_override=%.1f "
      "target_update_mode=%s read_vr=%d sample_period_ms=%.2f sample_divisor=%d step_mode=%s "
      "step_trace=%s",
      car_id_, loop_hz_, n_agents_max_, Kp_, correctpi3_, yaw_sign_, heading_offset_deg_,
      maxiter_slot_.c_str(), max_iter_fallback_, K_b_override_,
      target_update_mode_.c_str(), read_vr_ ? 1 : 0, sample_period_ms_, sample_divisor_,
      step_mode_.c_str(), step_trace_on_ ? "on" : "off");
    RCLCPP_INFO(this->get_logger(), "  pose_topic: %s", pose_topic.c_str());
    RCLCPP_INFO(this->get_logger(),
      "  固定采样周期节拍(本副本): 订阅 %s —— 每个节拍 = 一个新的采样时刻; 上一周期算出的 mu "
      "在下一个节拍下发(零阶保持 + 一拍延迟, 见文件头)。盲发守卫 %.2f s(按 Δt 折算成周期个数, "
      "当前估计 %d 个周期, 收到第一条节拍后按实际 Δt 刷新), 位姿可信期 %.2f s",
      tick_topic_.c_str(), aim_stall_s_, aim_stall_cycles_eff_, pose_stale_s_);
    if (snapshot_mode_) {
      RCLCPP_INFO(this->get_logger(),
        "  ★ 统一位置快照: 已开启 —— 本车**所有车的位置**只来自 %s 的 poses[1..N](同一串字节), "
        "自我位姿与邻居位姿**都不再做任何补偿**(t_cal 前馈关闭), 采样屏障 %s。\n"
        "  ⚠ 节拍源必须是 tick_host 的**快照版**(PoseArray 布局), 旧版(Int64)本节点**收不到**"
        "(话题类型不匹配)⇒ 表现为原地不动。",
        tick_topic_.c_str(), wait_samples_ ? "开(诊断用, 会白等一个往返)" : "关(默认)");
      RCLCPP_INFO(this->get_logger(),
        "  快版通讯机制: uk BEST_EFFORT(队列深度 %zu) / stall_resend_ms=%d / tick 内循环 / "
        "spin_wait_us=%d", kUkQueueDepth, stall_resend_ms_, spin_wait_us_);
      // ★ 改动 A+B(2026-09-20, 见文件头): 打的是**真正生效的值**, 不是启动脚本里写的值。
      RCLCPP_INFO(this->get_logger(),
        "  ★ 改动 A+B: A = 等到数据就接着跑(不吃主循环的 5 ms 网格); "
        "B0 = 收方点名补 uk(%s: 门槛 %.0f ms / 间隔 %.0f ms / 同层同车上限 %d 次); "
        "B1 = 停滞重发按真实时间(%.0f ms); B2 = uk 队列深度 %zu",
        uk_req_ms_ < 0.0 ? "关" : "开", uk_req_ms_, uk_req_period_ms_, uk_req_max_,
        static_cast<double>(stall_resend_ms_), kUkQueueDepth);
    }
    // ★ 本副本新增: 轮次标志位(见文件头)。这里打的是**真值**(发布器真实的那个话题名)——
    //   本项目的教训是"启动脚本里写着"≠"agent 真在用"(link_agree/lead_ts 两次静默失败)。
    RCLCPP_INFO(this->get_logger(),
      "  ★ 轮次标志位(本副本新增): 每跑满**一整轮**(M 层)向 %s 发一条 Int64(轮号) —— "
      "地面站收齐六台车对同一拍的报告后才发下一拍, 且那一拍的位置**冻结不再更新**; "
      "本车的位置仍然只来自 %s 的快照, 零补偿。",
      round_flag_pub_->get_topic_name(), tick_topic_.c_str());
    // ★ 本副本新增: 等待期心跳(真值直接打参数, 便于准备阶段逐车核对 —— 见 [[launch-file-syntax-gate]])
    RCLCPP_INFO(this->get_logger(),
      "  ★ 等待期 vsafe 心跳(本副本新增): idle_feed=%s feed_timeout_s=%.2f —— 空转的那几拍"
      "按 loop_hz 重发最后一条 vsafe, 只为喂底盘桥的 watchdog; 未使能/无目标/快照无效时一条"
      "都不发, 节拍断超过 %.2f s 也停(让桥停车)。",
      idle_feed_ ? "开(默认)" : "★关(退回 fixed_snap 的行为)", feed_timeout_s_, feed_timeout_s_);
  }

  int loopHz() const { return loop_hz_; }

  // ==========================================================================
  // ★ 快版改动 5(2026-09-19): **tick 内循环** —— 一次 spin 之后连续推进状态机, 直到
  //   "必须等邻居"为止。tick() 现在是一层薄包装, 真正的单步逻辑在 tickOnce() 里(原样不动)。
  //
  // 为什么: 原版 main 是 `spin_some(); tick(); rate.sleep();` —— **一次 tick 最多推进一层**,
  //   而 rate.sleep() 把每拍钉在 1/loop_hz = 5 ms 的网格上 ⇒ Δt=0.01 s 时, 光网格量化就要
  //   2 拍才够走完本周期(还不算网络)。真机实测(2026-09-16, 快版, 六车 M=9 第五批参数):
  //   0 个活跃邻居时单轮 60 ms, 而每层真正的计算只有 ~1.7 ms —— 45 ms 纯粹在"等下一个网格"。
  //
  // 做什么: 反复调 tickOnce(), 只要**有推进**(处理了新节拍, 或 k_self_ 变了 ——
  //   -1→0 = 建好 QP、k→k+1 = 走完一层)就 spin_some 一次再继续;
  //   没推进 = 卡在等邻居的 uk ⇒ 交给 waitSpin()(改动 5b)自旋一小段, 仍等不到就交回主循环。
  //   ⇒ 不需要等的层不再等网格; 需要等的层与原版**逐位相同**(照样每拍检查屏障)。
  // 安全: 屏障/判据/迭代次数/步长一个字没动; guard 保证一次 tick 最多推进一轮多一点
  //   (改动 A 之后一轮最多占 2·max_iter+2 次循环: 每层"等一次 + 推进一次");
  //   两个看门狗的时间尺度不变(等待分支仍只在"没推进"时进入, 只有**真等不到东西**时才回主循环)。
  // ==========================================================================
  bool tick()
  {
    for (int guard = 0; guard <= 2 * max_iter_ + 6; ++guard) {
      const long before_tick = last_tick_idx_;
      const int before_k = k_self_;
      tickOnce();
      const bool progressed = (last_tick_idx_ != before_tick) || (k_self_ != before_k);
      if (progressed) {
        // 推进了 ⇒ 让 DDS 把这一瞬间刚到的 uk/采样收进来, 再看下一步能不能接着走。
        // (spin_some 是 non-blocking: 没有 ready 的消息时开销只有几微秒)
        // ⚠ 必须判 ok(): 收到 SIGTERM 后 rclcpp::shutdown() 已经把 context 置为无效, 此时再
        //   spin_some 会抛 RCLError("failed to create guard condition")⇒ 进程以 SIGABRT(-6)
        //   退出 + 弹 apport 崩溃报告。停机时车本来就要停, 但"六台车一起报崩溃"会掩盖真正的
        //   故障, 所以这里干净地退出(实测 2026-09-19: 不判 ok() 时六台全 abort)。
        if (!rclcpp::ok()) return false;
        rclcpp::spin_some(this->get_node_base_interface());
        continue;
      }
      waitSpin();                 // 撞屏障 ⇒ 短促自旋(改动 5b)
      // ★ 改动 6(2026-09-19): **新快照到了就接着跑**, 不等主循环的 5 ms 网格。
      //   轮次屏障版里, 一轮跑完到下一拍快照之间是"空闲期": 这一拍没有周期打开 ⇒
      //   waitSpin() 的 canAdvance() 恒假 ⇒ 它必然烧满 spin_wait_us(真机 8000 µs);
      //   回来之后主循环还要 rate.sleep() 补满 5 ms 网格 —— 两处相加平均 ~6.5 ms/轮,
      //   而且六台车各自错开, 屏障必须等最慢那台 ⇒ 实测 21 ms 的拍周期里 18.4 ms 是这个。
      //   (真机实测 2026-09-19: 轮内 9 层全跑完只要 2.8 ms —— 时间根本不在算上。)
      //
      // ★★ 改动 A(2026-09-20, 见文件头): **等到数据就接着跑** —— 判据从只认新节拍扩到
      //   也认"屏障齐了"(canAdvance)。原来是 `if (newTickPending()) continue;` 之后
      //   无条件 `return false` ⇒ waitSpin() 刚刚等到的那条 uk 要回主循环躺到下一个
      //   5 ms 网格才被处理(rclcpp::Rate 是绝对网格 + 追帧语义: 主体不足 1/loop_hz 就补满)。
      //   真机实测层间隔 P50 **恰好 5.00 ms**、离线回环同一份软件只有 1~2 ms, 就是这一条。
      if (canAdvance() || newTickPending()) continue;
      feedIdleVsafe();            // ★ 本副本新增: 等待期的 vsafe 心跳(见文件头)
      return false;               // 真等不到东西(自旋窗口烧完且没数据)⇒ 交回主循环
    }
    feedIdleVsafe();              // ★ 同上(到达 guard 上限 = 本轮的最后一层刚算完)
    return false;                 // 到达 guard 上限(一轮已经跑完)
  }

  // ★ 本副本新增: 等待期 vsafe 心跳(见文件头「等待期 vsafe 心跳」)。
  //   只在**没有推进**的那些拍被调用(即"本拍状态机没事干"), 按 loop_hz 重发最后下发过的那
  //   一条 vsafe —— 让底盘桥的 0.4 s watchdog 一直有东西吃。轮次屏障版的两拍间隔由全队最慢
  //   那一轮决定(故障时还有 0.5 s 的屏障超时), 不喂心跳就会在桥那一层停车、下一拍再走。
  //   ⛔ 一个控制量都不改: v_safe_ 就是上一次 applyVelocity/applyHeldVelocity 写进去的那条。
  void feedIdleVsafe()
  {
    if (!idle_feed_) return;
    if (!kb_rev_flag_) return;      // 未使能: 未使能分支已经每拍发零, 这里不掺和
    if (!targetpose_flag_) return;  // 还没有 /Target_pose ⇒ 照旧让 watchdog 停车
    if (!has_prev_) return;         // 还没下发过任何有效指令(首拍/快照无效)⇒ 同上
    // ★ 心跳上限: 节拍源长时间没来(死了 / 位姿一直无效 / 屏障卡住) ⇒ **停心跳**。
    //   不设这一条, 心跳就会把「停, 而不是盲跑」的失效模式改成「拿着最后一条指令一直走」。
    if (feed_timeout_s_ > 0.0 && last_tick_t_ > 0.0 &&
        (this->now().seconds() - last_tick_t_) > feed_timeout_s_) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "节拍源超过 %.1f s 没来(最后一条在 %.1f s 前)⇒ **停止 vsafe 心跳**, 让底盘桥的 "
        "watchdog 停车(本架构的失效模式: 停, 而不是盲跑)。节拍一到立刻恢复。",
        feed_timeout_s_, this->now().seconds() - last_tick_t_);
      return;
    }
    vsafe_pub_->publish(v_safe_);
  }

  // ★ 快版改动 5b: 等待期短促自旋 —— 消掉**接收侧**的网格量化。
  //   改动 5 只在"能推进"时有用: 一旦撞上屏障就立刻交回主循环, 而邻居的 uk 恰恰是在主循环
  //   这段 rate.sleep() 里到达的 ⇒ 它要等下一个 5 ms 网格才被 spin_some 收进来。自旋窗口把
  //   这个量化从 5 ms 压到 ~0.2 ms(探测间隔), 代价是一个周期最多 spin_wait_us 的 CPU。
  //   只在本车**使能中**才自旋: 未使能时采样永远收不齐, 自旋纯属空烧 CPU。
  void waitSpin()
  {
    if (spin_wait_us_ <= 0) return;          // 关闭 ⇒ 退回改动 5 的行为
    if (!kb_rev_flag_) return;
    const auto t0 = std::chrono::steady_clock::now();
    while (std::chrono::duration_cast<std::chrono::microseconds>(
             std::chrono::steady_clock::now() - t0).count() < spin_wait_us_) {
      if (!rclcpp::ok()) return;
      rclcpp::spin_some(this->get_node_base_interface());
      if (!rclcpp::ok()) return;             // 自旋期间收到停机信号 ⇒ 立刻交回(理由同 tick())
      if (canAdvance()) return;              // 数据到了 ⇒ 立刻回内循环接着推进
      // ★ 改动 6: 新节拍(下一拍的快照)**到了**也立刻退出 —— 空闲期没有周期打开,
      //   canAdvance() 恒假, 不加这一条就会白烧满整个窗口。
      if (newTickPending()) return;
      std::this_thread::sleep_for(std::chrono::microseconds(200));
    }
  }

  // ★ 改动 6: 「有一条还没处理的新节拍」—— tick() 内循环与 waitSpin() 的早退判据。
  //   (tick_pending_ 由 DDS 回调线程写、主循环读; 与 tickOnce() 里原有的读取同一性质,
  //    不引入新的竞争面 —— 重复处理由 last_tick_idx_ 去重, 见 tickOnce ②)
  bool newTickPending() const
  {
    return tick_pending_ >= 0 && tick_pending_ != last_tick_idx_;
  }

  // 「现在再跑一次 tickOnce() 会不会推进」的只读探针 —— 判据与 advanceCycle() 的屏障逐字同源。
  bool canAdvance() const
  {
    if (!cycle_open_) return false;
    if (state_ == CycleState::kWaitSamples) {
      if (!wait_samples_) return true;       // snapshot 模式下不设采样屏障 ⇒ 随时可建 QP
      for (int j = 1; j <= N_; ++j) {
        if (j == car_id_) continue;
        if (sample_cyc_[j] != static_cast<int>(cycle_idx_)) return false;
      }
      return true;
    }
    if (state_ == CycleState::kIter) {
      for (int j = 1; j <= N_; ++j) {
        if (j == car_id_ || uk_flag_[j]) continue;
        if (uk_cyc_[j][k_self_] != static_cast<int>(cycle_idx_)) return false;
      }
      return true;
    }
    return false;
  }

  // 单步推进(原 tick() 的三段, 原样搬过来): ① 未使能发零; ② 新节拍 = 周期的唯一起点;
  // ③ 推进本周期(等采样 / 等邻居 uk / 迭代)。
  void tickOnce()
  {
    // ---------- ① 未使能: 持续发零(与旧版逐字相同: 每 tick 一条, 不依赖任何周期状态) ----------
    if (!kb_rev_flag_) {
      if (cycle_open_) closeCycle(this->now().seconds());
      // 未使能期间的节拍**直接丢掉**(不补、不累积): "收到一次节拍算一个周期" ⇒ 使能后的第一拍
      // 一定是"下一拍", 而不是把停着的时候攒下的那一堆一次性补跑。
      tick_pending_ = -1;
      state_ = CycleState::kIdle;
      has_prev_ = false;        // 重新使能后第一拍仍按论文初值 v*(t_0) 动起来(见文件头)
      aim_stall_ = 0;           // 盲发守卫的账也一并清零
      v_safe_.linear.x = 0.0;
      v_safe_.linear.y = 0.0;
      v_safe_.linear.z = 0.0;
      vsafe_pub_->publish(v_safe_);
      return;
    }

    // ---------- ② 新节拍 = 周期的唯一起点(连发的多份副本靠序号去重) ----------
    if (tick_pending_ >= 0 && tick_pending_ != last_tick_idx_) {
      last_tick_idx_ = tick_pending_;
      const long cyc = tick_pending_;
      tick_pending_ = -1;
      last_tick_t_ = this->now().seconds();   // ★ 心跳上限的计时基准(见 feedIdleVsafe)
      onTickBoundary(cyc);
    }

    // ---------- ③ 推进本周期 ----------
    advanceCycle();
  }


private:
  // ==========================================================================
  // 固定采样周期状态机(本副本新增; 全部说明见文件头「本副本改动」)
  //
  // 一个节拍的顺序(onTickBoundary): 收上一周期 → 采本拍位姿 → **下发上一周期的 μ** →
  // 开本周期(广播带周期号的采样)。本周期内(advanceCycle): 等齐所有采样 → 建 QP 发 uk[0]
  // → 逐层等齐邻居的 uk[k] → 更新 → 发 uk[k+1] ... M 层算完就停着等下一拍。
  // ==========================================================================

  // 新节拍到达 = 新的采样时刻。做的事顺序不能换:
  //   a) 收上一周期: 没迭代满 M 层就被本拍打断 ⇒ 用**当前**的 μ 收尾(写周期统计, 下拍下发);
  //   a') ★ 采本拍位置: **统一位置快照**(见文件头) —— 把节拍消息里那 N 台车的位置原样写进
  //       car_pose_[1..N]。**不做任何补偿**(t_cal 前馈在 snapshot 模式下已关闭): 六台车收到的
  //       是同一串字节 ⇒ 谁和谁相连的判断逐位相同。
  //   b) 算本拍的 v*(t_k) —— 用刚写进去的自身位置;
  //   c) **下发**: 有上一周期就下发它的 μ(零阶保持); 没有(第一拍)就下发 v*(t_0) —— 即论文的
  //      v_i(t_0) = v*_i(t_0)(用户 2026-09-16 明确要求"使能后第一个周期就按 P 控制器初值动起来");
  //   d) 开新周期。
  void onTickBoundary(long cyc)
  {
    const double t_now = this->now().seconds();
    if (cycle_open_) closeCycle(t_now);      // a) 上一周期被本拍打断 ⇒ 就地收尾
    cycle_idx_ = cyc;

    // 没有 /Target_pose(还不知道去哪、也不知道 N)⇒ 本拍不开周期、**什么都不发**。
    // 不发 = 底盘桥 0.4 s 的看门狗到点停车 —— 这是本架构选定的失效模式: 停, 而不是盲跑。
    if (!targetpose_flag_) {
      state_ = CycleState::kIdle;
      has_prev_ = false;
      return;
    }

    if (snapshot_mode_) {
      // a') 位置只有一个来源: 地面站在本拍打给所有人的那份快照。
      if (!applySnapshot()) {
        state_ = CycleState::kIdle;
        has_prev_ = false;
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
          "本拍快照里有车位置无效(刚体被遮挡 / 地面站位姿流断了)⇒ 整拍丢弃、不下发, 等底盘桥"
          "看门狗停车(见 car_agent.cpp 文件头)");
        return;
      }
    } else if (!selfPoseFresh(t_now)) {
      // 老路径(仅 snapshot:=false 时): 自身位姿来自本车订的 natnet, 邻居位置来自它们的采样。
      state_ = CycleState::kIdle;
      has_prev_ = false;
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "自身位姿超过 %.2f s 没更新(刚体被遮挡 / 地面站位姿流断了)⇒ 本拍不下发, 等底盘桥"
        "看门狗停车(见 car_agent.cpp 文件头)", pose_stale_s_);
      return;
    }

    computeAim();                            // b) u_aim_ = v*(t_k)

    if (has_prev_) {
      applyHeldVelocity();                   // c) 上一周期算出的 μ(零阶保持 + 一拍延迟)
    } else {
      applyVelocity(u_aim_[0], u_aim_[1]);   //    第一拍: 论文 v_i(t_0) = v*_i(t_0)
      RCLCPP_INFO(this->get_logger(),
        "第一拍(节拍 #%ld): 按论文初值 v(t_0)=v*(t_0) 下发 u_aim=(%.4f, %.4f) m/s",
        cyc, u_aim_[0], u_aim_[1]);
    }
    has_prev_ = true;

    openCycle(t_now);                        // d)
  }

  // 开一个新周期: 只做记账 + 广播自身采样, 重活留给 advanceCycle()。
  void openCycle(double t_start)
  {
    cycle_open_ = true;
    cycle_t_start_ = t_start;
    cycle_levels_ = 0;
    n_active_ = 0;
    g2_self_ = 0.0f;
    link_mask_ = -1;                // 本周期还没建 QP ⇒ 连接关系未知(见 openCycleLog 的 mask 列)
    k_self_ = -1;                   // 还没进任何一层
    u_[0] = u_aim_[0];              // u 的起点 = v*(t_k)(论文 u(τ_{k,0}) 的初值)
    u_[1] = u_aim_[1];
    u_hold_[0] = u_aim_[0];         // 本周期一层都没算出来时, 下拍下发的就是 v*(t_k)
    u_hold_[1] = u_aim_[1];
    allocUk();                      // uk 历史清空(哨兵), uk_self_* 清空
    uk_cyc_.assign(N_ + 1, std::vector<int>(max_iter_ + 1, -1));   // 周期号标签一并清掉
    sample_cyc_.assign(N_ + 1, -1);
    uk_flag_.assign(N_ + 1, false);
    g2_nei_.assign(N_ + 1, 0.0f);
    g2_nei_cyc_.assign(N_ + 1, -1);
    lambda_.assign(N_ + 1, lambda_default_);   // 每个采样时刻从 λ 初值冷启动(与旧版轮末一致)
    lambda_self_ = {0.0f, 0.0f, 0.0f, 0.0f};
    sample_cyc_[car_id_] = static_cast<int>(cycle_idx_);
    publishSample();                // 本拍自身采样立即广播(不等分频)
    sample_tick_ = 0;
    block_t0_ = -1.0;               // ★ 改动 B: 本层的"卡住计时器"复位(见 advanceCycle)
    last_resend_t_ = -1.0;
    n_resend_ = 0;                  // ★ 诊断计数(写进 cycle 日志; 上一拍的行已在 closeCycle 里写完)
    n_req_ = 0;
    n_rep_ = 0;
    state_ = CycleState::kWaitSamples;
    round_no_ = cycle_idx_;         // carN_step.txt 第 1 列 = 地面站节拍号(六车同值, 跳号=漏收)
  }

  // 推进本周期。**严格同步**(用户 2026-09-16 拍板): 缺任何一份"本拍"的数据就停在该处,
  // 绝不用旧值顶替。迭代满 max_iter 层 ⇒ closeCycle() 收工, 停着等下一个节拍(不提前下发)。
  void advanceCycle()
  {
    if (!cycle_open_) return;

    if (state_ == CycleState::kWaitSamples) {
      // ★ snapshot 模式(wait_samples=false, 默认): **不等采样**。位置已经在本拍的地面站快照里
      //   齐了(applySnapshot 已把 N 台车全写进 car_pose_), 再去等邻居自己广播的采样是白等一个
      //   RTT, 而本架构里邻居的采样此刻已经**不含位置信息**(sampleCb 在 snapshot 模式下只记
      //   周期号)⇒ 等它既无必要也无意义。Δt=10 ms 时这一个 RTT 就是一整个周期。
      // 老路径(wait_samples=true, 仅诊断用): 收齐所有参与车带本拍周期号的采样才建 QP。
      if (!wait_samples_) {
        if (sampleDue()) publishSample();   // 仍按分频广播一份: "我还活着"的证据(见文件头)
        buildQp();
        return;
      }
      for (int j = 1; j <= N_; ++j) {
        if (j == car_id_) continue;
        if (sample_cyc_[j] != static_cast<int>(cycle_idx_)) {
          if (sampleDue()) publishSample();    // 等的同时重发自己的采样(节流)
          return;
        }
      }
      buildQp();
      return;
    }

    if (state_ == CycleState::kIter) {
      // 屏障: 本层要等所有**活跃**邻居那一层的 uk(不活跃链路本来就不在 G_i 里, 不等)。
      for (int j = 1; j <= N_; ++j) {
        if (j == car_id_ || uk_flag_[j]) continue;
        if (uk_cyc_[j][k_self_] != static_cast<int>(cycle_idx_)) {
          // 等超过 stall_resend_ms_ 没进展就重发自己的 uk —— 只补"两边互等"那一种(单边丢包
          // 由下面的改动 B0 负责), 不承担"防死锁"职责(本架构下每拍强制开新周期, 不可能全队
          // 永久卡死, 见文件头)。
          // ★ 改动 B1(2026-09-20, 见文件头「改动 B」): 判据从**主循环拍数**改成**真实时间**。
          //   原来 `wait_ticks_ * 1000 >= stall_resend_ms_ * loop_hz_` 假定每拍 1/loop_hz = 5 ms,
          //   而等待期每一拍实际烧掉整个 spin_wait_us 窗口(真机 8 ms)> 5 ms
          //   ⇒ stall_resend_ms=30 实际要 ~50 ms 才发一次(实测尖峰 45~60 ms, 与 30 对不上)。
          const double t_now = this->now().seconds();
          if (block_t0_ < 0.0) {              // 本层第一次发现缺口 ⇒ 起两个计时器
            block_t0_ = t_now;
            last_resend_t_ = t_now;
          }
          if ((t_now - last_resend_t_) * 1000.0 >= static_cast<double>(stall_resend_ms_)) {
            resendUk();
            last_resend_t_ = t_now;
            ++n_resend_;                      // 诊断计数(写进 cycle 日志; 不参与控制)
          }
          // ★ 改动 B0(2026-09-20, 见文件头「改动 B」): 收方主动补 —— 卡超过 uk_req_ms 就
          //   **点名**向缺的那一台要**那一层**。原机制只有发方补, 单边丢包时被卡的车再怎么
          //   重发自己的 uk 也拿不到别人的那一条(结构上治不了)。
          if (uk_req_ms_ >= 0.0 && (t_now - block_t0_) * 1000.0 >= uk_req_ms_) {
            requestUk(j, k_self_);
          }
          return;
        }
      }
      iterateStep();                             // 齐了 ⇒ 做这一层的 λ/u 更新
    }
  }

  // 本拍的标称控制输入 v*(t_k) = P 控制器 + 圆盘限幅(与旧版 k_self_==0 分支逐字相同)。
  void computeAim()
  {
    u_aim_[0] = Kp_ * (target_x_ - car_pose_[car_id_].position.x + vr_x_);
    u_aim_[1] = Kp_ * (target_y_ - car_pose_[car_id_].position.y + vr_y_);
    circleLimit(u_aim_[0], u_aim_[1], limit_velocity_);
  }

  // k=0: 由本拍位置建 QP(约束行 Ab_、活跃链路 uk_flag_、|G_i|²), 并把 uk[0] **立即**发出去。
  // 与旧版的唯一差别是"立即发" —— 旧版要等下一个 tick 网格再发, 白白多 ~5 ms/层。
  void buildQp()
  {
    u_[0] = u_aim_[0];
    u_[1] = u_aim_[1];
    float m00 = 0.0f, m01 = 0.0f, m11 = 0.0f;
    int active = 0;
    for (int j = 1; j <= N_; ++j) {                       // 构建约束(与旧版逐字相同)
      if (j == car_id_) continue;
      const float dx = car_pose_[car_id_].position.x - car_pose_[j].position.x;
      const float dy = car_pose_[car_id_].position.y - car_pose_[j].position.y;
      float dist = norm2d(dx, dy);
      // 两车位置完全重合时方向无定义(旧版会算出 inf/NaN 并顺着 uk 广播出去, 污染全队)。
      // 这里把 dist 钳到一个极小正数: 结果有限、可复现, 且 dist ≈ 0 ⇒ 约束被大幅违反 ⇒
      // 参数仍是"要它们分开"。真出现这条 WARN 说明位姿有问题, 不是正常工况。
      if (dist < 1e-3f) {
        RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
          "car%d 与 car%d 的间距 %.4f m 过小(位姿异常?), 方向按钳位值计算", car_id_, j, dist);
        dist = 1e-3f;
      }
      Ab_[j][0] = dx * (1.0f / dist);
      Ab_[j][1] = dy * (1.0f / dist);
      Ab_[j][2] = dist - Ds_;
      if (Ab_[j][2] > communication_) { uk_flag_[j] = true; }   // 过远, 不参与迭代
      if (Ab_[j][2] > 0) { Ab_[j][2] = K_a_ * Ab_[j][2]; }
      else               { Ab_[j][2] = K_b_ * Ab_[j][2]; }
      if (!uk_flag_[j]) {                                       // 活跃链路才进 N_i(t_k)
        m00 += Ab_[j][0] * Ab_[j][0];
        m01 += Ab_[j][0] * Ab_[j][1];
        m11 += Ab_[j][1] * Ab_[j][1];
        ++active;
      }
    }
    g2_self_ = g2FromDirectionSum(m00, m01, m11);   // 本轮自己的 |G_i|²(见文件头)
    n_active_ = active;
    // ★ 连接关系位掩码(写进 carN_cycle.txt 的 mask 列, 见 openCycleLog 的表头):
    //   这一刻的 A_ij / active 集合就是本车的"谁和谁相连"判断, 直接编码成整数 —— 同一个 cycle
    //   号下六台车的 mask 必须逐位相同(对称性: 我对你的位, 必须等于你对我的位)。
    //   六车最多 8 车 ⇒ 8 位够用。
    link_mask_ = 0;
    for (int j = 1; j <= N_; ++j) {
      if (j == car_id_ || !uk_flag_[j]) link_mask_ |= (1 << (j - 1));
    }
    k_self_ = 0;
    uk_self_x_[0] = u_[0];        // 本层重发用(见 resendUk)
    uk_self_y_[0] = u_[1];
    publishUk(u_[0], u_[1], 0);   // **立即**发 uk[0]: 邻居每一层都在等它, 早发 = 本层早一个网格
    state_ = CycleState::kIter;
    block_t0_ = -1.0;             // ★ 改动 B: 第 0 层的屏障等待从这里开始重新计时
  }

  // 完成一层的对偶更新(λ 更新 → λ_self 更新 → u 更新), 数学与旧版逐字相同;
  // 完事把本层结果**立即**发出去(uk[k_self_]), 消掉旧版"等下一个 tick 网格"的 ~5 ms/层。
  void iterateStep()
  {
    for (int j = 1; j <= N_; ++j) {                       // lambda 更新
      if (j == car_id_ || uk_flag_[j]) continue;
      // 步长 = 论文 W⁻¹ 的链路分量 2/(|G_i|²+|G_j|²); const 模式退回旧常数 τ_λ(见文件头)
      const float step = linkStep(j);
      lambda_[j] = std::max(0.0f, lambda_[j] - step *
        (Ab_[j][0] * (u_[0] - uk_[j][k_self_][0]) +
         Ab_[j][1] * (u_[1] - uk_[j][k_self_][1]) + Ab_[j][2]));
    }
    // lambda_self 更新(轴速度限幅对偶, car.cpp:259-283);步长 = 论文 2/|G_i|²
    const float step_self = selfStep();
    if (u_[0] > limit_velocity_) {
      lambda_self_[0] = std::max(0.0f, lambda_self_[0] + step_self * (u_[0] - limit_velocity_));
      lambda_self_[1] = 0.0f;
    } else if (u_[0] < -limit_velocity_) {
      lambda_self_[0] = 0.0f;
      lambda_self_[1] = std::max(0.0f, lambda_self_[1] - step_self * (u_[0] + limit_velocity_));
    }
    if (u_[1] > limit_velocity_) {
      lambda_self_[2] = std::max(0.0f, lambda_self_[2] + step_self * (u_[1] - limit_velocity_));
      lambda_self_[3] = 0.0f;
    } else if (u_[1] < -limit_velocity_) {
      lambda_self_[2] = 0.0f;
      lambda_self_[3] = std::max(0.0f, lambda_self_[3] - step_self * (u_[1] + limit_velocity_));
    }
    u_[0] = u_aim_[0];                                    // u 更新
    u_[1] = u_aim_[1];
    for (int j = 1; j <= N_; ++j) {
      if (j == car_id_ || uk_flag_[j]) continue;
      u_[0] = u_[0] + 0.5f * (lambda_[j] * Ab_[j][0]);
      u_[1] = u_[1] + 0.5f * (lambda_[j] * Ab_[j][1]);
    }
    u_[0] = u_[0] - 0.5f * lambda_self_[0] + 0.5f * lambda_self_[1];
    u_[1] = u_[1] - 0.5f * lambda_self_[2] + 0.5f * lambda_self_[3];

    const int k_done = k_self_;          // ★ 改动 7: 本层号 —— 下面 ++ 之后它就不是"本层"了,
                                         //   所以日志改到最后写(先把 uk 发出去), 层号显式传入
    ++k_self_;
    uk_self_x_[k_self_] = u_[0];         // 本层结果存档(重发用; 与下面的 publishUk 配对)
    uk_self_y_[k_self_] = u_[1];
    u_hold_[0] = u_[0];                  // 本周期到此为止的 μ: 算满 M 层就是最终 μ, 被打断
    u_hold_[1] = u_[1];                  //   就是"当前值"(下拍下发这一个, 见文件头)
    ++cycle_levels_;
    block_t0_ = -1.0;            // ★ 改动 B: 下一层的屏障等待从这里重新计时
    last_resend_t_ = -1.0;

    if (k_self_ >= max_iter_) {
      // ★ 本副本新增(见文件头「轮次标志位」): **一整轮跑满 M 层** ⇒ 向地面站报轮号。
      //   放在 closeCycle 之前 —— 先把标志位推出去(地面站那边正等它凑齐六份), 再去做写文件
      //   收尾(有 I/O)。晚一拍报也不影响正确性(屏障只认"收齐"), 只是白白多等一个文件写。
      publishRoundDone();
      writeLogRow(k_done);               // ★ 改动 7: 日志在**发送之后**(理由见下)
      closeCycle(this->now().seconds()); // M 层迭代完 ⇒ 本周期收工, 停着等下一拍
    } else {
      publishUk(u_[0], u_[1], k_self_);  // 立即发本层结果, 不等下一个 tick
      // ★ 改动 7(2026-09-19): 日志**挪到 publishUk 之后** —— 原来它卡在"本层算完"和"把 uk
      //   发给全队"之间, 全队每层都在等这条 uk ⇒ 本地写日志(格式化 + 两次 syscall)直接进
      //   全队的层周期, 而且是**最慢那台**说了算。同时把 std::endl 改成 '\n'(不再每行 flush),
      //   每轮结束在 closeCycle 里统一 flush 一次。
      writeLogRow(k_done);
    }
  }

  // 一个采样周期的收尾: 迭代满 M 层、或被下一个节拍打断, 都走这里(写一行周期统计)。
  void closeCycle(double t_end)
  {
    if (!cycle_open_) return;
    cycle_open_ = false;
    state_ = CycleState::kIdle;
    if (cycle_log_.is_open()) {
      cycle_log_ << cycle_idx_ << " "
                 << std::fixed << std::setprecision(3) << cycle_t_start_ << " " << t_end << " "
                 << std::setprecision(1) << (t_end - cycle_t_start_) * 1000.0 << " "
                 << cycle_levels_ << " " << n_active_ << " "
                 << std::setprecision(5) << u_hold_[0] << " " << u_hold_[1] << " "
                 << link_mask_ << " "
                 // ★ 改动 8(2026-09-19): 两个时刻戳, 用来把 21 ms 的拍周期拆开:
                 //   snap_recv = 本拍快照**抵达**的时刻(回调里打的)
                 //   report   = 本车把轮次标志位**推出去**的时刻(即跑满 M 层那一刻)
                 //   ⇒ 拍周期 = (snap_recv − 上一拍 t_start)【等拍/量化】 + (report − snap_recv)【真算】
                 << std::setprecision(6) << snap_recv_t_ << " " << report_t_ << " "
                 // ★ 改动 B(2026-09-20, 见文件头): 本拍的**恢复路径**计数 —— 三个都是 0
                 //   说明这一拍一次丢包/一次卡顿都没发生; 非零就说明 B1/B0 真被用上了。
                 << n_resend_ << " " << n_req_ << " " << n_rep_ << '\n';
    }
    // ★ 改动 7(2026-09-19): 三份日志都在**轮末**统一落盘一次。
    //   原来每行一个 std::endl(= 一次 write 系统调用, 且卡在"算完一层"和"发这一层 uk"之间)
    //   ⇒ 6 车 × 每轮 9 层 = 54 次刷盘全挤在全队的层周期里, 谁刷谁拖慢全队。改成 '\n' 缓冲后,
    //   这里一次性摊掉。代价: agent 被 kill -9 时最多丢最后一行(正常收尾/ctl 停止都会走到这)。
    log_.flush();
    step_log_.flush();
    cycle_log_.flush();
    if (cycle_levels_ == 0) {
      // 盲发守卫的账(见文件头): 本周期一层都没算出来 ⇒ 下拍要下发的是没经过避碰约束的 v*。
      if (++aim_stall_ == aim_stall_cycles_eff_) {
        RCLCPP_WARN(this->get_logger(),
          "连续 %ld 个周期没有任何迭代进展(邻居采样/uk 一直没到齐)⇒ 手上只剩未经避碰约束的 "
          "v*, 改发零停车(盲发守卫, 见 car_agent.cpp 文件头)", aim_stall_);
      }
    } else {
      if (aim_stall_ >= aim_stall_cycles_eff_) {
        RCLCPP_INFO(this->get_logger(), "迭代恢复(本周期完成 %d 层), 盲发守卫解除", cycle_levels_);
      }
      aim_stall_ = 0;
    }
    prev_levels_ = cycle_levels_;
  }

  // 下发上一周期算出的 μ(零阶保持, 保持到下一个节拍)。带盲发守卫。
  void applyHeldVelocity()
  {
    if (aim_stall_ >= aim_stall_cycles_eff_) {
      // 盲发守卫(见文件头): 连续 aim_stall_cycles 个周期一次迭代都没完成 ⇒ 手上这个值就是
      // 没经过避碰约束的 v*, 一直在发等于无约束盲走。改发零停车; 哪一周期有进展(closeCycle
      // 里清零)立刻自动恢复 —— 不锁死, 数据一回来就继续。
      v_safe_.linear.x = 0.0;
      v_safe_.linear.y = 0.0;
      v_safe_.linear.z = 0.0;
      vsafe_pub_->publish(v_safe_);
      return;
    }
    applyVelocity(u_hold_[0], u_hold_[1]);
  }

  // 把世界系速度下发成车体系指令(与旧版 k_self_==max_iter_ 分支逐字相同; 见文件头「真机适配」)
  void applyVelocity(float vx, float vy)
  {
    last_u_[0] = vx;    // t_cal 延迟前馈用的是"当前正在执行的速度"(见 selfPoseCb)
    last_u_[1] = vy;
    const float wu0 = correctpi3_ * vx;      // legacy 镜像参数(正常车 1.0, 镜像车 -1.0)
    const float wu1 = vy;
    const double ya = yaw_sign_ * car_pose_[car_id_].orientation.z +
                      heading_offset_deg_ * M_PI / 180.0;
    const float c = std::cos(ya), s = std::sin(ya);
    v_safe_.linear.x = vsafe_scale_ * (c * wu0 + s * wu1);    // cm/s
    v_safe_.linear.y = vsafe_scale_ * (-s * wu0 + c * wu1);
    v_safe_.angular.z = yaw_gain_ * (0.0f - car_pose_[car_id_].orientation.z);
    vsafe_pub_->publish(v_safe_);
  }

  // ★ 轮次标志位(本副本新增, 见文件头): 每**跑满一整轮**(M 层对偶迭代)向地面站报一次轮号。
  //   一轮只发一条 —— 地面站按轮号取最大, 重复/乱序/迟到全都幂等。**被打断的轮次不发**:
  //   "完成一轮迭代"就是字面意思(用户语义), 只跑了 3/9 层不算。若因此让地面站永远等不齐,
  //   由 tick_host 的屏障超时兜底(见 tick_host.cpp 文件头)。
  void publishRoundDone()
  {
    std_msgs::msg::Int64 m;
    m.data = cycle_idx_;        // 轮号 = 本轮收到的那条节拍的序号(六车同源同值 ⇒ 直接可比)
    round_flag_pub_->publish(m);
    report_t_ = this->now().seconds();   // ★ 改动 8: 「本车跑满 M 层」的时刻(写入 cycle 日志)
    ++n_round_done_;
    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
      "轮次标志位: 第 %ld 轮跑满 %d 层 → 已报地面站(累计 %ld 条); 本车停着等下一拍"
      "(地面站要收齐六台才发)", cycle_idx_, cycle_levels_, n_round_done_);
  }

  // 自身采样广播: position.x/y = 位置, **position.z = 周期号**(协议字段, 见文件头)。
  void publishSample()
  {
    geometry_msgs::msg::Pose p = car_pose_[car_id_];
    p.position.z = static_cast<float>(cycle_idx_);
    samples_pub_->publish(p);
  }

  // 自身位姿是否可信(见文件头「停, 而不是盲跑」)
  bool selfPoseFresh(double t_now) const
  {
    return self_pose_valid_ && (t_now - last_selfpose_t_) <= pose_stale_s_;
  }

  // ★ 统一位置快照落地(本副本核心改动, 见文件头): 把节拍消息 poses[1..N] 里的 N 台车位置
  //   原样写进 car_pose_[1..N], 一个数都不改(**没有 t_cal 前馈补偿**, 见 selfPoseCb)。
  //
  //   为什么先全查再全写: 只要有**任何一台车**的位置无效, 就整拍丢弃 —— 若允许"半新半旧",
  //   不同车会因为各自收到的快照不同而写出**不同**的位置数组, 那正是本改动要消灭的东西。
  //
  //   返回 false ⇒ 调用方本拍不开周期、不下发(停, 而不是盲跑)。
  bool applySnapshot()
  {
    const auto& ps = tick_pending_poses_;
    if (static_cast<int>(ps.size()) < N_ + 1) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
        "快照只有 %zu 个槽, 本车需要 %d 个(N=%d)—— 节拍源与 n_cars 不一致?", ps.size(), N_ + 1, N_);
      return false;
    }
    for (int j = 1; j <= N_; ++j) {
      if (ps[j].orientation.w < 0.5) return false;   // 该车位姿缺失/过期 ⇒ 整拍作废
    }
    for (int j = 1; j <= N_; ++j) {
      car_pose_[j].position.x = static_cast<float>(ps[j].position.x);
      car_pose_[j].position.y = static_cast<float>(ps[j].position.y);
      car_pose_[j].position.z = 0.0f;                // 那一格是协议用的, 不是位置
      car_pose_[j].orientation.z = static_cast<float>(ps[j].orientation.z);   // yaw
      car_pose_[j].orientation.w = 1.0f;
    }
    // 自身也在快照里 ⇒ 位姿可信期由快照刷新(与自订 natnet 那一路彻底解耦)
    last_selfpose_t_ = this->now().seconds();
    self_pose_valid_ = true;
    have_snapshot_ = true;
    return true;
  }

  // 节拍回调: **只暂存**(周期序号 + 整条位置快照), 真正的动作全在 tick() 里做(状态机只在
  // 一处推进)。连发的多份副本靠序号去重 —— 同序号只认第一条, 所以连发对算法没有副作用。
  // ★ 序号与位置取自**同一条消息** ⇒ 不存在"位置是这一拍的、序号是上一拍的"这种错位。
  void tickCb(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    if (msg->poses.size() < 1) return;
    if (!tick_seen_) {          // 第一条节拍: 核一遍布局版本与车数(版本对不上就当场说清楚)
      tick_seen_ = true;
      const double layout = msg->poses[0].orientation.w;
      const int n_snap = static_cast<int>(msg->poses[0].position.y);
      if (std::abs(layout - 1.0) > 1e-9) {
        RCLCPP_ERROR(this->get_logger(),
          "节拍消息的**布局版本 = %.1f**(本节点只认 1.0 = 快照版 PoseArray)⇒ 节拍源与车端代码"
          "不是同一套, 位置将全部无效、车不会动。请统一 tick_host 与 car_agent 的版本。", layout);
      }
      if (n_snap != N_ && n_snap > 0) {
        RCLCPP_WARN(this->get_logger(),
          "节拍快照带 %d 台车, 本车 N=%d(来自 /Target_pose)⇒ 以 N 为准取 poses[1..N]",
          n_snap, N_);
      }
      RCLCPP_INFO(this->get_logger(),
        "收到第一条节拍: 周期号 %ld, 快照 %zu 槽(%d 台车), Δt=%.4f s, 布局版本 %.1f",
        static_cast<long>(msg->poses[0].position.x), msg->poses.size(), n_snap,
        msg->poses[0].position.z, layout);
    }
    tick_pending_ = static_cast<long>(msg->poses[0].position.x);
    tick_pending_poses_ = msg->poses;          // 车 1..N 的位置在 poses[1..N]
    snap_recv_t_ = this->now().seconds();      // ★ 改动 8: 本拍快照抵达时刻(写入 cycle 日志)
    // Δt 由地面站在元数据槽里给出(poses[0].position.z): 盲发守卫按它把"秒"换算成"周期数"。
    const double dt = msg->poses[0].position.z;
    if (dt > 0.0 && aim_stall_cycles_ <= 0) {
      const int n = static_cast<int>(std::lround(aim_stall_s_ / dt));
      aim_stall_cycles_eff_ = std::max(1, n);
    }
  }

  // ---------- 回调 ----------

  // 对应 car.cpp:66-90 + car1.cpp:66-84;槽位真值表见计划文档 §6
  void targetPoseCb(const geometry_msgs::msg::PoseArray::SharedPtr msg)
  {
    if (msg->poses.size() < 2 || static_cast<size_t>(car_id_) > msg->poses.size()) return;
    if (!targetpose_flag_) {
      target_x_ = msg->poses[car_id_ - 1].position.x;
      target_y_ = msg->poses[car_id_ - 1].position.y;
      N_ = std::clamp(static_cast<int>(msg->poses[0].position.z), 1, n_agents_max_);
      lambda_default_ = msg->poses[0].orientation.x;   // car1.cpp:71(ws5 硬编码 0,主机写入同为 0)
      tau_lambda_ = msg->poses[0].orientation.y;       // car1.cpp:72(ws5 硬编码 0.4,主机写入同为 0.4)
      Ds_ = msg->poses[0].orientation.z;
      communication_ = msg->poses[0].orientation.w;
      t_cal_ = msg->poses[1].position.z;
      K_a_ = msg->poses[1].orientation.x;              // car1.cpp:76(ws5 硬编码 3,主机写入同为 3)
      limit_velocity_ = msg->poses[1].orientation.z;
      if (maxiter_slot_ == "w") {
        // ws5/前馈主机配对: MAX_iter 在 .w;无 K_b 概念 -> 两侧 K_a(ws5 car.cpp:235-236 行为)
        max_iter_ = static_cast<int>(msg->poses[1].orientation.w);
        K_b_ = K_a_;
      } else {
        // ground.cpp/ground-ws 配对(默认): Maxiter 在 .y;car1.cpp 将其读作 K_b ——
        // 旧配对中 K_b 恒等于 Maxiter(5),此处同值处理
        max_iter_ = static_cast<int>(msg->poses[1].orientation.y);
        K_b_ = msg->poses[1].orientation.y;
      }
      if (max_iter_ < 1) max_iter_ = max_iter_fallback_;
      if (K_b_override_ >= 0.0f) K_b_ = K_b_override_;

      lambda_ = std::vector<float>(N_ + 1, lambda_default_);
      allocUk();
      // 周期号标签容器随 N_ / max_iter_ 定尺(见文件头); 每个周期 openCycle() 还会再清一次。
      sample_cyc_.assign(N_ + 1, -1);
      g2_nei_cyc_.assign(N_ + 1, -1);
      uk_cyc_.assign(N_ + 1, std::vector<int>(max_iter_ + 1, -1));
      targetpose_flag_ = true;
      RCLCPP_INFO(this->get_logger(),
        "Car %d 收到实验参数: N=%d MAX_iter=%d Ds=%.2f comm=%.2f t_cal=%.3f K_a=%.1f K_b=%.1f "
        "Limit=%.2f tau=%.2f", car_id_, N_, max_iter_, Ds_, communication_, t_cal_,
        K_a_, K_b_, limit_velocity_, tau_lambda_);
    } else {
      if (target_update_mode_ == "latch_first") return;   // ground-ws 版行为: 目标锁存首帧
      // every_message(默认, ws5 car.cpp:84-89): 持续更新目标(运动预瞄点由此被跟踪)
      target_x_ = msg->poses[car_id_ - 1].position.x;
      target_y_ = msg->poses[car_id_ - 1].position.y;
      if (read_vr_) {
        // vr 前馈: 与 ground.cpp 配套时 o.x/o.y 恒 0(惰性);与前馈主机配套时为切向速度
        vr_x_ = msg->poses[car_id_ - 1].orientation.x;
        vr_y_ = msg->poses[car_id_ - 1].orientation.y;
      }
    }
  }

  void keyCb(const std_msgs::msg::Char::SharedPtr msg)   // 对应 car.cpp:92-100
  {
    switch (msg->data) {
      case UP:    { setEnabled(true); break; }
      case ENTER: { setEnabled(true); break; }
      case BACKSPACE: { kb_rev_flag_ = false; break; }
      default: break;   // 方向键等不再用作硬编码目标覆盖(见计划 §9)
    }
  }

  // 2026-09-15: 使能(ENTER/UP) = 一次新实验开始 ⇒ **清空迭代日志, 从头记录**。
  //   以前 carN.txt 只在 agent 启动时 trunc 一次, 而 agent 常常连着跑几小时(演示前的空转
  //   + 上一次实验 + 本次实验都堆在一个文件里 —— 实测一次 27 s 的演示只占全文 3%, 第一次
  //   收集时单文件已到 23 万行), 没法直接拿来分析。
  //   ⚠ 只在「未使能 → 使能」这一跳清空: 已在使能状态时按 ↑/↓/←/→ 不清空(↑ 兼作"切到上组"),
  //     所以一组实验中途换目标组不会丢数据; 反过来, 按过 BACKSPACE 再按 ENTER/↑ 会被当成新实验。
  void setEnabled(bool on)
  {
    if (on && !kb_rev_flag_) {
      round_no_ = 0;   // 轮次序号按「一次实验」重新从 0 计(carN_step.txt 的第 1 列)
      if (log_.is_open()) {
        log_.close();
        openLog();   // openLog 用 std::ios::out|trunc 打开 ⇒ 清零, 从本次实验重记
        RCLCPP_INFO(this->get_logger(),
                    "使能: 迭代日志已清空, 本次实验从头记录(log_file=%s)", log_file_.c_str());
      }
      if (step_log_.is_open()) {   // 动态步长轨迹同样「一次实验一份」(见文件头)
        step_log_.close();
        openStepLog();
      }
      if (cycle_log_.is_open()) {  // 采样周期统计同样「一次实验一份」(本副本新增)
        cycle_log_.close();
        openCycleLog();
      }
    }
    kb_rev_flag_ = on;
  }

  // 自位姿(新解算方法,对应 car.cpp:102-113;坐标变换换用 natnet_pose_math.hpp)
  // 本副本: 去掉了"每轮只采一次"的两道门(update_selfpose_ / processing_)—— 位姿每来一帧就
  // 刷新,**采样时刻**由 /Sync_tick 决定(节拍到的那一 tick 取当时最新的一帧, 见文件头)。
  void selfPoseCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    // ★ snapshot 模式: 这个回调**只当活体探测用**, 一个位置都不写。
    //   理由(见文件头): 位置的一致性只能来自**唯一发布者**。本回调的到达时刻在每台车上
    //   各不相同, 写进去就会让"car2 在 car1 眼里"和"car2 在 car5 眼里"取到不同时刻的样本,
    //   进而让两台车对同一条链路是否相连给出不同判断 —— 那正是本副本要消灭的东西。
    //   (订阅本身保留: 地面站断了这一路会在 tick_host 侧表现为快照位姿无效, 这里也能看到流。)
    if (snapshot_mode_) return;
    double xw = 0.0, yw = 0.0, yaw = 0.0;
    car_demo::natnetToWorld(*msg, xw, yw, yaw);
    // t_cal 延迟前馈补偿(老代码同样忽略消息时间戳,延迟按 t_cal 静态建模)
    car_pose_[car_id_].position.x = xw + t_cal_ * last_u_[0];
    car_pose_[car_id_].position.y = yw + t_cal_ * last_u_[1];
    car_pose_[car_id_].orientation.z = yaw;   // 供 vsafe angular.z = yaw_gain*(0-yaw) 使用
    last_selfpose_t_ = this->now().seconds();  // 位姿可信期计时(见 selfPoseFresh)
    self_pose_valid_ = true;
  }

  // 邻居采样(对应 car.cpp:115-121;越界(>N_ 运行时规模)的邻居消息忽略,避免旧版潜在越界)
  // 本副本: 不再按"接收方当时的状态"丢消息(processing_ 那道门正是旧架构死锁的根因之一),
  // 改成写进来 + 记下**周期号标签**; 屏障只认"标签 == 本车当前周期号"的采样 ⇒ 早到、重发、
  // 乱序都不会丢(见文件头「消息里怎么带周期号」)。
  void sampleCb(const geometry_msgs::msg::Pose::SharedPtr msg, int index)
  {
    if (index > N_) return;
    // ★ snapshot 模式: 位置**不从这里取**(同 selfPoseCb 的理由 —— 位置只有一个来源: 快照)。
    //   这里只记周期号标签: 采样屏障在 snapshot 模式下默认关闭(wait_samples=false, 见文件头),
    //   但标签留着 —— 打开 wait_samples 诊断时它立刻可用; 而且这份广播仍是"我还活着"的证据。
    if (snapshot_mode_) {
      sample_cyc_[index] = static_cast<int>(msg->position.z);
      return;
    }
    car_pose_[index] = *msg;
    car_pose_[index].position.z = 0.0f;        // 那一位是周期号标签, 不是位置(见文件头)
    sample_cyc_[index] = static_cast<int>(msg->position.z);
  }

  // 邻居决策变量(对应 car.cpp:123-130)
  // 本副本: 门控从"接收方当时的状态"(!processing_ / uk_flag_)改成**周期号标签** ——
  // 屏障只认"标签 == 本车当前周期号"的 uk, 早到的、重发的、上一拍迟到的都靠这个判, 不再丢。
  void ukCb(const geometry_msgs::msg::Pose::SharedPtr msg, int index)
  {
    // 故障注入(仅供离线自测): 新架构下"丢一条 uk"不再死锁, 只是让本周期少算若干层 ——
    // 但那种丢包是概率事件、现场要等很久才复现, 这里按 drop_uk_prob_ 主动丢, 几秒内必现。
    // 默认 0.0 ⇒ 真机行为与从前逐位一致(刻意放在门控之前: 模拟的是"这条消息根本没到")。
    if (drop_uk_prob_ > 0.0 && rng_u_(rng_) < drop_uk_prob_) {
      if (++dropped_uk_ % 500 == 0) {
        RCLCPP_INFO(this->get_logger(), "故障注入: 已丢弃邻居 uk %ld 条(drop_uk_prob=%.4f)",
                    dropped_uk_, drop_uk_prob_);
      }
      return;
    }
    if (index > N_) return;   // 越界保护(同旧版)
    const int k = static_cast<int>(msg->position.z);
    if (k < 0 || k > max_iter_) return;
    const int cyc = static_cast<int>(msg->orientation.y);   // 周期号标签(见文件头)
    if (cyc != static_cast<int>(cycle_idx_)) return;        // 不是本拍的 ⇒ 丢(严格同步: 不用旧值)
    uk_[index][k][0] = static_cast<float>(msg->position.x);
    uk_[index][k][1] = static_cast<float>(msg->position.y);
    uk_cyc_[index][k] = cyc;
    // 邻居的 |G_j|²(论文步长用, 见文件头): 每条 uk 都带, 直接覆盖。本层的屏障保证收到的是
    // 本拍的值(标签对上了)⇒ 不会是上一拍的残留。
    g2_nei_[index] = static_cast<float>(msg->orientation.x);
    g2_nei_cyc_[index] = cyc;
  }

  // ---------- 状态/工具 ----------

  void allocStateVectors()
  {
    car_pose_.resize(n_agents_max_ + 1);
    Ab_.assign(n_agents_max_ + 1, kAbZero);
    allocUk();
    lambda_.assign(n_agents_max_ + 1, 0.0f);
    g2_nei_.assign(n_agents_max_ + 1, 0.0f);
    uk_flag_.assign(n_agents_max_ + 1, false);
    // 本副本: 采样与 uk 各带一个周期号标签(见文件头), 初值 -1 = "没有本拍的数据"
    sample_cyc_.assign(n_agents_max_ + 1, -1);
    g2_nei_cyc_.assign(n_agents_max_ + 1, -1);
    uk_cyc_.assign(n_agents_max_ + 1, std::vector<int>(max_iter_ + 1, -1));
  }

  void allocUk()  // 对应 car.cpp:40/328(含 9.9f "not yet arrived" 哨兵)
  {
    uk_.clear();
    uk_.resize(N_ + 1);
    for (auto& v : uk_) v.assign(max_iter_ + 1, kUkSentinel);
    // 自己本轮算出的 uk 历史(等待期重发用, 见 resendUk())。随 allocUk() 一起复位,
    // 于是每轮的 uk 历史都是干净的 —— 永远不会把上一轮的值当成这一轮的发出去。
    uk_self_x_.assign(max_iter_ + 1, 0.0f);
    uk_self_y_.assign(max_iter_ + 1, 0.0f);
  }

  // 改进项②: 采样重发的节流闸门 —— 采样广播与 loop_hz 解耦。
  //
  // 原版在准备阶段(tick 里那两处)逐 tick 重发自身采样,重发频率 = loop_hz。这个重发本身
  // 是必需的(邻居的 sampleCb 在 processing_ 期间会丢弃,加上 UDP 丢包,单发不保证送达),
  // 但它让采样流量随 loop_hz 线性增长 —— 1000 Hz 时是 200 Hz 的 5 倍,而采样又恰好是
  // 集中在轮次边界上的突发流量,正是提 loop_hz 前必须先拆掉的那一项。
  //
  // 做法: 每 sample_divisor_ 次调用放行一次。divisor 由 loop_hz 与 sample_period_ms_ 算出,
  // 因此重发频率 ≈ 1000/sample_period_ms_ 次每秒,**与 loop_hz 无关**。
  //
  // 刻意用 tick 计数而不是时间阈值: rclcpp::Rate 是"绝对网格 + 追帧"语义,某一 tick 的
  // 工作超过周期后,后续 tick 会不睡直接连跑(实测 200 Hz 下也会发生),时间戳间隔因而
  // 可能远小于 1/loop_hz —— 按时间节流会在准备阶段(恰是 tick 工作最轻、最容易被追帧的
  // 时段)意外生效。计数式分频不含任何时间假设: divisor=1 时逐 tick 放行,与原版逐位等价。
  //
  // 刻意不做"内容去重"(位姿没变就不发): 重发的意义正是覆盖丢弃与丢包,静止的车停发
  // 会让邻居永远收不齐它的采样 —— 那是死锁,不是优化(同类教训见 ① 的实验)。
  // ⚠ 本副本: 触发点只剩"等采样"与"等本层 uk"两处(见 advanceCycle), 旧版那种"怕对方在
  //   processing_ 期间丢弃"的理由已随周期号标签消失(不再丢), 但 UDP 丢包仍在 ⇒ 重发照旧保留。

  // 重发本拍已经发过的 uk —— 既补 UDP 丢包, 也补"早发的 uk[0] 被周期号门丢掉"那一种(见下)。
  // ⚠ 旧版重发 uk[0]+uk[k_self_] 是为了绕过 ukCb 的 `!processing_` 门; 本副本把那条门换成了
  //   周期号标签, **但危险一模一样**: 一条在对方"开本拍之前"到达的 uk 照样会被丢掉, 而对方
  //   之后不会重发那一层。本副本最早只重发当前层, 实测就是被这一条卡住的(见 resendUk 里的 ★)。
  // ⚠ 必须走 publishUk(): 要带 |G_i|² 与周期号, 与首发逐位一致 —— 否则收到方退回常数步长。
  //   本架构下即使这条也补不上, 最坏只是本周期少算几层(下一拍强制开新周期), 不会出现旧架构
  //   那种"全队永久卡死"(见文件头)。
  void resendUk()
  {
    if (!cycle_open_ || k_self_ < 0 || k_self_ > max_iter_) return;
    // ★ 重发的是 **uk[0..k_self_] 全段**, 不是只重发当前层 —— 这不是保险, 是必需:
    //   相连的两台车"开本拍"的时刻不可能完全相同(各自卡在 1/loop_hz = 5 ms 的网格相位上)。
    //   先开的那台(领跑者)在**对方还没开本拍**时发出的 uk[0] 一定会被对方的周期号门
    //   (`cyc != cycle_idx_`, ukCb)丢掉; 而领跑者此后走到第 1 层就卡住等对方的 uk[0]
    //   (对方卡在第 0 层, 永远发不出 uk[1])⇒ 落后方缺的**只有领跑者的 uk[0]**,
    //   而只发当前层的话领跑者发的是 uk[1], 那一层永远补不上, 本拍就废了。
    //   症状(2026-09-19 实测, Δt=0.1 离线): 只要两车进互动半径, 领跑者每拍只算完 0~1 层、
    //   落后方一层都算不出(cycle 文件 levels 列 0/1 交替 / dur≈Δt), 车一顿一顿、
    //   最小间距掉到 0.40 m < Ds —— 与"节拍太短"的观感一模一样, 但改 Δt 治不了。
    // 发全段而不是只发 uk[0]: 中间某一层被 UDP 丢了也能自愈(段长 ≤ M = 9, 且只在等待期间才发)。
    // 对接收方是幂等的(ukCb 只覆盖同层同拍的值), 参数对不上时会被周期号门原样丢掉。
    for (int k = 0; k <= k_self_; ++k) {
      publishUk(uk_self_x_[k], uk_self_y_[k], k);
    }
  }

  // ==========================================================================
  // ★ 改动 B0(2026-09-20): uk 缺失的**收方主动补**(新增话题 /uk_req)
  //
  // 老机制只有一个方向: 发方**自己**卡住时重发自己的 uk(上面的 resendUk)。它只在"两边互等"
  // 时帮得上忙 —— 单边丢包(这条链路最常见的一种)时, 被卡的那台把自己那条 uk 重发一百遍
  // 也拿不到**别人的**那一条, 只能干等 stall_resend_ms。所以补上收方这一侧:
  //   卡在某层超过 uk_req_ms ⇒ **点名**向缺的那一台要**那一层** ⇒ 对方只要算过那一层就重发
  //   ⇒ 一条 uk 丢了的代价 = 一个往返 + 门槛(真机 ~12 ms), 而不是 30~50 ms。
  // ⚠ 三个上限把"白要"的带宽钉死: 门槛 uk_req_ms(正常层间隔只有 2~5 ms, 到不了门槛)、
  //   间隔 uk_req_period_ms、同一 (周期号,层号,车号) 最多 uk_req_max 次(对方真在后面时,
  //   请求一定没人答 —— 那是它的算力/链路慢, 不是丢包, 我们只能等)。
  // ⚠ 一次请求只点一台车(position.z = 被要的车号)⇒ 只有一台应答, 不会五个邻居各回一遍。
  // ⚠ 应答走 publishUk() ⇒ 与首发逐位同值(带 |G_i|² 与周期号), 收到方按 (周期号,层号)
  //   覆盖, 幂等; 周期号对不上时被 ukCb 的门原样丢掉(不会把旧拍的值顶进来)。
  // ==========================================================================
  void requestUk(int j, int k)
  {
    if (!cycle_open_ || k < 0 || k > max_iter_) return;
    const int cyc = static_cast<int>(cycle_idx_);
    if (req_cyc_ != cyc || req_k_ != k || req_j_ != j) {   // 换了目标 ⇒ 计数与节流窗口重来
      req_cyc_ = cyc;
      req_k_ = k;
      req_j_ = j;
      req_cnt_ = 0;
      req_t_ = -1.0;
    }
    if (req_cnt_ >= uk_req_max_) return;
    const double t_now = this->now().seconds();
    if (req_t_ > 0.0 && (t_now - req_t_) * 1000.0 < uk_req_period_ms_) return;
    uk_req_message_.position.x = static_cast<float>(cyc);    // 哪一拍
    uk_req_message_.position.y = static_cast<float>(k);      // 哪一层
    uk_req_message_.position.z = static_cast<float>(j);      // 向谁要
    uk_req_message_.orientation.x = static_cast<float>(car_id_);   // 谁在要(只作诊断)
    uk_req_pub_->publish(uk_req_message_);
    req_t_ = t_now;
    ++req_cnt_;
    ++n_req_;       // 诊断计数(写进 cycle 日志; 不参与控制)
  }

  // /uk_req 的应答端: 被点名、且**已经算过那一层**才回, 回的永远是**本拍那一层**的那条值。
  void ukReqCb(const geometry_msgs::msg::Pose::SharedPtr msg)
  {
    const int cyc = static_cast<int>(msg->position.x);
    const int k = static_cast<int>(msg->position.y);
    const int j = static_cast<int>(msg->position.z);
    if (j != car_id_) return;                                  // 不是点我的名(六台车都收这条广播)
    if (cyc != static_cast<int>(cycle_idx_)) return;           // 不是本拍(旧拍/早到的)⇒ 不回
    if (!cycle_open_ || k < 0 || k > k_self_ || k > max_iter_) return;  // 我还没算到那一层 ⇒ 无话可说
    const double t_now = this->now().seconds();
    if (rep_cyc_ == cyc && rep_k_ == k && (t_now - rep_t_) * 1000.0 < uk_req_period_ms_) {
      return;                                                  // 同拍同层刚回过 ⇒ 节流(防重复请求风暴)
    }
    publishUk(uk_self_x_[k], uk_self_y_[k], k);
    rep_cyc_ = cyc;
    rep_k_ = k;
    rep_t_ = t_now;
    ++n_rep_;       // 诊断计数
  }

  bool sampleDue()
  {
    if (++sample_tick_ >= sample_divisor_) {
      sample_tick_ = 0;
      return true;
    }
    return false;
  }

  // ---- 论文 W⁻¹(t_k) 的两个步长(见文件头) ----
  // 链路 (i,j) 的步长 2/(|G_i|²+|G_j|²): g2_self_ 是本轮的 |G_i|², g2_nei_[j] 是 j 广播来的。
  // 缺 g2_nei_[j](理论上被"收齐邻居 uk"的屏障排除:每条 uk 都带 |G_j|²)⇒ 该链路退回 τ_λ,
  // 并告警一次 —— 这是"不该发生"的路径, 所以要让它在日志里留下痕迹而不是静默降级。
  // 本副本多一道一致性检查: 取值前先确认那份 |G_j|² 是**本拍**的(周期号标签对上), 否则同样
  // 退回 τ_λ —— 严格同步下这永远成立, 写成判据是为了不把"未来的改动"变成静默位错。
  float linkStep(int j)
  {
    if (paper_step_ && g2_self_ > 0.0f && g2_nei_[j] > 0.0f &&
        g2_nei_cyc_[j] == static_cast<int>(cycle_idx_)) {
      return 2.0f / (g2_self_ + g2_nei_[j]);
    }
    if (paper_step_) {
      RCLCPP_WARN_ONCE(this->get_logger(),
        "paper 步长缺邻居 |G_j|²(car%d: |G_i|²=%.2f |G_j|²=%.2f)⇒ 该链路退回常数 τ_λ=%.2f",
        car_id_, g2_self_, g2_nei_[j], tau_lambda_);
    }
    return tau_lambda_;
  }

  // 速度盒(局部)约束的步长 2/|G_i|²;const 模式下旧代码的隐含步长是 1。
  float selfStep() const
  {
    return (paper_step_ && g2_self_ > 0.0f) ? 2.0f / g2_self_ : 1.0f;
  }

  // uk 的唯一发布出口(首发与重发共用, 见文件头 ⚠): 五个字段一起填, 免得漏带 |G_i|² 或周期号。
  void publishUk(float ux, float uy, int k)
  {
    uk_message_.position.x = ux;
    uk_message_.position.y = uy;
    uk_message_.position.z = static_cast<float>(k);
    uk_message_.orientation.x = g2_self_;                        // 论文步长用(每拍一个值)
    uk_message_.orientation.y = static_cast<float>(cycle_idx_);  // 周期号标签(见文件头)
    uk_pub_->publish(uk_message_);
  }

  void openLog()
  {
    if (log_file_.empty() || log_file_ == "off") return;
    std::string path = log_file_;
    if (log_file_ == "auto") {
      const char* home = std::getenv("HOME");
      std::string base = home ? home : ".";
      path = base + "/logfile/car" + std::to_string(car_id_) + ".txt";
    }
    std::filesystem::path p(path);
    std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    log_.open(path, std::ios::out | std::ios::trunc);
    if (!log_.is_open()) {
      RCLCPP_WARN(this->get_logger(), "无法打开日志文件 %s,继续运行不记录", path.c_str());
    }
  }

  // ---- 动态步长轨迹文件(本工作区新增; 见文件头「动态步长轨迹文件」) ----
  // 与 openLog() 同一套路(trunc 打开 ⇒ 每次调用都是一次新实验), 只是另开一个文件、
  // 并且文件头先写一段表头注释(这份文件是给人看/给脚本画的, 所以带上列说明)。
  void openStepLog()
  {
    if (!step_trace_on_ || step_trace_file_.empty() || step_trace_file_ == "off") return;
    std::string path = step_trace_file_;
    if (step_trace_file_ == "auto") {
      // 默认跟着 carN.txt 的名字走: log_file=auto 时 = ~/logfile/carN_step.txt;
      // log_file 被显式指定时(如离线仿真的 sim_car1.txt)= <它>_step.txt —— 两份文件成对,
      // 且仿真跑出来的东西不会占用真机实验要用的那套文件名。
      if (log_file_.empty() || log_file_ == "off") return;
      std::string base = log_file_;
      if (log_file_ == "auto") {
        const char* home = std::getenv("HOME");
        base = std::string(home ? home : ".") + "/logfile/car" + std::to_string(car_id_) + ".txt";
      }
      std::filesystem::path bp(base);
      path = (bp.parent_path() / (bp.stem().string() + "_step" + bp.extension().string())).string();
    }
    std::filesystem::path p(path);
    std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    step_log_.open(path, std::ios::out | std::ios::trunc);
    if (!step_log_.is_open()) {
      RCLCPP_WARN(this->get_logger(), "无法打开动态步长轨迹文件 %s,继续运行不记录步长轨迹",
                  path.c_str());
      return;
    }
    step_log_ << "# car" << car_id_
              << " 动态步长轨迹(论文 W^-1(t_k), step_mode=" << step_mode_ << ") —— "
                 "每次使能(ENTER/UP)清空重记, 一个文件 = 一次实验\n"
              << "# 一行 = 本车对偶迭代的一个时刻(每轮 max_iter 行, 与 car" << car_id_
              << ".txt 的 k 一一对应)\n"
              << "# 列: round k t_ros |Gi|^2 tau_self tau_link(car1) tau_link(car2) ... "
                 "(一车一列, 列序 = 车号)\n"
              << "#   round    本轮次序号(使能后从 0 重新计)   k  轮内对偶迭代步号\n"
              << "#   t_ros    ROS 时间(秒, 绝对)           |Gi|^2  本车 |G_i(t_k)|^2\n"
              << "#   tau_self  速度盒步长 2/|Gi|^2   (论文 controller3)\n"
              << "#   tau_link(j) 到 car j 的链路步长 2/(|Gi|^2+|Gj|^2)   (论文 controller2)\n"
              << "#   0 = 本车自己那一列, 或该链路不活跃(距离-Ds > comm, 没进本轮约束) ⇒ 步长未被用到;\n"
              << "#       步长恒 > 0, 所以看哪几列非零就知道这一刻哪几对车相连。\n";
    RCLCPP_INFO(this->get_logger(), "使能/启动: 动态步长轨迹写入 %s", path.c_str());
  }

  // ---- 采样周期统计文件(本副本新增; 见文件头) ----
  // 一行 = 一个采样周期, 用来量化"Δt 到底够不够跑完 M 层": levels < max_iter_ 就是被下一拍
  // 打断了(严格同步 + 一拍一发节拍的代价)。文件名规则与 openStepLog() 完全一致(auto = 跟着
  // carN.txt 走, 离线仿真里就是 sim_carN_cycle.txt), 两份文件成对; 同样每次使能清空重记。
  void openCycleLog()
  {
    if (cycle_log_file_.empty() || cycle_log_file_ == "off") return;
    std::string path = cycle_log_file_;
    if (cycle_log_file_ == "auto") {
      if (log_file_.empty() || log_file_ == "off") return;
      std::string base = log_file_;
      if (log_file_ == "auto") {
        const char* home = std::getenv("HOME");
        base = std::string(home ? home : ".") + "/logfile/car" + std::to_string(car_id_) + ".txt";
      }
      std::filesystem::path bp(base);
      path = (bp.parent_path() / (bp.stem().string() + "_cycle" + bp.extension().string())).string();
    }
    std::filesystem::path p(path);
    std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    cycle_log_.open(path, std::ios::out | std::ios::trunc);
    if (!cycle_log_.is_open()) {
      RCLCPP_WARN(this->get_logger(), "无法打开周期统计文件 %s, 继续运行不记录周期统计",
                  path.c_str());
      return;
    }
    cycle_log_ << "# car" << car_id_
               << " 采样周期统计(固定 Δt 全局节拍架构, 见 car_agent.cpp 文件头) —— "
                  "每次使能(ENTER/UP)清空重记, 一个文件 = 一次实验\n"
               << "# 一行 = 一个采样周期\n"
               << "# 列: cycle t_start t_end dur_ms levels active u0 u1 mask t_snap t_report "
                  "n_resend n_req n_rep\n"
               << "#   cycle   地面站节拍号(六车同值; **跳号 = 本车漏收了节拍** ⇒ 那一拍变成 2Δt)\n"
               << "#   t_start 本周期节拍到达本车的 ROS 时间(秒)   t_end  本周期收尾时间\n"
               << "#   dur_ms  本周期实际时长(正常 ≈ Δt; 被打断时 = 从节拍到节拍)\n"
               << "#   levels  本周期**实际完成**的迭代层数(上限 max_iter) —— 小于 max_iter 就是\n"
               << "#           还没迭代完就被下一个节拍打断了(下一拍下发的就是当时的 μ)\n"
               << "#   active  本周期活跃链路数(距离-Ds < comm 的邻居个数; 也是 |G_i|² 的来源)\n"
               << "#   u0 u1   本周期最终下发的世界系速度 = 下一个节拍**实际执行**的值\n"
               << "#   mask    ★ 连接关系位掩码: bit(j-1)=1 表示 car j 与本车相连(在本车的约束集里),\n"
               << "#           bit(car_id-1)=1 是自身(恒置 1)。**同一个 cycle 号下六台车的 mask 必须\n"
               << "#           逐位相同**(对称地看: 若 car1 的 mask 认为它和 car3 相连, car3 的 mask\n"
               << "#           也必须认为它和 car1 相连) —— 这是本副本「统一位置快照」要保证的东西,\n"
               << "#           一条 awk 就能核对(见 tools/check_link_masks.py)。-1 = 本周期没建 QP\n"
               << "#           (levels=0), 连接关系根本没算出来。\n"
               << "#   t_snap  ★ 本拍快照**抵达本车**的时刻(ROS 秒)。\n"
               << "#   t_report ★ 本车跑满 max_iter 层、把轮次标志位推给地面站的时刻(ROS 秒)。\n"
               << "#   n_resend ★ 改动 B(2026-09-20): 本拍本车发过几次「停滞重发」(真实时间判据,\n"
               << "#           见 car_agent.cpp 文件头「改动 B」)。\n"
               << "#   n_req    ★ 本拍本车向邻居**点名**要过几条「缺失的 uk」(收方主动补)。\n"
               << "#   n_rep    ★ 本拍本车应答过几次别人的补发请求。\n"
               << "#           ⇒ 三个全 0 = 本拍没发生过丢包恢复(健康); 非零的拍就是被 B 救回来的拍。\n"
               << "#           ⇒ 拍周期拆解: [等拍] = t_snap(k) - t_start(k)\n"
               << "#                         [真算] = t_report   - t_snap(k)\n"
               << "#                         [收尾] = t_start(k+1) - t_report\n";
    RCLCPP_INFO(this->get_logger(), "使能/启动: 采样周期统计写入 %s", path.c_str());
  }

  // 动态步长轨迹的一行 —— 由 writeLogRow() 在同一拍末尾调用, 因此 (round,k) 与
  // carN.txt 的行严格对齐, 打印的值就是本时刻**实际使用**的步长(不是事后重算)。
  void writeStepTraceRow(int k)
  {
    if (!step_trace_on_ || !step_log_.is_open()) return;
    step_log_ << std::fixed;
    step_log_ << round_no_ << " " << k << " "
              << std::setprecision(3) << this->now().seconds() << " "
              << std::setprecision(4) << g2_self_ << " " << selfStep();
    // 到 car1..carN 的链路步长 2/(|G_i|²+|G_j|²), 一车一列(列序 = 车号):
    //   本车列与不活跃链路写 0 —— 与 carN.txt 轮末行同一写法(判据也是同一个 uk_flag_[j])。
    //   步长恒 > 0 ⇒ 0 不会与真值混淆, 哪几对车相连看哪几列非零即可。
    for (int j = 1; j <= N_; ++j) {
      if (j == car_id_ || uk_flag_[j]) { step_log_ << " 0"; }
      else                             { step_log_ << " " << linkStep(j); }
    }
    step_log_ << '\n';          // ★ 改动 7: 不逐行 flush(见 writeLogRow 尾部)
  }

  // 对应 car.cpp:295-306: k u_aim[2] p_x p_y u[2] lambda[1..N] [dt] [|G_i|²] [τ_self] [τ_link×N]
  // 列布局(与 tools/round_period_stats.py、tools/step_size_report.py 的读取规则一致):
  //   原版 ros2_car_ws_v2      : 非轮末行 13 列, 轮末行 14 列
  //   本工作区(步长改造)      : 非轮末行 13 列, 轮末行 16+N 列 ——
  //     第 14 列 dt(恒为 14, 老脚本 `$14` 判据不受影响)、第 15 列 |G_i|²、
  //     第 16 列 τ_self、第 17.. 列 到各车的链路步长(见下方 writeLogRow 尾部注释)。
  //   ★ 改动 7(2026-09-19): 参数 k = **本次迭代的层号**, 由 iterateStep() 在自增前捕下来传进来。
  //     原来这里读 k_self_ —— 改动 7 把日志挪到 publishUk 之后, 那时 k_self_ 已经 +1,
  //     读它会整体错位(层号差 1、且轮末判据 miss) ⇒ 必须用捕下来的值。
  void writeLogRow(int k)
  {
    if (!log_.is_open()) return;
    log_ << k << " " << u_aim_[0] << " " << u_aim_[1] << " "
         << car_pose_[car_id_].position.x << " " << car_pose_[car_id_].position.y << " "
         << u_[0] << " " << u_[1];
    for (int i = 1; i <= N_; ++i) log_ << " " << lambda_[i];
    if (k == max_iter_ - 1) {
      rclcpp::Time now = this->now();
      double dt = (now - last_publish_time_).seconds();
      log_ << " " << dt;
      log_ << " " << g2_self_;   // 本轮 |G_i|²(论文 W⁻¹ 的分母, 每轮一个值; 见文件头)
      // ---- 本轮 W⁻¹ 步长的**实际取值**(2026-09-14 加; 让地面站能直接看步长, 见文件头) ----
      // 第 16 列: 速度盒步长 2/|G_i|²(selfStep());
      // 第 17..(16+N_) 列: 到 car1..carN 的链路步长 2/(|G_i|²+|G_j|²)(linkStep(j))。
      // 与上面 λ 更新调用的是同一个函数、同一轮同一份数据 ⇒ 打印值就是**实际用值**;
      // 0 表示该链路本轮不活跃(距离 > comm, 即 uk_flag_[j])或本车自己那一列。
      log_ << " " << selfStep();
      for (int j = 1; j <= N_; ++j) {
        if (j == car_id_ || uk_flag_[j]) { log_ << " 0"; }
        else                             { log_ << " " << linkStep(j); }
      }
      last_publish_time_ = now;
    }
    // ★ 改动 7: 只写缓冲、**不 flush**。每行一个 std::endl = 每层一次 write 系统调用,
    //   而且卡在"算完这一层"和"发这一层的 uk"之间(见 iterateStep 的改动 7 注释)——
    //   全队每轮 6×9 = 54 次刷盘都摊在层周期里。现在改成轮末 closeCycle 里统一 flush。
    log_ << '\n';
    // 本工作区新增: 每一拍(k=0..max_iter-1)都在这里追一行动态步长轨迹(见文件头)。
    // 放在 carN.txt 那一行的**同一拍末尾** ⇒ 两份文件的 (round,k) 严格对齐;
    // 未开启(step_trace=off, 或 const 步长的 auto)时它是空操作, 一个字节都不写。
    writeStepTraceRow(k);
  }

  // ---------- 参数 ----------
  int car_id_ = 6;
  int n_agents_max_ = 6;
  int loop_hz_ = 200;
  double sample_period_ms_ = 4.0;     // 改进项②: 采样重发最小间隔(ms)
  float Kp_ = 0.4f;
  float vsafe_scale_ = 100.0f;
  float yaw_gain_ = 150.0f;
  float correctpi3_ = 1.0f;
  double heading_offset_deg_ = 0.0;   // 真机标定值(车头方位 = yaw_sign·板 yaw + 此偏置)
  float yaw_sign_ = 1.0f;             // +1 正常车 / −1 镜像车(见文件头)
  std::string maxiter_slot_ = "y";
  int max_iter_fallback_ = 8;
  std::string target_update_mode_ = "every_message";
  bool read_vr_ = true;
  float K_b_override_ = -1.0f;
  std::string log_file_ = "auto";
  std::string step_mode_ = "paper";   // "paper"=论文 W⁻¹(t_k) | "const"=旧常数 τ_λ(见文件头)
  bool paper_step_ = true;            // step_mode_ != "const"
  // 动态步长轨迹(本工作区新增; 见文件头「动态步长轨迹文件」)
  std::string step_trace_mode_ = "auto";   // "auto"(只在 paper 下记) | "on" | "off"
  std::string step_trace_file_ = "auto";   // "auto" = ~/logfile/carN_step.txt | 路径 | "off"
  bool step_trace_on_ = false;             // 上面三者算出来的最终开关

  // ---------- 运行状态(对应 car.cpp 全局量) ----------
  int N_ = 6;
  int max_iter_ = 8;
  int k_self_ = -1;
  long round_no_ = 0;      // 本轮次序号(动态步长轨迹第 1 列; 使能时归零, 见 setEnabled)
  float target_x_ = 0.0f, target_y_ = 0.0f;
  float vr_x_ = 0.0f, vr_y_ = 0.0f;
  // 正式实验默认值，只用于收到 /Target_pose 前的兜底。
  float lambda_default_ = 0.0f;
  float tau_lambda_ = 0.4f;
  float Ds_ = 0.76f;
  float communication_ = 0.04f;
  float t_cal_ = 0.0f;      // 收到 /Target_pose 前为 0(对应 car.cpp:31 未初始化→0 全局)
  float K_a_ = 0.285f;
  float K_b_ = 0.285f;
  float limit_velocity_ = 0.6f;
  float u_aim_[2] = {0.0f, 0.0f};
  float u_[2] = {0.0f, 0.0f};
  float last_u_[2] = {0.0f, 0.0f};

  bool kb_rev_flag_ = false;      // car.cpp:45(初始停止;UP/ENTER 使能)
  bool targetpose_flag_ = false;

  std::vector<geometry_msgs::msg::Pose> car_pose_;            // 1..N 有效
  std::vector<std::array<float, 3>> Ab_;
  std::vector<std::vector<std::array<float, 2>>> uk_;          // [j][k] = {u0,u1},哨兵 9.9f
  std::vector<float> lambda_;
  std::array<float, 4> lambda_self_ = {0.0f, 0.0f, 0.0f, 0.0f};
  float g2_self_ = 0.0f;              // 本轮自己的 |G_i|²(论文步长分母, 见文件头)
  std::vector<float> g2_nei_;         // [j] 邻居 j 广播来的 |G_j|²(随 uk 消息到)
  std::vector<bool> uk_flag_;

  // ---------- 固定采样周期状态机(本副本新增; 见文件头) ----------
  enum class CycleState { kIdle, kWaitSamples, kIter };
  CycleState state_ = CycleState::kIdle;
  bool cycle_open_ = false;        // 本周期是否还开着(开着才推进迭代)
  long cycle_idx_ = -1;            // 本轮周期号(来自 /Sync_tick; 六车同值, 也是消息标签)
  long tick_pending_ = -1;         // 节拍回调刚记下的序号(还没被 tick() 处理)
  long last_tick_idx_ = -1;        // 上一次处理过的序号(连发的多份副本靠它去重)
  std::vector<geometry_msgs::msg::Pose> tick_pending_poses_;   // ★ 本拍快照(poses[1..N] = 车 1..N)
  bool tick_seen_ = false;         // 是否收到过第一条节拍(只用来打印一次布局核对)
  double cycle_t_start_ = 0.0;     // 本周期的节拍到达时刻(周期统计第 2 列)
  int cycle_levels_ = 0;           // 本周期**已完成**的迭代层数(周期统计; 小于 M 即被打断)
  int prev_levels_ = 0;            // 上一周期的层数(日志用)
  int n_active_ = 0;               // 本周期的活跃链路数(周期统计)
  int link_mask_ = -1;             // ★ 连接关系位掩码(见 openCycleLog 的 mask 列; -1 = 还没建 QP)
  int aim_stall_cycles_ = 5;       // 盲发守卫阈值(周期个数; 见 applyHeldVelocity)
  int aim_stall_cycles_eff_ = 5;   // ★ 实际生效的阈值(由 aim_stall_s ÷ Δt 自动换算, 见 tickCb)
  double aim_stall_s_ = 0.5;       // ★ 盲发守卫阈值(秒) —— Δt 一变, 周期个数就跟着变
  long aim_stall_ = 0;             // 连续多少个周期零进展(有进展就清零)
  bool has_prev_ = false;          // 是否已有"上一周期"的结果可下发(决定第一拍走 v*(t_0))
  bool have_snapshot_ = false;     // ★ 收到过至少一份有效的位置快照
  float u_hold_[2] = {0.0f, 0.0f}; // 上一周期算出的 μ(世界系; 下拍下发它, 见 applyHeldVelocity)
  double pose_stale_s_ = 0.2;      // 自身位姿可信期(秒), 超时本拍不下发(见 selfPoseFresh)
  double last_selfpose_t_ = 0.0;   // 最近一帧自身位姿的时刻
  bool self_pose_valid_ = false;   // 收到过至少一帧自身位姿
  std::string tick_topic_ = "/Sync_tick";
  std::string cycle_log_file_ = "auto";   // 采样周期统计文件路径(auto = <log_file>_cycle.txt)
  std::vector<int> sample_cyc_;    // [j] 邻居采样带回来的周期号(-1 = 没有本拍的数据)
  std::vector<int> g2_nei_cyc_;    // [j] 上面那份 |G_j|² 是哪一拍的
  std::vector<std::vector<int>> uk_cyc_;   // [j][k] 邻居 uk 的周期号(-1 = 还没有)

  // ---------- ★ 快版移植项(2026-09-19; 逐项说明见文件头) ----------
  bool snapshot_mode_ = true;      // 改动 A: 位置只认地面站快照(snapshot:=false 才走老路径)
  bool wait_samples_ = false;      // 改动 A': 采样屏障(snapshot 模式下默认关, 见 advanceCycle)
  int spin_wait_us_ = 3000;        // 改动 5b: 等待期短促自旋窗口(µs; 0 = 关闭)
  // ---------- ★ 本副本新增: 轮次标志位(见文件头「轮次标志位」) ----------
  std::string round_flag_topic_;   // 留空 = /round_done<车号>(与 ground 的默认前缀一致)
  long n_round_done_ = 0;          // 已报出的轮次标志位数(诊断用)
  bool idle_feed_ = true;          // ★ 等待期按 loop_hz 重发最后一条 vsafe(见文件头)
  double feed_timeout_s_ = 1.0;    // ★ 心跳上限(秒): 节拍断这么久就停心跳, 让桥停车
  double last_tick_t_ = -1.0;      // 最后一条节拍被处理的时刻(心跳计时基准)
  // ★ 改动 8(2026-09-19): 拍周期拆解用的两个时刻戳(写进 carN_cycle.txt 末两列)
  double snap_recv_t_ = -1.0;      // 本拍快照抵达本车的时刻(tickCb 里打)
  double report_t_ = -1.0;         // 本车跑满 M 层、推出轮次标志位的时刻(publishRoundDone 里打)

  geometry_msgs::msg::Twist v_safe_;
  geometry_msgs::msg::Pose uk_message_;   // 原 Vector3 → Pose(多带一个 |G_i|², 见文件头)
  geometry_msgs::msg::Pose uk_req_message_;   // ★ 改动 B0: /uk_req 的载荷(见 requestUk)
  rclcpp::Time last_publish_time_;

  // 改进项②: 采样重发分频状态
  int sample_divisor_ = 1;            // 每 N 次调用放行一次(1 = 逐 tick, 与原版等价)
  int sample_tick_ = 0;
  // 本轮自己算出的 uk 历史(索引 = k), 等待期重发用。见 resendUk() / allocUk()。
  std::vector<float> uk_self_x_, uk_self_y_;
  // ★★ 改动 B(2026-09-20, 见文件头「改动 B」): 等待用的是**真实时间**(秒), 不再是主循环拍数。
  double block_t0_ = -1.0;        // 本层第一次发现缺口(卡住)的时刻; -1 = 没在等
  double last_resend_t_ = -1.0;   // 上一次"停滞重发"的时刻(改动 B1)
  // ★ 改动 B0: 收方点名补 uk 的参数与节流状态(见 requestUk / ukReqCb)
  double uk_req_ms_ = 8.0;        // 缺口门槛(ms): 卡超过它才开口要;< 0 ⇒ 整个 B0 关闭
  double uk_req_period_ms_ = 5.0; // 对同一目标的重复请求间隔(ms)
  int uk_req_max_ = 8;            // 同一 (周期号,层号,车号) 最多要几次
  int req_cyc_ = -1, req_k_ = -1, req_j_ = -1, req_cnt_ = 0;
  double req_t_ = -1.0;
  int rep_cyc_ = -1, rep_k_ = -1;  // 应答节流(同拍同层刚回过就不回)
  double rep_t_ = -1.0;
  // ★ 诊断计数(只写进 cycle 日志末三列, 不参与任何控制)
  int n_resend_ = 0;              // 本拍自己发过几次"停滞重发"(B1)
  int n_req_ = 0;                 // 本拍自己发过几条补发请求(B0)
  int n_rep_ = 0;                 // 本拍自己应答过几条补发请求(B0)
  // ★ 快版改动 4: 停滞重发的间隔从**硬编码 100 ms** 提成参数, 默认 30 ms。为什么是 30:
  //   真机 P90 车↔车 uk 交换 ≈ 90~95 ms(快版实测), 100 ms 的闸门刚好卡在长尾上 —— 一次真丢包
  //   要等满 100 ms 才补, 而 Δt=10 ms 时这一个周期早就被下一个节拍打断了。30 ms 落在正常抖动
  //   之外、又在周期预算之内, 丢包能在本周期内补上。健康时(只等 ~10 ms)根本不会触发。
  int stall_resend_ms_ = 30;
  // 轮次中止看门狗 round_abort_ms_ 在本副本里**已无用处**(节拍架构下每个节拍强制开新周期,
  // 不可能出现旧架构那种"全队互等 ⇒ 永久卡死", 见文件头), 参数仍声明只是为了兼容老的
  // launch/脚本传参 —— 传了也不会报错, 启动时打一行说明。
  double round_abort_ms_ = 500.0;
  // 故障注入(仅离线自测, 默认关闭; 见 ukCb)
  double drop_uk_prob_ = 0.0;
  long dropped_uk_ = 0;
  std::mt19937 rng_{std::random_device{}()};
  std::uniform_real_distribution<double> rng_u_{0.0, 1.0};

  // ---------- ROS 句柄 ----------
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr target_sub_;
  rclcpp::Subscription<std_msgs::msg::Char>::SharedPtr key_sub_;
  // ★ /Sync_tick 从 Int64 **换成 PoseArray**(本副本核心改动): 节拍与"本拍 N 台车的位置快照"
  //   必须**在同一条消息里**原子到达 —— 拆成两个话题会乱序、会一条到一条不到, 就又回到各自锁存。
  rclcpp::Subscription<geometry_msgs::msg::PoseArray>::SharedPtr tick_sub_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr> sample_subs_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr> uk_subs_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr samples_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr uk_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Pose>::SharedPtr uk_req_pub_;   // ★ 改动 B0: /uk_req
  rclcpp::Subscription<geometry_msgs::msg::Pose>::SharedPtr uk_req_sub_;  // ★ 改动 B0
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr vsafe_pub_;
  rclcpp::Publisher<std_msgs::msg::Int64>::SharedPtr round_flag_pub_;   // ★ 轮次标志位

  std::ofstream log_;
  std::ofstream step_log_;   // 动态步长轨迹(见文件头); step_trace_on_ 为假时始终不打开
  std::ofstream cycle_log_;  // 采样周期统计(本副本新增, 见文件头)
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CarAgent>();
  rclcpp::Rate rate(node->loopHz());   // 对应 ROS1 ros::Rate loop_rate(HZ) 主循环
  while (rclcpp::ok()) {
    rclcpp::spin_some(node);           // 等价 ROS1 ros::spinOnce()
    node->tick();
    rate.sleep();
  }
  rclcpp::shutdown();
  return 0;
}
