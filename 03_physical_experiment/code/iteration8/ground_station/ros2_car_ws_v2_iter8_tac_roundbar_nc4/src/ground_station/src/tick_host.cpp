// ============================================================================
// tick_host.cpp — ★★ 轮次屏障 + 冻结位置广播(只在地面站跑)
//                 ros2_car_ws_v2_iter8_tac_roundbar   2026-09-19
//
//   本副本 = 快照节拍版(fixed_snap)的逐字副本, **只换触发源**:
//     旧: 每 period 秒**定时**发一条 /Sync_tick(位置是"这一拍刚采的", 每拍都变);
//     新: **等六台车各自报"我第 k 轮跑完了"** ⇒ 六份报告收齐 ⇒ 采一次位姿、发一条
//         /Sync_tick, 然后**一直重发这一条, 一个字节都不改**(冻结), 直到下一轮收齐。
//     ⇒ 六台车拿到的是**同一串字节**(位置/偏航/有效位全同) ⇒ 它们对"谁和谁相连"、
//       |G_i|²、约束行 A_ij 的判断**逐位相同**, 与多久没更新、离真实位姿差多远无关。
//       这是本架构要买的东西: 位置数据的一致性**不依赖时钟同步、不依赖补偿**。
//
//   ---- 协议(与快照节拍版**逐字节兼容**, 所以车端二进制不用改布局) ----
//     /Sync_tick : geometry_msgs/PoseArray
//       poses[0]        : position.x = **释放序号**(1,2,3…单调), position.y = 参与车数 N,
//                         position.z = 距上一拍的**实测间隔**(秒, 车端拿它折算盲发守卫),
//                         orientation.w = 1.0(布局版本号, 车端据此认定"快照版")
//       poses[i](i=1..N): 第 i 台车在本拍的位置(position.x/y = x_w/y_w, orientation.z = yaw,
//                         orientation.w = 1.0 有效 / 0.0 该车位姿缺失或过期)
//     车 → 地面站:   /round_done{i} : std_msgs/Int64, data = **该车跑完的轮号**(= 它收的那条
//                    节拍的 poses[0].position.x)。每跑满 M 层发一次, 一轮**只发一次**。
//
//   ---- 状态机(barrier:=true, 默认) ----
//     seq_  = 已释放的最后一个序号(0 = 还没发过)
//     rep_[i] = 第 i 台车最近报告"跑完"的轮号(0 = 还没报过)
//     释放条件: min(rep_[1..N]) >= seq_   (六台都跑完了**当前这一拍**开的那个轮)
//       满足就**立刻**采位姿 + 发新的一拍(序号 seq_+1)并冻结; 之后按 resend_hz 重发同一条。
//     首拍(seq_ == 0): 不等任何报告 —— 位姿齐了就发第 1 拍(否则永远没人开周期 ⇒ 永远没人
//       报告 ⇒ 死锁)。
//     屏障超时(barrier_timeout_s > 0): 距上一拍超过这么久还没收齐 ⇒ **照样释放下一拍**并打
//       WARN。这是**逃生死锁的气阀**(某台车挂掉/漏收一拍/用户中途按了 BACKSPACE 都会让屏障
//       永远不满足), 不是正常路径。它**不影响位置一致性** —— 释放出去的仍是一条冻结广播,
//       只是"没等齐"。真机健康运行时一轮 ≈ 70~100 ms ≪ 0.5 s, 根本不会触发。
//
//   ---- 三个刻意的设计选择(改之前先读) ----
//   1) **发序号而不是时间戳**: 六台车与地面站的系统时钟并不同步(没有 PTP/NTP)。序号是单调
//      计数、全局同一个值, 还能顺带看出"谁漏收了哪一拍"(车端日志第 1 列就是这个序号)。
//   2) **位置与序号在同一条消息里, 不拆**: 拆开就会乱序、会一条到一条不到; 而"新的采样时刻"
//      与"这一时刻的位置"必须是原子的。
//   3) **冻结重发而不是"只在需要时发一次"**: 单播式的一次性广播对"晚到/重启/漏收"的车就是
//      黑洞; 20 Hz 重发让任何时刻上线的车都能在 50 ms 内对齐到当前拍, 且因为是同一串字节,
//      重发对已经在跑的车**零副作用**(车端按序号去重)。
//
//   ---- 失效模式 ----
//   任何一台车位姿无效 ⇒ **不释放**(继续重发旧的那一条), 六台车跑完手上的轮次后停着等 ⇒
//   底盘桥 0.4 s 看门狗把速度清零。**停, 而不是用旧位置盲跑**(与快照节拍版同一取舍)。
//
// 参数:
//   barrier        true(默认) = 轮次屏障模式; false = **逐字退回**固定周期定时器(单变量 A/B 用)。
//   period         定时器模式的 Δt(秒); 屏障模式下只当"首拍的标称间隔"(写进 poses[0].z)。
//   burst          每条节拍连发几份, 默认 1(RELIABLE, DDS 自己会重传; 连发=成倍空口流量)。
//   n_cars         参与车数, 默认 6。
//   pose_topics    N 个位姿话题(顺序 = 车号 1..N), 默认 /syx_car_1..N/pose_stamped。
//   pose_stale_s   单台车位姿超过这么久没更新 ⇒ 标无效。
//   topic          节拍话题名, 默认 /Sync_tick。
//   round_topic_prefix  轮次标志位话题前缀, 默认 /round_done(car i 订 prefix+i)。
//   resend_hz      冻结重发频率, 默认 20 Hz。
//   barrier_timeout_s  屏障超时(秒), 默认 0.5; 0 = 关闭(永远等齐, 卡死需人工干预)。
// 观测: 每次**释放**打一行(六车报告 + 距上一拍实测间隔), 每 50 次释放打一行汇总。
// ============================================================================
#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/int64.hpp>

#include "car_demo_common/natnet_pose_math.hpp"
#include "car_demo_common/frame_convention.hpp"

#include <algorithm>
#include <chrono>
#include <string>
#include <vector>

class TickHost : public rclcpp::Node
{
public:
  TickHost() : Node("tick_host")
  {
    period_ = this->declare_parameter<double>("period", 0.1);
    burst_ = this->declare_parameter<int>("burst", 1);
    n_cars_ = this->declare_parameter<int>("n_cars", 6);
    pose_stale_s_ = this->declare_parameter<double>("pose_stale_s", 0.2);
    topic_ = this->declare_parameter<std::string>("topic", "/Sync_tick");
    // ---- ★ 本副本新增(轮次屏障, 见文件头) ----
    barrier_mode_ = this->declare_parameter<bool>("barrier", true);
    round_topic_prefix_ = this->declare_parameter<std::string>("round_topic_prefix", "/round_done");
    resend_hz_ = this->declare_parameter<double>("resend_hz", 20.0);
    barrier_timeout_s_ = this->declare_parameter<double>("barrier_timeout_s", 0.5);

    if (period_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "period=%.3f 非法(应 > 0), 按 0.1 s 处理", period_);
      period_ = 0.1;
    }
    if (burst_ < 1) burst_ = 1;
    if (n_cars_ < 1 || n_cars_ > 8) {
      RCLCPP_WARN(this->get_logger(), "n_cars=%d 非法(应在 1..8), 按 6 处理", n_cars_);
      n_cars_ = 6;
    }
    if (resend_hz_ <= 0.0) {
      RCLCPP_WARN(this->get_logger(), "resend_hz=%.2f 非法(应 > 0), 按 20 Hz 处理", resend_hz_);
      resend_hz_ = 20.0;
    }
    if (barrier_timeout_s_ < 0.0) barrier_timeout_s_ = 0.0;

    // 位姿话题表(顺序 = 车号)。默认真机刚体名 syx car 1..6 -> /syx_car_1..N/pose_stamped。
    std::vector<std::string> def;
    for (int i = 1; i <= n_cars_; ++i) def.push_back("/syx_car_" + std::to_string(i) + "/pose_stamped");
    pose_topics_ = this->declare_parameter<std::vector<std::string>>("pose_topics", def);
    if (static_cast<int>(pose_topics_.size()) != n_cars_) {
      RCLCPP_ERROR(this->get_logger(),
        "pose_topics 给了 %zu 个, 但 n_cars=%d —— 按缺的补默认话题(车端会收到无效位姿)",
        pose_topics_.size(), n_cars_);
      pose_topics_.resize(n_cars_);
      for (int i = 1; i <= n_cars_; ++i) {
        if (pose_topics_[i - 1].empty())
          pose_topics_[i - 1] = "/syx_car_" + std::to_string(i) + "/pose_stamped";
      }
    }

    pose_.resize(n_cars_ + 1);
    have_.assign(n_cars_ + 1, false);
    last_t_.assign(n_cars_ + 1, 0.0);
    rep_.assign(n_cars_ + 1, 0);

    // 位姿订阅: BEST_EFFORT keep_last 2 —— 与车端同一套理由(240 Hz 的流, RELIABLE 会对每帧
    // 做 ACK/重传; 姿态丢帧无碍, 每次回调取最新帧)。BEST_EFFORT 订阅与 RELIABLE 发布兼容。
    auto pose_qos = rclcpp::QoS(rclcpp::KeepLast(2)).best_effort();
    for (int i = 1; i <= n_cars_; ++i) {
      subs_.push_back(this->create_subscription<geometry_msgs::msg::PoseStamped>(
        pose_topics_[i - 1], pose_qos,
        [this, i](const geometry_msgs::msg::PoseStamped::SharedPtr msg) { poseCb(msg, i); }));
    }

    // RELIABLE: 与 /Target_pose 同一套(小消息, 不是 240 Hz 的位姿流, 不会引发可靠传输风暴
    // —— 那条教训只针对位姿的 BEST_EFFORT)。
    pub_ = this->create_publisher<geometry_msgs::msg::PoseArray>(
        topic_, rclcpp::QoS(rclcpp::KeepLast(3)).reliable());

    if (barrier_mode_) {
      // 轮次标志位订阅(每台车一轮一条 ⇒ 极低频; RELIABLE + 深队列, 一条都不该丢)
      auto rq = rclcpp::QoS(rclcpp::KeepLast(50)).reliable();
      for (int i = 1; i <= n_cars_; ++i) {
        round_subs_.push_back(this->create_subscription<std_msgs::msg::Int64>(
          round_topic_prefix_ + std::to_string(i), rq,
          [this, i](const std_msgs::msg::Int64::SharedPtr msg) { roundCb(msg, i); }));
      }
      timer_ = this->create_wall_timer(
          std::chrono::duration<double>(1.0 / resend_hz_), std::bind(&TickHost::onTimer, this));
    } else {
      timer_ = this->create_wall_timer(
          std::chrono::duration<double>(period_), std::bind(&TickHost::onTimer, this));
    }

    msg_.poses.resize(n_cars_ + 1);
    msg_.header.frame_id = car_demo::kWorldFrameId;
    frozen_ = msg_;

    if (barrier_mode_) {
      RCLCPP_INFO(this->get_logger(),
        "★★ 轮次屏障主机启动: 等六车报 \"第 k 轮跑完\"(每个 %s{i} 一条)⇒ 收齐后采一次位姿、"
        "发第 k+1 拍并**冻结**; 之后按 %.0f Hz 重发**同一条**(位置不再更新), 直到下一轮收齐。",
        round_topic_prefix_.c_str(), resend_hz_);
      RCLCPP_INFO(this->get_logger(),
        "   屏障超时 %.2f s(0 = 关闭): 超时照样释放下一拍(逃生死锁的气阀, 不影响位置一致性); "
        "首拍不等任何报告(位姿齐了就发, 否则没人开周期 ⇒ 没人报告 ⇒ 死锁)。",
        barrier_timeout_s_);
    } else {
      RCLCPP_INFO(this->get_logger(),
        "节拍源启动(定时器模式, barrier:=false): %s 每 %.4f s(%.2f Hz)发一条, 每条连发 %d 份 —— "
        "内容 = 周期序号 + %d 台车的**同一拍位置快照**(见文件头)",
        topic_.c_str(), period_, 1.0 / period_, burst_, n_cars_);
    }
    for (int i = 1; i <= n_cars_; ++i) {
      RCLCPP_INFO(this->get_logger(), "  poses[%d] <- %s", i, pose_topics_[i - 1].c_str());
    }
    RCLCPP_INFO(this->get_logger(),
      "  ⚠ 位姿超过 %.2f s 没更新的车在快照里标为无效 ⇒ 本拍**不释放**(六台车跑完手上的轮次"
      "就停着等, 由底盘桥 0.4 s 看门狗停车), 绝不用过期位置接着跑。", pose_stale_s_);
  }

private:
  void poseCb(const geometry_msgs::msg::PoseStamped::SharedPtr msg, int i)
  {
    double xw = 0.0, yw = 0.0, yaw = 0.0;
    car_demo::natnetToWorld(*msg, xw, yw, yaw);
    pose_[i].position.x = xw;
    pose_[i].position.y = yw;
    pose_[i].orientation.z = yaw;      // 车端内部约定: orientation.z 直接放 yaw(见 car_agent.cpp)
    have_[i] = true;
    last_t_[i] = this->now().seconds();
  }

  // 车 i 报告"第 k 轮跑完"。凭**轮号**推进(单调取最大, 乱序/重复都无副作用)。
  // 收齐 ⇒ **立刻**释放下一拍(不等定时器): 屏障的延迟直接进周期, 能省一个定时器周期。
  void roundCb(const std_msgs::msg::Int64::SharedPtr msg, int i)
  {
    const long k = static_cast<long>(msg->data);
    if (k > rep_[i]) rep_[i] = k;
    ++n_report_;
    if (seq_ <= 0) return;                 // 首拍还没发, 等 onTimer 发首拍
    if (minReported() >= seq_) {
      const double t = this->now().seconds();
      const double dt = t - t_prev_release_;      // ⚠ 必须在 releaseNext 之前算(它会刷新基准)
      if (releaseNext(t, false)) {
        RCLCPP_INFO(this->get_logger(),
          "第 %ld 拍释放(六车报告 %s, 距上一拍 %.1f ms) —— 本条起冻结, 不再更新",
          seq_, reportList().c_str(), dt * 1000.0);
      }
    }
  }

  long minReported() const
  {
    long m = rep_[1];
    for (int i = 2; i <= n_cars_; ++i) m = std::min(m, rep_[i]);
    return m;
  }

  std::string reportList() const
  {
    std::string s = "[";
    for (int i = 1; i <= n_cars_; ++i) {
      s += std::to_string(rep_[i]);
      if (i < n_cars_) s += " ";
    }
    return s + "]";
  }

  // 把当前六车位置写进 msg_(poses[1..N]) + 填元数据槽。**全部有效**才返回 true ——
  // 只要有一台无效就整拍作废(不允许"半新半旧": 那正是本架构要消灭的东西)。
  bool fillMsg(long seq, double dt_meta)
  {
    const double t = this->now().seconds();
    msg_.header.stamp = this->now();
    msg_.poses[0].position.x = static_cast<double>(seq);
    msg_.poses[0].position.y = static_cast<double>(n_cars_);
    msg_.poses[0].position.z = dt_meta;
    msg_.poses[0].orientation.x = 0.0;
    msg_.poses[0].orientation.y = 0.0;
    msg_.poses[0].orientation.z = 0.0;
    msg_.poses[0].orientation.w = 1.0;    // 布局版本 = 1(与快照节拍版逐字相同)
    int n_valid = 0;
    for (int i = 1; i <= n_cars_; ++i) {
      const bool ok = have_[i] && (t - last_t_[i]) <= pose_stale_s_;
      msg_.poses[i] = pose_[i];
      msg_.poses[i].position.z = 0.0;
      msg_.poses[i].orientation.x = 0.0;
      msg_.poses[i].orientation.y = 0.0;
      msg_.poses[i].orientation.w = ok ? 1.0 : 0.0;   // ★ 有效性标志(车端据此决定开不开周期)
      if (ok) ++n_valid;
    }
    n_valid_last_ = n_valid;
    return n_valid == n_cars_;
  }

  // 采一帧位姿并**释放**下一拍: 序号 seq_+1, 元数据里的 Δt = 距上一拍的实测间隔。
  // 取到无效位姿 ⇒ 不释放(返回 false), 调用方继续重发旧的那一条。
  bool releaseNext(double t, bool timed_out)
  {
    const double dt = (seq_ > 0) ? (t - t_prev_release_) : period_;
    if (!fillMsg(seq_ + 1, dt)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "本拍只采到 %d/%d 台车的有效位姿 ⇒ **不释放**新拍(继续冻结重发上一拍); 六台车跑完手上的"
        "轮次后会停着等 —— 桥的 0.4 s 看门狗会把速度清零", n_valid_last_, n_cars_);
      return false;
    }
    frozen_ = msg_;                       // ★ 冻结: 之后重发的就是这一串字节, 一个数都不改
    for (int i = 0; i < burst_; ++i) pub_->publish(frozen_);
    ++seq_;
    t_prev_release_ = t;
    t_last_release_ = t;
    if (timed_out) ++n_timeout_;
    // 实测释放间隔统计(屏障模式的"周期"就是它)
    if (n_rel_ >= 1) {
      sum_dt_ += dt;
      dt_max_ = std::max(dt_max_, dt);
    }
    ++n_rel_;
    if (n_rel_ % 50 == 0) {
      RCLCPP_INFO(this->get_logger(),
        "屏障实测: 最近 50 拍平均 %.1f ms(最大 %.1f ms, 超时释放 %ld 次), 车端报告共 %ld 条",
        sum_dt_ / 49.0 * 1000.0, dt_max_ * 1000.0, n_timeout_, n_report_);
      sum_dt_ = 0.0; dt_max_ = 0.0;
    }
    return true;
  }

  void onTimer()
  {
    const double t = this->now().seconds();
    if (!barrier_mode_) { onTimerFixed(t); return; }

    if (seq_ <= 0) {                       // ---- 首拍: 不等报告(位姿齐了就发) ----
      if (releaseNext(t, false)) {
        RCLCPP_INFO(this->get_logger(),
          "第 1 拍释放(首拍, 不等报告): 位姿有效 %d/%d 台 —— 车端收到即可开第 1 轮", n_cars_, n_cars_);
      }
      return;
    }

    const long mn = minReported();
    if (mn >= seq_) return;                // 屏障满足由 roundCb 立刻处理(这里只是兜底, 一般不进来)

    const bool timed_out = (barrier_timeout_s_ > 0.0) &&
                           ((t - t_last_release_) > barrier_timeout_s_);
    if (timed_out) {
      if (releaseNext(t, true)) {
        RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
          "⚠ 屏障超时(%.2f s 没收齐): 六车报告 %s, 已释放第 %ld 拍。**这是气阀不是正常路径** —— "
          "某台车挂了/漏收一拍/被按了 BACKSPACE 时才会走到这里; 位置一致性不受影响(仍是同一条冻结广播)",
          barrier_timeout_s_, reportList().c_str(), seq_);
      }
      return;
    }
    if (frozen_.poses.size() >= static_cast<size_t>(n_cars_ + 1)) {
      for (int i = 0; i < burst_; ++i) pub_->publish(frozen_);   // ★ 冻结重发(同一串字节)
    }
  }

  // barrier:=false 的旧路径(定时器), 与 fixed_snap 逐字相同 —— 只用于单变量 A/B。
  void onTimerFixed(double t)
  {
    const long cyc = ++idx_;
    if (!fillMsg(cyc, period_)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
        "本拍只有 %d/%d 台车位姿有效(刚体被遮挡? 地面站位姿流断了?)—— 快照里已标无效, "
        "车端收到后不开周期、不下发(停, 而不是盲跑)", n_valid_last_, n_cars_);
      return;
    }
    for (int i = 0; i < burst_; ++i) pub_->publish(msg_);
    ++n_rel_;
    if (last_tick_t_ > 0.0) {
      const double dt = t - last_tick_t_;
      dt_max_ = std::max(dt_max_, dt);
      sum_dt_ += dt;
    }
    last_tick_t_ = t;
    if (n_rel_ % 100 == 0) {
      RCLCPP_INFO(this->get_logger(),
        "节拍实测: 最近 100 条平均周期 %.4f s(设定 %.4f), 最大 %.4f s; 本拍位姿有效 %d/%d",
        sum_dt_ / 99.0, period_, dt_max_, n_valid_last_, n_cars_);
      sum_dt_ = 0.0; dt_max_ = 0.0;
    }
  }

  double period_ = 0.1;
  int burst_ = 1;
  int n_cars_ = 6;
  double pose_stale_s_ = 0.2;
  std::string topic_ = "/Sync_tick";
  std::vector<std::string> pose_topics_;
  std::vector<geometry_msgs::msg::Pose> pose_;   // [1..N] 最新一帧(世界系 + yaw 在 o.z)
  std::vector<bool> have_;
  std::vector<double> last_t_;                   // 每台车最近一帧的到达时刻

  // ---- ★ 轮次屏障(本副本新增) ----
  bool barrier_mode_ = true;
  std::string round_topic_prefix_ = "/round_done";
  double resend_hz_ = 20.0;
  double barrier_timeout_s_ = 0.5;
  std::vector<long> rep_;                        // [1..N] 各车最近报告的轮号
  long seq_ = 0;                                 // 已释放的最后一个序号(0 = 还没发过)
  double t_prev_release_ = 0.0;                  // 上一次释放的时刻(算实测间隔)
  double t_last_release_ = 0.0;                  // 上一次释放的时刻(判屏障超时)
  geometry_msgs::msg::PoseArray frozen_;         // ★ 冻结的那一条(重发它就是"位置不再更新")
  long n_rel_ = 0;                               // 释放次数
  long n_timeout_ = 0;                           // 其中"屏障超时"释放的次数
  long n_report_ = 0;                            // 收到的轮次报告总条数

  long idx_ = 0;
  double last_tick_t_ = 0.0;      // 定时器模式专用
  int n_valid_last_ = 0;
  double dt_max_ = 0.0;
  double sum_dt_ = 0.0;
  geometry_msgs::msg::PoseArray msg_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr> subs_;
  std::vector<rclcpp::Subscription<std_msgs::msg::Int64>::SharedPtr> round_subs_;
  rclcpp::Publisher<geometry_msgs::msg::PoseArray>::SharedPtr pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TickHost>());
  rclcpp::shutdown();
  return 0;
}
