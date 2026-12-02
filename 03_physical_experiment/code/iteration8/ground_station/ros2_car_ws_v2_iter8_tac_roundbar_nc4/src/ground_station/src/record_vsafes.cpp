// ============================================================================
// record_vsafes.cpp — 安全速度指令录制节点(ROS1 -> ROS2 移植)
//
// 源: pyytest_ground_ws/src/controller/src/record_vsafe.cpp。
// 输出格式与 record_poses 同构: "%TimeSeq_s\tCar1_vx\tCar1_vy\t...",
//   数据行 %.3f + 每车 "\t%.6f\t%.6f"(linear.x, linear.y,即 cm/s 级指令);
//   全部车到达过数据后才写行;10 Hz 定时采样,缓存最新一帧。
// 订阅 /car{i}_vsafe(i=1..n_cars);输出路径参数化("auto" -> $HOME/logfile/record_vsafe.txt)。
// ============================================================================

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>

#include <filesystem>
#include <fstream>
#include <iomanip>
#include <map>
#include <mutex>
#include <string>
#include <vector>

namespace {

rclcpp::QoS qosReliable(std::size_t depth)
{
  return rclcpp::QoS(rclcpp::KeepLast(depth)).reliable();
}

std::string resolvePath(const std::string& param, const std::string& defName)
{
  if (param == "auto") {
    const char* home = std::getenv("HOME");
    std::string base = home ? home : ".";
    return base + "/logfile/" + defName;
  }
  return param;
}

}  // namespace

class CarVsafeRecorder : public rclcpp::Node
{
public:
  CarVsafeRecorder() : Node("car_vsafe_recorder_node")
  {
    n_cars_ = this->declare_parameter<int>("n_cars", 6);
    double hz = this->declare_parameter<double>("sampling_rate_hz", 10.0);
    std::string out = resolvePath(
        this->declare_parameter<std::string>("output_file", "auto"),
        "record_vsafe.txt");

    std::filesystem::path p(out);
    std::error_code ec;
    if (p.has_parent_path()) std::filesystem::create_directories(p.parent_path(), ec);
    file_.open(out, std::ios::out | std::ios::trunc);
    if (!file_.is_open()) {
      RCLCPP_FATAL(this->get_logger(), "无法打开输出文件 %s,节点退出", out.c_str());
      throw std::runtime_error("cannot open output file");
    }

    file_ << "%TimeSeq_s";
    for (int i = 1; i <= n_cars_; ++i) {
      file_ << "\tCar" << i << "_vx\tCar" << i << "_vy";
    }
    file_ << "\n";

    for (int i = 1; i <= n_cars_; ++i) {
      subs_.push_back(this->create_subscription<geometry_msgs::msg::Twist>(
        "/car" + std::to_string(i) + "_vsafe", qosReliable(5),
        [this, i](const geometry_msgs::msg::Twist::SharedPtr msg) {
          std::lock_guard<std::mutex> lock(mutex_);
          latest_[i] = msg;
        }));
    }

    period_ms_ = std::chrono::milliseconds(static_cast<int>(1000.0 / hz + 0.5));
    start_ = this->now();
    last_warn_ = this->now();   // 零时默认源(RCL_SYSTEM_TIME)与 this->now() 不同源,相减会崩
    timer_ = this->create_wall_timer(period_ms_, [this]() { writeRow(); });
    RCLCPP_INFO(this->get_logger(),
      "record_vsafes: %d 车, %g Hz, 输出 %s", n_cars_, hz, out.c_str());
  }

private:
  void writeRow()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    double t = (this->now() - start_).seconds();
    if (latest_.size() < static_cast<size_t>(n_cars_)) {
      if (this->now() - last_warn_ > rclcpp::Duration(2, 0)) {
        RCLCPP_WARN(this->get_logger(), "尚有 %d/%d 车未发布,跳过写入",
                    static_cast<int>(latest_.size()), n_cars_);
        last_warn_ = this->now();
      }
      return;
    }
    file_ << std::fixed << std::setprecision(3) << t;
    for (int i = 1; i <= n_cars_; ++i) {
      auto it = latest_.find(i);
      if (it != latest_.end() && it->second) {
        file_ << std::setprecision(6) << "\t" << it->second->linear.x
              << "\t" << it->second->linear.y;
      } else {
        file_ << "\t" << "nan" << "\t" << "nan";
      }
    }
    file_ << "\n";
  }

  int n_cars_ = 6;
  std::chrono::milliseconds period_ms_{100};
  rclcpp::Time start_;
  rclcpp::Time last_warn_;
  std::map<int, geometry_msgs::msg::Twist::SharedPtr> latest_;
  std::mutex mutex_;
  std::vector<rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr> subs_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::ofstream file_;
};

int main(int argc, char** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<CarVsafeRecorder>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
