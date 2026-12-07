#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <limits>
#include <memory>
#include <stdexcept>
#include <utility>

#include <livox_ros_driver2/msg/custom_msg.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

namespace
{
double steadySeconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}

int64_t stampNs(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL + stamp.nanosec;
}
}  // namespace

// Native messages avoid converting every Livox point to a Python object,
// which starves the 200 Hz IMU subscription on the Jetson.
class SensorInputBridge : public rclcpp::Node
{
public:
  using Cloud = livox_ros_driver2::msg::CustomMsg;
  using Imu = sensor_msgs::msg::Imu;

  SensorInputBridge() : Node("sensor_input_bridge")
  {
    blind_squared_ = declare_parameter<double>("blind_squared", 0.5);
    stride_ = declare_parameter<int>("point_stride", 3);
    min_points_ = declare_parameter<int>("min_points", 100);
    if (stride_ < 1 || min_points_ < 5 ||
      !std::isfinite(blind_squared_) || blind_squared_ < 0)
    {
      throw std::invalid_argument("Invalid point filtering parameters");
    }
    const auto qos = rclcpp::SensorDataQoS();
    cloud_pub_ = create_publisher<Cloud>("validated/lidar", qos);
    imu_pub_ = create_publisher<Imu>("validated/imu", qos);
    imu_sub_ = create_subscription<Imu>("imu", qos,
      std::bind(&SensorInputBridge::onImu, this, std::placeholders::_1));
    cloud_sub_ = create_subscription<Cloud>("lidar", qos,
      std::bind(&SensorInputBridge::onCloud, this, std::placeholders::_1));
    timer_ = create_wall_timer(std::chrono::milliseconds(10),
      std::bind(&SensorInputBridge::flush, this));
  }

private:
  struct Pending
  {
    int64_t begin;
    int64_t end;
    double received;
    Cloud message;
  };

  void warn(const char * reason)
  {
    const double current = steadySeconds();
    if (current - last_warning_ > 1.0) {
      RCLCPP_WARN(get_logger(), "%s", reason);
      last_warning_ = current;
    }
  }

  void onImu(const Imu::ConstSharedPtr message)
  {
    const auto stamp = stampNs(message->header.stamp);
    const auto & a = message->linear_acceleration;
    const auto & w = message->angular_velocity;
    if (stamp <= last_imu_ns_ ||
      !std::isfinite(a.x) || !std::isfinite(a.y) || !std::isfinite(a.z) ||
      !std::isfinite(w.x) || !std::isfinite(w.y) || !std::isfinite(w.z))
    {
      warn("Dropping invalid or non-monotonic IMU sample");
      return;
    }
    last_imu_ns_ = stamp;
    imu_received_ = steadySeconds();
    imu_stamps_.push_back(stamp);
    if (imu_stamps_.size() > 4000) {
      imu_stamps_.pop_front();
    }
    imu_pub_->publish(*message);
  }

  void onCloud(const Cloud::ConstSharedPtr message)
  {
    const auto begin = stampNs(message->header.stamp);
    if (begin <= last_cloud_ns_ || message->point_num != message->points.size()) {
      warn("Dropping non-monotonic or malformed CustomMsg");
      return;
    }
    Cloud output;
    output.header = message->header;
    output.timebase = message->timebase;
    output.lidar_id = message->lidar_id;
    output.rsvd = message->rsvd;
    output.points.reserve(message->points.size() / stride_ + 1);
    for (size_t i = 0; i < message->points.size(); i += stride_) {
      const auto & p = message->points[i];
      if (std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        static_cast<double>(p.x) * p.x + static_cast<double>(p.y) * p.y +
        static_cast<double>(p.z) * p.z > blind_squared_ && p.offset_time <= 110000000)
      {
        output.points.push_back(p);
      }
    }
    if (output.points.size() < static_cast<size_t>(min_points_)) {
      warn("Dropping scan with too few valid points or invalid frame-relative offsets");
      return;
    }
    std::stable_sort(output.points.begin(), output.points.end(),
      [](const auto & a, const auto & b) {return a.offset_time < b.offset_time;});
    output.point_num = static_cast<uint32_t>(output.points.size());
    const auto end = begin + output.points.back().offset_time;
    last_cloud_ns_ = begin;
    pending_.push_back({begin, end, steadySeconds(), std::move(output)});
    if (pending_.size() > 5) {
      pending_.pop_front();
    }
  }

  void flush()
  {
    const double current = steadySeconds();
    while (!pending_.empty()) {
      const auto & scan = pending_.front();
      if (current - scan.received > 1.0) {
        pending_.pop_front();
        warn("Dropping scan while waiting for matching IMU timestamps");
        continue;
      }
      if (last_imu_ns_ <= scan.end || current - scan.received < 0.02) {
        return;
      }
      const auto samples = std::count_if(imu_stamps_.begin(), imu_stamps_.end(),
        [&scan](int64_t stamp) {return scan.begin <= stamp && stamp <= scan.end;});
      if (samples < 5 || current - imu_received_ > 0.5) {
        pending_.pop_front();
        warn("Dropping scan with insufficient or stale IMU coverage");
        continue;
      }
      if (scan.begin < last_scan_end_ns_ - 10000000) {
        pending_.pop_front();
        warn("Dropping overlapping scan timestamps");
        continue;
      }
      cloud_pub_->publish(scan.message);
      last_scan_end_ns_ = scan.end;
      pending_.pop_front();
    }
  }

  double blind_squared_;
  int stride_, min_points_;
  int64_t last_imu_ns_{-1}, last_cloud_ns_{-1}, last_scan_end_ns_{-1};
  double imu_received_{-std::numeric_limits<double>::infinity()};
  double last_warning_{-std::numeric_limits<double>::infinity()};
  std::deque<int64_t> imu_stamps_;
  std::deque<Pending> pending_;
  rclcpp::Publisher<Cloud>::SharedPtr cloud_pub_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Subscription<Cloud>::SharedPtr cloud_sub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorInputBridge>());
  rclcpp::shutdown();
  return 0;
}
