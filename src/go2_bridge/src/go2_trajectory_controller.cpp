// Adapted from LKD's closed_loop_controller, kept inside the Go2 adapter package.
// SPDX-License-Identifier: Apache-2.0
#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/utils.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "bspline_opt/uniform_bspline.h"

namespace scan_planner
{
class ClosedLoopController : public rclcpp::Node
{
public:
  ClosedLoopController() : Node("closed_loop_controller")
  {
    time_forward_ = declare_parameter("time_forward", 0.8);
    heading_threshold_ = declare_parameter("heading_error_threshold", 0.8);
    kp_pos_ = declare_parameter("kp_pos", 0.8);
    kp_yaw_ = declare_parameter("kp_yaw", 1.5);
    max_vx_ = declare_parameter("max_vx", 0.3);
    max_vy_ = declare_parameter("max_vy", 0.2);
    max_vyaw_ = declare_parameter("max_vyaw", 0.5);
    finish_dist_ = declare_parameter("finish_dist", 0.15);
    odom_timeout_ = declare_parameter("odom_timeout", 0.5);
    max_start_age_ = declare_parameter("max_start_age", 0.75);
    require_enable_ = declare_parameter("require_execution_enable", true);
    enable_timeout_ = declare_parameter("execution_enable_timeout", 0.5);
    for (double v : {time_forward_, heading_threshold_, kp_pos_, kp_yaw_, max_vx_,
                     max_vy_, max_vyaw_, finish_dist_, odom_timeout_, max_start_age_, enable_timeout_})
      if (!std::isfinite(v) || v <= 0.0) throw std::invalid_argument("Invalid controller parameter");
    bspline_sub_ = create_subscription<scan_planner_msgs::msg::Bspline>("planning/bspline", 1,
        [this](scan_planner_msgs::msg::Bspline::ConstSharedPtr m) {onTrajectory(*m);});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>("body_pose", rclcpp::SensorDataQoS(),
        [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {onOdometry(*m);});
    enable_sub_ = create_subscription<std_msgs::msg::Bool>("execution/enabled", 1,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          if (!m->data) {active_ = false; goal_received_ = false;}
          enabled_ = m->data;
          enable_time_ = steadySeconds();
        });
    mode_sub_ = create_subscription<std_msgs::msg::Header>("execution/mode", 1,
        [this](std_msgs::msg::Header::ConstSharedPtr m) {
          const double epoch = rclcpp::Time(m->stamp).seconds();
          if (epoch != enabled_stamp_ || m->frame_id != "AUTO") {
            active_ = false;
            goal_received_ = false;
            enabled_stamp_ = epoch;
          }
        });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/go2/planning/goal", 1,
        [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {
          const double stamp = rclcpp::Time(m->header.stamp).seconds();
          if (enabled_ && stamp >= enabled_stamp_) {
            goal_received_ = true;
            goal_stamp_ = stamp;
          }
        });
    ready_sub_ = create_subscription<std_msgs::msg::Bool>("/go2/input_ready", 1,
        [this](std_msgs::msg::Bool::ConstSharedPtr m) {
          input_ready_ = m->data;
          ready_time_ = steadySeconds();
          if (!input_ready_) active_ = false;
        });
    cmd_pub_ = create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 1);
    stamped_pub_ = create_publisher<geometry_msgs::msg::TwistStamped>("execution/command", 1);
    state_pub_ = create_publisher<std_msgs::msg::String>("execution/controller_state", 1);
    frozen_pub_ = create_publisher<std_msgs::msg::Bool>("planning/go2_execution_frozen", 1);
    timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {tick();});
    if (require_enable_)
      RCLCPP_INFO(get_logger(), "Trajectory follower starts paused; use the Go2 bridge resume service to enable following");
    else
      RCLCPP_INFO(get_logger(), "Trajectory follower ready: valid spline + fresh odometry -> velocity");
  }

private:
  static double steadySeconds()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }
  static double wrap(double angle) {return std::atan2(std::sin(angle), std::cos(angle));}

  void publish(const geometry_msgs::msg::Twist &cmd, const std::string &state, bool frozen = false)
  {
    if (state != state_) RCLCPP_INFO(get_logger(), "Execution: %s", state.c_str());
    state_ = state;
    cmd_pub_->publish(cmd);
    geometry_msgs::msg::TwistStamped stamped;
    stamped.header.stamp = now();
    stamped.header.frame_id = "scan_body_reference";
    stamped.twist = cmd;
    stamped_pub_->publish(stamped);
    std_msgs::msg::String status;
    status.data = state;
    state_pub_->publish(status);
    std_msgs::msg::Bool freeze;
    freeze.data = frozen;
    frozen_pub_->publish(freeze);
  }

  void onOdometry(const nav_msgs::msg::Odometry &m)
  {
    const auto &p = m.pose.pose.position;
    const auto &q = m.pose.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    const double age = (now() - rclcpp::Time(m.header.stamp)).seconds();
    have_odom_ = std::isfinite(p.x) && std::isfinite(p.y) && std::isfinite(p.z) &&
        std::isfinite(norm) && std::abs(norm - 1.0) < 0.01 && age >= -0.1 && age <= odom_timeout_;
    if (!have_odom_) return;
    odom_pos_ << p.x, p.y, p.z;
    odom_yaw_ = tf2::getYaw(q);
    odom_time_ = steadySeconds();
  }

  void onTrajectory(const scan_planner_msgs::msg::Bspline &m)
  {
    // Validate only the data needed to evaluate a cubic B-spline.
    active_ = false;
    if (!enabled_ || !goal_received_ || rclcpp::Time(m.start_time).seconds() < goal_stamp_) return;
    const double age = (now() - rclcpp::Time(m.start_time)).seconds();
    if (m.order != 3 || m.pos_pts.size() < 4 || m.pos_pts.size() > 10000 ||
        m.knots.size() != m.pos_pts.size() + 4 || age < -0.1 || age > max_start_age_) return;
    for (size_t i = 0; i < m.knots.size(); ++i)
      if (!std::isfinite(m.knots[i]) || (i && m.knots[i] - m.knots[i-1] < 1e-6)) return;
    Eigen::MatrixXd points(3, m.pos_pts.size());
    for (size_t i = 0; i < m.pos_pts.size(); ++i)
    {
      const auto &p = m.pos_pts[i];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) return;
      points.col(i) << p.x, p.y, p.z;
    }
    UniformBspline position(points, m.order, 0.1);
    Eigen::VectorXd knots(m.knots.size());
    for (size_t i = 0; i < m.knots.size(); ++i) knots(i) = m.knots[i];
    position.setKnot(knots);
    traj_ = {position, position.getDerivative()};
    duration_ = position.getTimeSum();
    elapsed_ = std::max(0.0, age);
    active_ = std::isfinite(duration_) && elapsed_ < duration_;
    last_tick_ = steadySeconds();
  }

  void tick()
  {
    geometry_msgs::msg::Twist cmd;
    const double current = steadySeconds();
    if (!input_ready_ || current - ready_time_ > 0.5)
    {
      active_ = false;
      publish(cmd, "INPUT_NOT_READY");
      return;
    }
    if (require_enable_ && (!enabled_ || current - enable_time_ > enable_timeout_))
    {
      last_tick_ = current;
      publish(cmd, "PAUSED", true);
      return;
    }
    if (!have_odom_ || current - odom_time_ > odom_timeout_)
    {
      active_ = false;
      publish(cmd, "WAITING_FOR_ODOMETRY");
      return;
    }
    if (!active_)
    {
      publish(cmd, "WAITING_FOR_TRAJECTORY");
      return;
    }
    const double dt = std::clamp(current - last_tick_, 0.0, 0.1);
    last_tick_ = current;
    const double t = std::min(elapsed_, duration_);
    Eigen::Vector3d pos = traj_[0].evaluateDeBoorT(t);
    if (elapsed_ >= duration_ && ((pos - odom_pos_).head<2>().norm() < finish_dist_ ||
                                 elapsed_ >= duration_ + 1.0))
    {
      active_ = false;
      publish(cmd, "TRAJECTORY_FINISHED");
      return;
    }
    Eigen::Vector3d direction = traj_[0].evaluateDeBoorT(std::min(duration_, t + time_forward_)) - pos;
    if (direction.head<2>().squaredNorm() < 1e-4) direction = traj_[1].evaluateDeBoorT(t);
    const double yaw_error = direction.head<2>().squaredNorm() < 1e-4 ? 0.0
        : wrap(std::atan2(direction.y(), direction.x()) - odom_yaw_);
    cmd.angular.z = std::clamp(kp_yaw_ * yaw_error, -max_vyaw_, max_vyaw_);
    if (std::abs(yaw_error) > heading_threshold_)
    {
      publish(cmd, "TURNING", true);
      return;
    }
    elapsed_ += dt;
    pos = traj_[0].evaluateDeBoorT(std::min(elapsed_, duration_));
    Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
    if (elapsed_ < duration_) velocity = traj_[1].evaluateDeBoorT(elapsed_);
    Eigen::Vector2d world = velocity.head<2>() + kp_pos_ * (pos - odom_pos_).head<2>();
    const double limit = std::max(max_vx_, max_vy_);
    if (world.norm() > limit) world *= limit / world.norm();
    const double c = std::cos(odom_yaw_), s = std::sin(odom_yaw_);
    cmd.linear.x = std::clamp(c*world.x() + s*world.y(), -max_vx_, max_vx_);
    cmd.linear.y = std::clamp(-s*world.x() + c*world.y(), -max_vy_, max_vy_);
    publish(cmd, "TRACKING");
  }

  rclcpp::Subscription<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr enable_sub_;
  rclcpp::Subscription<std_msgs::msg::Header>::SharedPtr mode_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr frozen_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::vector<UniformBspline> traj_;
  Eigen::Vector3d odom_pos_{Eigen::Vector3d::Zero()};
  bool active_{false}, have_odom_{false}, enabled_{false}, require_enable_{false};
  bool input_ready_{false};
  bool goal_received_{false};
  double enabled_stamp_{0.0}, goal_stamp_{0.0};
  double ready_time_{-1e20};
  double enable_time_{-1e20}, enable_timeout_{0.5};
  double odom_yaw_{0.0}, odom_time_{0.0}, last_tick_{0.0}, elapsed_{0.0}, duration_{0.0};
  double time_forward_, heading_threshold_, kp_pos_, kp_yaw_, max_vx_, max_vy_, max_vyaw_;
  double finish_dist_, odom_timeout_, max_start_age_;
  std::string state_;
};
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<scan_planner::ClosedLoopController>());
  rclcpp::shutdown();
  return 0;
}
