// tf_odom_bridge_node
//
// Bridges Voxel-SLAM's pose output (TF: slam_world_frame -> slam_body_frame,
// i.e. camera_init -> aft_mapped) to the LIO-style odometry interface expected
// by SCAN-Planner's real-world mode:
//   /LIO/odom_imu     : IMU pose in world (Voxel-SLAM state), used as grid_map "sensor_pose"
//   /LIO/odom_vehicle : vehicle/base pose in world, used as planner/closed-loop "body_pose"
//
// Also broadcasts TF world -> base (for RViz RobotModel) and an identity
// world -> camera_init static TF so all visualized data share one frame.

#include <algorithm>
#include <chrono>
#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Transform.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2_ros/buffer.h>
#include <tf2_ros/static_transform_broadcaster.h>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2_ros/transform_listener.h>

class TfOdomBridge : public rclcpp::Node
{
public:
  TfOdomBridge()
  : Node("tf_odom_bridge_node")
  {
    world_frame_ = declare_parameter<std::string>("world_frame", "world");
    slam_world_frame_ = declare_parameter<std::string>("slam_world_frame", "camera_init");
    slam_body_frame_ = declare_parameter<std::string>("slam_body_frame", "aft_mapped");
    base_frame_ = declare_parameter<std::string>("base_frame", "base");
    imu_frame_ = declare_parameter<std::string>("imu_frame", "aft_mapped");
    unify_frames_ = declare_parameter<bool>("unify_frames", true);
    broadcast_base_tf_ = declare_parameter<bool>("broadcast_base_tf", true);
    publish_rate_ = declare_parameter<double>("publish_rate", 50.0);
    base_offset_ = declare_parameter<std::vector<double>>(
      "base_offset", std::vector<double>{0.0, 0.0, 0.0});
    base_offset_rpy_ = declare_parameter<std::vector<double>>(
      "base_offset_rpy", std::vector<double>{0.0, 0.0, 0.0});
    odom_imu_topic_ = declare_parameter<std::string>("odom_imu_topic", "/LIO/odom_imu");
    odom_vehicle_topic_ =
      declare_parameter<std::string>("odom_vehicle_topic", "/LIO/odom_vehicle");

    if (base_offset_.size() != 3 || base_offset_rpy_.size() != 3) {
      throw std::runtime_error("base_offset / base_offset_rpy must have 3 elements");
    }

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_);
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
    static_tf_broadcaster_ = std::make_unique<tf2_ros::StaticTransformBroadcaster>(*this);

    odom_imu_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_imu_topic_, 20);
    odom_vehicle_pub_ = create_publisher<nav_msgs::msg::Odometry>(odom_vehicle_topic_, 20);

    if (unify_frames_) {
      geometry_msgs::msg::TransformStamped t;
      t.header.stamp = now();
      t.header.frame_id = world_frame_;
      t.child_frame_id = slam_world_frame_;
      t.transform.rotation.w = 1.0;
      static_tf_broadcaster_->sendTransform(t);
    }

    const double period = 1.0 / std::max(1.0, publish_rate_);
    timer_ = create_wall_timer(
      std::chrono::duration<double>(period), std::bind(&TfOdomBridge::tick, this));

    RCLCPP_INFO(
      get_logger(), "TF->odom bridge: %s->%s => %s + %s (%.0f Hz)",
      slam_world_frame_.c_str(), slam_body_frame_.c_str(), odom_imu_topic_.c_str(),
      odom_vehicle_topic_.c_str(), publish_rate_);
  }

private:
  void tick()
  {
    geometry_msgs::msg::TransformStamped tf;
    try {
      tf = tf_buffer_->lookupTransform(slam_world_frame_, slam_body_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "waiting for TF %s->%s: %s",
        slam_world_frame_.c_str(), slam_body_frame_.c_str(), ex.what());
      return;
    }

    // T_world_body = pose of the SLAM body (IMU) in world
    const tf2::Quaternion q_body(
      tf.transform.rotation.x, tf.transform.rotation.y, tf.transform.rotation.z,
      tf.transform.rotation.w);
    const tf2::Vector3 t_body(
      tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z);
    const tf2::Transform T_world_body(q_body, t_body);

    // T_body_base: configurable rigid offset from IMU to robot base
    const tf2::Quaternion q_base =
      tf2::Quaternion(tf2::Vector3(0, 0, 1), base_offset_rpy_[2]) *
      tf2::Quaternion(tf2::Vector3(0, 1, 0), base_offset_rpy_[1]) *
      tf2::Quaternion(tf2::Vector3(1, 0, 0), base_offset_rpy_[0]);
    const tf2::Transform T_body_base(
      q_base, tf2::Vector3(base_offset_[0], base_offset_[1], base_offset_[2]));
    const tf2::Transform T_world_base = T_world_body * T_body_base;

    // World-frame velocity by finite difference (matches the twist convention
    // used by scan_planner's go2_kinematic_sim: linear.x/y/z are world-frame).
    const rclcpp::Time stamp(tf.header.stamp);
    tf2::Vector3 vel_world(0.0, 0.0, 0.0);
    if (have_prev_) {
      const double dt = (stamp - prev_stamp_).seconds();
      if (dt > 1e-4 && dt < 1.0) {
        vel_world = (t_body - prev_pos_) / dt;
      }
    }
    prev_pos_ = t_body;
    prev_stamp_ = stamp;
    have_prev_ = true;

    odom_imu_pub_->publish(makeOdom(stamp, T_world_body, vel_world, imu_frame_));
    odom_vehicle_pub_->publish(makeOdom(stamp, T_world_base, vel_world, base_frame_));

    if (broadcast_base_tf_) {
      geometry_msgs::msg::TransformStamped base_tf;
      base_tf.header.stamp = stamp;
      base_tf.header.frame_id = world_frame_;
      base_tf.child_frame_id = base_frame_;
      base_tf.transform.translation.x = T_world_base.getOrigin().x();
      base_tf.transform.translation.y = T_world_base.getOrigin().y();
      base_tf.transform.translation.z = T_world_base.getOrigin().z();
      const tf2::Quaternion & q = T_world_base.getRotation();
      base_tf.transform.rotation.x = q.x();
      base_tf.transform.rotation.y = q.y();
      base_tf.transform.rotation.z = q.z();
      base_tf.transform.rotation.w = q.w();
      tf_broadcaster_->sendTransform(base_tf);
    }
  }

  nav_msgs::msg::Odometry makeOdom(
    const rclcpp::Time & stamp, const tf2::Transform & T, const tf2::Vector3 & vel_world,
    const std::string & child_frame)
  {
    nav_msgs::msg::Odometry odom;
    odom.header.stamp = stamp;
    odom.header.frame_id = world_frame_;
    odom.child_frame_id = child_frame;
    odom.pose.pose.position.x = T.getOrigin().x();
    odom.pose.pose.position.y = T.getOrigin().y();
    odom.pose.pose.position.z = T.getOrigin().z();
    const tf2::Quaternion & q = T.getRotation();
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    odom.twist.twist.linear.x = vel_world.x();
    odom.twist.twist.linear.y = vel_world.y();
    odom.twist.twist.linear.z = vel_world.z();
    return odom;
  }

  // params
  std::string world_frame_, slam_world_frame_, slam_body_frame_, base_frame_, imu_frame_;
  std::string odom_imu_topic_, odom_vehicle_topic_;
  bool unify_frames_{true};
  bool broadcast_base_tf_{true};
  double publish_rate_{50.0};
  std::vector<double> base_offset_, base_offset_rpy_;

  // tf / ros
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  std::unique_ptr<tf2_ros::StaticTransformBroadcaster> static_tf_broadcaster_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_imu_pub_, odom_vehicle_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  // velocity state
  bool have_prev_{false};
  tf2::Vector3 prev_pos_{0, 0, 0};
  rclcpp::Time prev_stamp_{0, 0, RCL_ROS_TIME};
};

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<TfOdomBridge>());
  rclcpp::shutdown();
  return 0;
}
