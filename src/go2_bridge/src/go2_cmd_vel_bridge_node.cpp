// Go2 execution is a separate, initially paused process. Dry run skips SDK setup.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <stdexcept>
#include <string>
#include <fcntl.h>
#include <sys/file.h>
#include <unistd.h>

#include <geometry_msgs/msg/twist.hpp>
#include <geometry_msgs/msg/twist_stamped.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <std_msgs/msg/string.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>

#include <unitree/robot/channel/channel_factory.hpp>
#include <unitree/robot/go2/sport/sport_client.hpp>

class Go2CmdVelBridge : public rclcpp::Node
{
public:
  Go2CmdVelBridge() : Node("go2_cmd_vel_bridge_node")
  {
    dry_run_ = declare_parameter("dry_run", true);
    const int domain = declare_parameter("domain_id", 0);
    const auto interface = declare_parameter<std::string>("network_interface", "eth0");
    const auto lock_path = declare_parameter<std::string>("motion_lock_path", "/tmp/go2_motion.lock");
    cmd_timeout_ = declare_parameter("cmd_timeout", 0.3);
    const double rate = declare_parameter("send_rate", 50.0);
    max_vx_ = declare_parameter("max_vx", 0.3);
    max_vy_ = declare_parameter("max_vy", 0.2);
    max_vyaw_ = declare_parameter("max_vyaw", 0.5);
    require_keyboard_ = declare_parameter("require_keyboard_session", true);
    for (double value : {cmd_timeout_, rate, max_vx_, max_vy_, max_vyaw_}) {
      if (!std::isfinite(value) || value <= 0.0) {
        throw std::invalid_argument("Timeout, rate and speed limits must be positive and finite");
      }
    }
    if (!dry_run_) {
      lock_fd_ = open(lock_path.c_str(), O_CREAT | O_RDWR, 0600);
      if (lock_fd_ < 0) throw std::runtime_error("Cannot open motion lock: " + lock_path);
      if (flock(lock_fd_, LOCK_EX | LOCK_NB) != 0) {
        close(lock_fd_);
        lock_fd_ = -1;
        throw std::runtime_error("Another executor owns motion lock: " + lock_path);
      }
      unitree::robot::ChannelFactory::Instance()->Init(domain, interface);
      sport_client_ = std::make_unique<unitree::robot::go2::SportClient>();
      sport_client_->SetTimeout(0.2f);
      sport_client_->Init();
      stopped_ = false;  // The first paused tick requests StopMove and checks its result.
    }
    const bool stamped = declare_parameter("use_stamped_commands", true);
    if (stamped) {
      stamped_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
        "execution/command", rclcpp::SensorDataQoS(),
        [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr message) {
          if (mode_ != "AUTO") return;
          const double stamp = rclcpp::Time(message->header.stamp).seconds();
          const double age = now().seconds() - stamp;
          if (message->header.frame_id != "scan_body_reference" ||
              age < -0.05 || age > cmd_timeout_ || stamp < enabled_stamp_) {
            have_command_ = false;
            return;
          }
          if (auto_goal_received_) acceptCommand(message->twist);
        });
    } else {
      cmd_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "cmd_vel", 1, [this](geometry_msgs::msg::Twist::ConstSharedPtr message) {
          if (mode_ == "AUTO" && auto_goal_received_) acceptCommand(*message);
        });
    }
    manual_sub_ = create_subscription<geometry_msgs::msg::TwistStamped>(
      "execution/manual_command", rclcpp::SensorDataQoS(),
      [this](geometry_msgs::msg::TwistStamped::ConstSharedPtr message) {
        if (mode_ != "MANUAL") return;
        const double stamp = rclcpp::Time(message->header.stamp).seconds();
        const double age = now().seconds() - stamp;
        if (message->header.frame_id != "scan_body_reference" || age < -0.05 ||
            age > cmd_timeout_ || stamp < enabled_stamp_) {
          have_command_ = false;
          return;
        }
        acceptCommand(message->twist);
      });
    keyboard_sub_ = create_subscription<std_msgs::msg::Bool>("execution/keyboard_alive", 1,
      [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        keyboard_alive_ = message->data;
        keyboard_time_ = steadySeconds();
        if (!keyboard_alive_ && require_keyboard_) pause();
      });
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>("/go2/planning/goal", 1,
      [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr message) {
        if (mode_ == "AUTO" && rclcpp::Time(message->header.stamp).seconds() >= enabled_stamp_) {
          auto_goal_received_ = true;
          enabled_time_ = steadySeconds();
        }
      });
    ready_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/go2/input_ready", 1, [this](std_msgs::msg::Bool::ConstSharedPtr message) {
        input_ready_ = message->data;
        ready_time_ = steadySeconds();
        if (!input_ready_) pause();
      });
    enabled_pub_ = create_publisher<std_msgs::msg::Bool>("execution/enabled", 1);
    mode_pub_ = create_publisher<std_msgs::msg::Header>("execution/mode", 1);
    applied_pub_ = create_publisher<geometry_msgs::msg::Twist>("execution/applied_cmd", 1);
    status_pub_ = create_publisher<std_msgs::msg::String>("execution/status", 1);
    resume_service_ = create_service<std_srvs::srv::Trigger>("~/resume",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = enterMode("AUTO");
        response->message = response->success ? "AUTO: select a new goal" :
          "Mode rejected: check soft estop, SLAM, keyboard and stop status";
      });
    manual_service_ = create_service<std_srvs::srv::Trigger>("~/manual",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        response->success = enterMode("MANUAL");
        response->message = response->success ? "MANUAL" : "Manual mode rejected";
      });
    estop_service_ = create_service<std_srvs::srv::Trigger>("~/soft_estop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        estop_ = true;
        pause();
        response->success = stopMotion();
        response->message = "Soft estop latched";
      });
    reset_service_ = create_service<std_srvs::srv::Trigger>("~/reset_soft_estop",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
             std_srvs::srv::Trigger::Response::SharedPtr response) {
        pause();
        response->success = stopMotion();
        if (response->success) {estop_ = false; mode_ = "PAUSED";}
        response->message = response->success ? "PAUSED: select M or P" : "Stop pending";
      });
    stop_service_ = makeApiService("~/stop", [this]() {return stopMotion() ? 0 : -1;});
    stand_up_service_ = makeApiService("~/stand_up", [this]() {return sport_client_->StandUp();});
    stand_down_service_ = makeApiService("~/stand_down", [this]() {return sport_client_->StandDown();});
    balance_service_ = makeApiService("~/balance_stand", [this]() {return sport_client_->BalanceStand();});
    damp_service_ = makeApiService("~/damp", [this]() {return sport_client_->Damp();});
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this]() {tick();});
    RCLCPP_INFO(get_logger(), "%s starts PAUSED. ~/resume enables following, ~/stop latches pause",
                dry_run_ ? "DRY_RUN" : "LIVE Go2 executor");
  }

  ~Go2CmdVelBridge() override
  {
    if (sport_client_) {
      try {
        sport_client_->StopMove();
        unitree::robot::ChannelFactory::Instance()->Release();
      } catch (const std::exception &error) {
        RCLCPP_ERROR(get_logger(), "Shutdown stop failed: %s", error.what());
      }
    }
    if (lock_fd_ >= 0) close(lock_fd_);
  }

private:
  static double steadySeconds()
  {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
  }

  bool ready() const
  {
    return input_ready_ && steadySeconds() - ready_time_ <= 0.5;
  }

  bool keyboardConnected() const
  {
    return keyboard_alive_ && steadySeconds() - keyboard_time_ <= 0.5;
  }

  bool enterMode(const std::string &mode)
  {
    pause();
    const bool stopped = stopMotion();
    if (estop_ || !ready() || (require_keyboard_ && !keyboardConnected()) || !stopped) return false;
    mode_ = mode;
    enabled_ = true;
    enabled_stamp_ = now().seconds();
    enabled_time_ = steadySeconds();
    return true;
  }

  void pause()
  {
    enabled_ = false;
    have_command_ = false;
    auto_goal_received_ = false;
    mode_ = estop_ ? "SOFT_ESTOP" : "PAUSED";
    if (enabled_pub_) {
      std_msgs::msg::Bool disabled;
      disabled.data = false;
      enabled_pub_->publish(disabled);
    }
  }

  bool stopMotion()
  {
    if (!dry_run_ && sport_client_->StopMove() != 0) {
      stopped_ = false;
      return false;
    }
    stopped_ = true;
    return true;
  }

  void acceptCommand(const geometry_msgs::msg::Twist &message)
  {
    have_command_ = false;
    if (!enabled_ || estop_ || !ready() || (require_keyboard_ && !keyboardConnected()) ||
        !std::isfinite(message.linear.x) ||
        !std::isfinite(message.linear.y) || !std::isfinite(message.angular.z)) return;
    command_.linear.x = std::clamp(message.linear.x, -max_vx_, max_vx_);
    command_.linear.y = std::clamp(message.linear.y, -max_vy_, max_vy_);
    command_.angular.z = std::clamp(message.angular.z, -max_vyaw_, max_vyaw_);
    command_time_ = steadySeconds();
    have_command_ = true;
  }

  void tick()
  {
    const double current = steadySeconds();
    if (!ready() || (require_keyboard_ && !keyboardConnected()) ||
        (enabled_ && mode_ == "MANUAL" && current - enabled_time_ > cmd_timeout_ &&
        (!have_command_ || current - command_time_ > cmd_timeout_))) pause();
    if (enabled_ && mode_ == "AUTO" && auto_goal_received_ &&
        current - enabled_time_ > cmd_timeout_ &&
        (!have_command_ || current - command_time_ > cmd_timeout_)) pause();
    geometry_msgs::msg::Twist applied;
    if (enabled_ && have_command_ && current - command_time_ <= cmd_timeout_) {
      applied = command_;
      if (applied.linear.x == 0.0 && applied.linear.y == 0.0 && applied.angular.z == 0.0) {
        if (!stopped_ && !stopMotion()) pause();
      } else {
        stopped_ = false;
        if (!dry_run_ && sport_client_->Move(
              applied.linear.x, applied.linear.y, applied.angular.z) != 0) {
          pause();
          stopMotion();
          applied = geometry_msgs::msg::Twist();
          RCLCPP_ERROR(get_logger(), "Move failed. Execution paused");
        }
      }
    } else if (!stopped_) {
      stopMotion();
    }
    std_msgs::msg::Bool enabled;
    enabled.data = enabled_ && mode_ == "AUTO";
    enabled_pub_->publish(enabled);
    std_msgs::msg::Header mode;
    mode.frame_id = mode_;
    mode.stamp = rclcpp::Time(static_cast<int64_t>(enabled_stamp_ * 1e9), RCL_ROS_TIME);
    mode_pub_->publish(mode);
    applied_pub_->publish(applied);
    std_msgs::msg::String status;
    status.data = "{\"mode\":\"" + mode_ + "\",\"dry_run\":" + (dry_run_ ? "true" : "false") +
      ",\"soft_estop\":" + (estop_ ? "true" : "false") +
      ",\"slam_ready\":" + (ready() ? "true" : "false") +
      ",\"keyboard_connected\":" + (keyboardConnected() ? "true" : "false") +
      ",\"stop_pending\":" + ((!stopped_ && !enabled_) ? "true" : "false") + "}";
    status_pub_->publish(status);
  }

  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr makeApiService(
    const std::string &name, std::function<int32_t()> function)
  {
    return create_service<std_srvs::srv::Trigger>(name,
      [this, function](const std_srvs::srv::Trigger::Request::SharedPtr,
                      std_srvs::srv::Trigger::Response::SharedPtr response) {
        pause();
        stopMotion();
        // Posture actions, including Damp, remain available after a failed StopMove.
        const int32_t result = dry_run_ ? 0 : function();
        response->success = result == 0;
        if (response->success) stopped_ = true;
        response->message = response->success ? "Paused; request completed" : "Request failed; execution paused";
      });
  }

  bool dry_run_{true}, enabled_{false}, input_ready_{false}, have_command_{false}, stopped_{true};
  bool estop_{false}, keyboard_alive_{false}, require_keyboard_{true}, auto_goal_received_{false};
  double keyboard_time_{-1e20};
  std::string mode_{"PAUSED"};
  int lock_fd_{-1};
  double cmd_timeout_, max_vx_, max_vy_, max_vyaw_;
  double ready_time_{-1e20}, command_time_{-1e20}, enabled_stamp_{0.0}, enabled_time_{-1e20};
  geometry_msgs::msg::Twist command_;
  std::unique_ptr<unitree::robot::go2::SportClient> sport_client_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr stamped_sub_;
  rclcpp::Subscription<geometry_msgs::msg::TwistStamped>::SharedPtr manual_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr keyboard_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr ready_sub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr enabled_pub_;
  rclcpp::Publisher<std_msgs::msg::Header>::SharedPtr mode_pub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr applied_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr resume_service_, stop_service_,
    stand_up_service_, stand_down_service_, balance_service_, damp_service_,
    manual_service_, estop_service_, reset_service_;
};

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<Go2CmdVelBridge>());
  rclcpp::shutdown();
  return 0;
}
