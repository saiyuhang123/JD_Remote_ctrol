#ifndef KYBOT_NAV2__CMD_VEL_BRIDGE_HPP_
#define KYBOT_NAV2__CMD_VEL_BRIDGE_HPP_

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "yhs_can_interfaces/msg/ctrl_cmd.hpp"
#include "yhs_can_interfaces/msg/io_cmd.hpp"

namespace kybot_nav2
{

constexpr uint8_t GEAR_DISABLE = 0;
constexpr uint8_t GEAR_P = 1;
constexpr uint8_t GEAR_R = 2;
constexpr uint8_t GEAR_N = 3;
constexpr uint8_t GEAR_D = 4;

inline double steering_degrees(double linear, double angular, double wheel_base, double maximum)
{
  if (std::abs(linear) <= 1e-9) {
    return 0.0;
  }
  constexpr double kRadToDeg = 180.0 / M_PI;
  const double steering = std::atan(wheel_base * angular / linear) * kRadToDeg;
  return std::clamp(steering, -maximum, maximum);
}

class KybotCmdVelBridge : public rclcpp::Node
{
public:
  explicit KybotCmdVelBridge(const rclcpp::NodeOptions & options = rclcpp::NodeOptions())
  : Node("kybot_cmd_vel_bridge", options)
  {
    wheel_base_ = declare_numeric_parameter("wheel_base", 0.6);
    max_steering_ = declare_numeric_parameter("max_steering", 45.0);
    max_velocity_ = declare_numeric_parameter("max_velocity", 0.5);
    timeout_ = declare_numeric_parameter("cmd_vel_timeout", 0.5);
    deadband_ = declare_numeric_parameter("velocity_deadband", 0.01);
    const double rate = declare_numeric_parameter("control_rate", 100.0);
    if (std::min({wheel_base_, max_steering_, max_velocity_, timeout_, rate}) <= 0.0) {
      throw std::invalid_argument("KYBOT 控制桥的轴距、限幅、超时和频率必须为正数");
    }

    ctrl_pub_ = create_publisher<yhs_can_interfaces::msg::CtrlCmd>("ctrl_cmd", 1);
    io_pub_ = create_publisher<yhs_can_interfaces::msg::IoCmd>("io_cmd", 1);
    stop_pub_ = create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);

    use_twist_mux_ = declare_parameter<bool>("use_twist_mux", false);

    auto_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 10,
      [this](const geometry_msgs::msg::Twist::SharedPtr msg) { receive_auto(*msg); });
    if (!use_twist_mux_) {
      teleop_sub_ = create_subscription<geometry_msgs::msg::Twist>(
        "/cmd_vel_teleop", 10,
        [this](const geometry_msgs::msg::Twist::SharedPtr msg) { receive_teleop(*msg); });
    }
    stop_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/emergency_stop", 10,
      [this](const std_msgs::msg::Bool::SharedPtr msg) { receive_stop(*msg); });

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / rate));
    timer_ = create_wall_timer(period, [this]() { update(); });

    publish_stop();
    RCLCPP_INFO(get_logger(), "KYBOT YHS 控制桥已启动；默认急停，等待解除急停和速度指令");
  }

  void shutdown_stop()
  {
    if (timer_) {
      timer_->cancel();
    }
    estopped_ = true;
    publish_zero();
    publish_stop();
  }

  bool estopped() const { return estopped_; }
  size_t stop_subscription_count() const { return stop_pub_->get_subscription_count(); }

private:
  struct StampedTwist
  {
    geometry_msgs::msg::Twist msg;
    std::chrono::steady_clock::time_point stamp;
  };

  double declare_numeric_parameter(const std::string & name, double default_value)
  {
    rcl_interfaces::msg::ParameterDescriptor desc;
    desc.dynamic_typing = true;
    const auto val = declare_parameter(name, rclcpp::ParameterValue(default_value), desc);
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) {
      return static_cast<double>(val.get<int64_t>());
    }
    if (val.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) {
      return val.get<double>();
    }
    throw std::invalid_argument("Parameter '" + name + "' must be numeric");
  }

  void receive_auto(const geometry_msgs::msg::Twist & msg)
  {
    auto_command_ = StampedTwist{msg, std::chrono::steady_clock::now()};
  }

  void receive_teleop(const geometry_msgs::msg::Twist & msg)
  {
    teleop_command_ = StampedTwist{msg, std::chrono::steady_clock::now()};
  }

  void receive_stop(const std_msgs::msg::Bool & msg)
  {
    const bool requested = msg.data;
    const bool changed = (requested != estopped_);
    if (changed) {
      auto_command_.reset();
      teleop_command_.reset();
    }
    estopped_ = requested;
    if (requested) {
      publish_zero();
    }
    if (changed) {
      publish_stop();
    }
  }

  void publish_stop()
  {
    std_msgs::msg::Bool msg;
    msg.data = estopped_;
    stop_pub_->publish(msg);
  }

  void publish_zero()
  {
    publish_control(GEAR_N, 0.0, 0.0, false);
  }

  void publish_control(uint8_t gear, double velocity, double steering, bool enable)
  {
    yhs_can_interfaces::msg::CtrlCmd command;
    command.ctrl_cmd_gear = gear;
    command.ctrl_cmd_velocity = static_cast<float>(velocity);
    command.ctrl_cmd_steering = static_cast<float>(steering);
    ctrl_pub_->publish(command);

    yhs_can_interfaces::msg::IoCmd io;
    io.io_cmd_enable = enable;
    io_pub_->publish(io);
  }

  std::optional<geometry_msgs::msg::Twist> selected_command() const
  {
    const auto now = std::chrono::steady_clock::now();
    if (teleop_command_.has_value()) {
      const double age = std::chrono::duration<double>(now - teleop_command_->stamp).count();
      if (age <= timeout_) {
        return teleop_command_->msg;
      }
    }
    if (auto_command_.has_value()) {
      const double age = std::chrono::duration<double>(now - auto_command_->stamp).count();
      if (age <= timeout_) {
        return auto_command_->msg;
      }
    }
    return std::nullopt;
  }

  void update()
  {
    if (estopped_) {
      if (activated_) {
        publish_zero();
      }
      activated_ = false;
      return;
    }

    const auto command = selected_command();
    if (!command.has_value()) {
      if (activated_) {
        publish_zero();
      }
      activated_ = false;
      return;
    }

    const double linear = std::clamp(command->linear.x, -max_velocity_, max_velocity_);
    double steering = steering_degrees(linear, command->angular.z, wheel_base_, max_steering_);
    uint8_t gear = GEAR_N;
    double velocity = 0.0;
    if (linear > deadband_) {
      gear = GEAR_D;
      velocity = linear;
    } else if (linear < -deadband_) {
      gear = GEAR_R;
      velocity = -linear;
    } else {
      gear = GEAR_N;
      velocity = 0.0;
      steering = 0.0;
    }
    publish_control(gear, velocity, steering, true);
    activated_ = true;
  }

  double wheel_base_{0.6};
  double max_steering_{45.0};
  double max_velocity_{0.5};
  double timeout_{0.5};
  double deadband_{0.01};
  bool use_twist_mux_{false};

  std::optional<StampedTwist> auto_command_;
  std::optional<StampedTwist> teleop_command_;
  bool estopped_{true};
  bool activated_{false};

  rclcpp::Publisher<yhs_can_interfaces::msg::CtrlCmd>::SharedPtr ctrl_pub_;
  rclcpp::Publisher<yhs_can_interfaces::msg::IoCmd>::SharedPtr io_pub_;
  rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr stop_pub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr auto_sub_;
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr teleop_sub_;
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr stop_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace kybot_nav2

#endif  // KYBOT_NAV2__CMD_VEL_BRIDGE_HPP_
