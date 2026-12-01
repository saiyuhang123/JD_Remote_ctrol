#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <vector>

#include "geometry_msgs/msg/twist.hpp"
#include "kybot_nav2/cmd_vel_bridge.hpp"
#include "rclcpp/rclcpp.hpp"
#include "std_msgs/msg/bool.hpp"
#include "yhs_can_interfaces/msg/ctrl_cmd.hpp"
#include "yhs_can_interfaces/msg/io_cmd.hpp"

using kybot_nav2::GEAR_D;
using kybot_nav2::GEAR_N;
using kybot_nav2::GEAR_R;
using kybot_nav2::KybotCmdVelBridge;
using kybot_nav2::steering_degrees;

TEST(CmdVelBridgeMath, SteeringDegreesClampingAndZero)
{
  EXPECT_DOUBLE_EQ(steering_degrees(0.0, 0.5, 0.6, 45.0), 0.0);
  EXPECT_DOUBLE_EQ(steering_degrees(1e-10, 0.5, 0.6, 45.0), 0.0);
  EXPECT_NEAR(steering_degrees(0.6, 1.0, 0.6, 45.0), 45.0, 1e-6);
  EXPECT_DOUBLE_EQ(steering_degrees(0.1, 10.0, 0.6, 30.0), 30.0);
  EXPECT_DOUBLE_EQ(steering_degrees(0.1, -10.0, 0.6, 30.0), -30.0);
}

TEST(CmdVelBridgeNode, ReleasesMovesAndEstopsWithoutHardware)
{
  rclcpp::init(0, nullptr);
  {
    auto bridge = std::make_shared<KybotCmdVelBridge>();
    auto fixture = std::make_shared<rclcpp::Node>("kybot_bridge_cpp_test_fixture");
    std::vector<yhs_can_interfaces::msg::CtrlCmd> commands;
    std::vector<yhs_can_interfaces::msg::IoCmd> io_states;

    auto ctrl_sub = fixture->create_subscription<yhs_can_interfaces::msg::CtrlCmd>(
      "/ctrl_cmd", 10,
      [&](const yhs_can_interfaces::msg::CtrlCmd::SharedPtr msg) { commands.push_back(*msg); });
    auto io_sub = fixture->create_subscription<yhs_can_interfaces::msg::IoCmd>(
      "/io_cmd", 10,
      [&](const yhs_can_interfaces::msg::IoCmd::SharedPtr msg) { io_states.push_back(*msg); });
    auto stop_pub = fixture->create_publisher<std_msgs::msg::Bool>("/emergency_stop", 10);
    auto teleop_pub = fixture->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel_teleop", 10);

    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(bridge);
    executor.add_node(fixture);

    auto spin_until = [&](auto predicate, double timeout_s = 3.0) {
      const auto deadline = std::chrono::steady_clock::now() +
        std::chrono::duration_cast<std::chrono::nanoseconds>(
          std::chrono::duration<double>(timeout_s));
      while (std::chrono::steady_clock::now() < deadline) {
        executor.spin_some(std::chrono::milliseconds(20));
        if (predicate()) {
          return true;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
      }
      return false;
    };

    ASSERT_TRUE(spin_until([&]() {
      return stop_pub->get_subscription_count() > 0 && bridge->stop_subscription_count() > 0;
    }));

    std_msgs::msg::Bool release;
    release.data = false;
    stop_pub->publish(release);
    ASSERT_TRUE(spin_until([&]() { return !bridge->estopped(); }));

    geometry_msgs::msg::Twist cmd;
    cmd.linear.x = 0.2;
    cmd.angular.z = 0.2;
    ASSERT_TRUE(spin_until([&]() {
      teleop_pub->publish(cmd);
      return !commands.empty() && !io_states.empty() && io_states.back().io_cmd_enable &&
        std::abs(commands.back().ctrl_cmd_velocity - 0.2f) < 1e-5f &&
        commands.back().ctrl_cmd_gear == GEAR_D;
    }));
    EXPECT_GT(commands.back().ctrl_cmd_steering, 0.0f);
    EXPECT_TRUE(io_states.back().io_cmd_enable);

    std_msgs::msg::Bool stop;
    stop.data = true;
    stop_pub->publish(stop);
    ASSERT_TRUE(spin_until([&]() {
      return bridge->estopped() && !io_states.empty() && !io_states.back().io_cmd_enable;
    }));
    EXPECT_EQ(commands.back().ctrl_cmd_gear, GEAR_N);
    EXPECT_FLOAT_EQ(commands.back().ctrl_cmd_velocity, 0.0f);
  }
  rclcpp::shutdown();
}
