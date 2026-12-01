#include <atomic>
#include <chrono>
#include <csignal>
#include <memory>

#include "kybot_nav2/cmd_vel_bridge.hpp"
#include "rclcpp/rclcpp.hpp"

namespace
{
std::atomic<bool> g_stop_requested{false};

void signal_handler(int)
{
  g_stop_requested.store(true, std::memory_order_relaxed);
}
}  // namespace

int main(int argc, char ** argv)
{
  std::signal(SIGINT, signal_handler);
  std::signal(SIGTERM, signal_handler);

  rclcpp::init(argc, argv, rclcpp::InitOptions(), rclcpp::SignalHandlerOptions::None);
  auto node = std::make_shared<kybot_nav2::KybotCmdVelBridge>();

  auto shutdown_timer = node->create_wall_timer(
    std::chrono::milliseconds(50),
    [node]() {
      if (g_stop_requested.load(std::memory_order_relaxed)) {
        node->shutdown_stop();
        rclcpp::shutdown();
      }
    });

  rclcpp::spin(node);
  if (rclcpp::ok()) {
    node->shutdown_stop();
    rclcpp::shutdown();
  }
  return 0;
}
