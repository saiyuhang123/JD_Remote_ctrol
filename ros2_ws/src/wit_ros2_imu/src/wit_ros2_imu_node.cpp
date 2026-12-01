#include <chrono>
#include <cmath>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <thread>

#include "imu_msg/msg/imu_data.hpp"
#include "rcl_interfaces/msg/parameter_descriptor.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "wit_ros2_imu/serial_port.hpp"
#include "wit_ros2_imu/wit_imu_core.hpp"

namespace wit_ros2_imu
{

namespace
{
double monotonic_seconds()
{
  return std::chrono::duration<double>(
    std::chrono::steady_clock::now().time_since_epoch()).count();
}
}  // namespace

class ImuDriverNode : public rclcpp::Node
{
public:
  ImuDriverNode()
  : Node("imuDriverNode")
  {
    port_ = declare_parameter<std::string>("port", "/dev/imu_usb");
    baudrate_ = static_cast<int>(declare_parameter<int64_t>("baudrate", 230400));
    const std::string protocol_str = declare_parameter<std::string>("protocol", "RS485_HIGH");
    modbus_id_ = static_cast<uint8_t>(declare_parameter<int64_t>("modbusID", 0x50));
    publish_rate_ = declare_numeric_parameter("publish_rate", 100.0);
    print_debug_ = declare_parameter<bool>("print_debug", false);
    frame_id_ = declare_parameter<std::string>("frame_id", "imu_link");
    rs485_batch_read_ = declare_parameter<bool>("rs485_batch_read", true);

    if (publish_rate_ <= 0.0) {
      throw std::invalid_argument("publish_rate must be positive");
    }

    protocol_ = parse_protocol(protocol_str);

    serial_port_ = std::make_unique<PosixSerialPort>();
    serial_port_->open(port_, baudrate_);
    RCLCPP_INFO(get_logger(), "Serial opened: %s @ %d", port_.c_str(), baudrate_);

    core_ = std::make_unique<WitImuCore>(
      protocol_,
      modbus_id_,
      rs485_batch_read_,
      frame_id_,
      [this]() { return this->get_clock()->now(); },
      []() { return monotonic_seconds(); },
      [this](const std::string & msg) { RCLCPP_WARN(this->get_logger(), "%s", msg.c_str()); });

    imu_pub_ = create_publisher<sensor_msgs::msg::Imu>("imu/data", 10);
    imu_rpy_pub_ = create_publisher<imu_msg::msg::ImuData>("imu/ImuDataWithRPY", 10);

    const auto period = std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::duration<double>(1.0 / publish_rate_));
    publish_timer_ = create_wall_timer(period, [this]() { publish_imu(); });

    if (print_debug_) {
      debug_timer_ = create_wall_timer(
        std::chrono::milliseconds(100), [this]() { print_msg(); });
    }

    reader_thread_ = std::thread([this]() { reader_loop(); });
    RCLCPP_INFO(get_logger(), "Serial reader thread started");
  }

  ~ImuDriverNode() override
  {
    shutdown();
  }

  void shutdown()
  {
    if (core_) {
      core_->stop_reader();
    }
    if (serial_port_) {
      serial_port_->request_stop();
    }
    if (reader_thread_.joinable()) {
      reader_thread_.join();
      if (rclcpp::ok()) {
        RCLCPP_INFO(get_logger(), "Reader thread joined");
      }
    }
    if (serial_port_ && serial_port_->is_open()) {
      serial_port_->close();
      if (rclcpp::ok()) {
        RCLCPP_INFO(get_logger(), "Serial port closed");
      }
    }
  }

private:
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

  void reader_loop()
  {
    try {
      if (is_ttl_or_can(protocol_)) {
        core_->read_ttl_can_loop(*serial_port_);
      } else {
        core_->read_rs485_loop(*serial_port_);
      }
    } catch (const std::exception & e) {
      if (core_->is_reader_running()) {
        RCLCPP_ERROR(get_logger(), "Reader thread error: %s", e.what());
      }
    }
  }

  void publish_imu()
  {
    sensor_msgs::msg::Imu imu_msg;
    imu_msg::msg::ImuData imu_rpy_msg;
    if (!core_->build_publish_messages(imu_msg, imu_rpy_msg)) {
      return;
    }
    imu_pub_->publish(imu_msg);
    imu_rpy_pub_->publish(imu_rpy_msg);
  }

  void print_msg()
  {
    constexpr double kRadToDeg = 180.0 / M_PI;
    const auto acc = core_->latest_acc();
    const auto gyro = core_->latest_gyro();
    const auto angle = core_->latest_angle();
    const auto mag = core_->latest_mag();
    std::printf("Accel: x=%+12.3f | y=%+12.3f | z=%+12.3f m/s²\n", acc[0], acc[1], acc[2]);
    std::printf("Gyro:  x=%+12.3f | y=%+12.3f | z=%+12.3f °/s\n",
      gyro[0] * kRadToDeg, gyro[1] * kRadToDeg, gyro[2] * kRadToDeg);
    std::printf("Angle: x=%+12.3f | y=%+12.3f | z=%+12.3f °\n",
      angle[0] * kRadToDeg, angle[1] * kRadToDeg, angle[2] * kRadToDeg);
    std::printf("Mag:   x=%+12.3f | y=%+12.3f | z=%+12.3f\n", mag[0], mag[1], mag[2]);
    std::printf("\033[H\033[J");
    std::fflush(stdout);
  }

  std::string port_;
  int baudrate_{230400};
  ProtocolType protocol_{ProtocolType::RS485_HIGH};
  uint8_t modbus_id_{0x50};
  double publish_rate_{100.0};
  bool print_debug_{false};
  std::string frame_id_{"imu_link"};
  bool rs485_batch_read_{true};

  std::unique_ptr<PosixSerialPort> serial_port_;
  std::unique_ptr<WitImuCore> core_;
  std::thread reader_thread_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<imu_msg::msg::ImuData>::SharedPtr imu_rpy_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  rclcpp::TimerBase::SharedPtr debug_timer_;
};

}  // namespace wit_ros2_imu

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<wit_ros2_imu::ImuDriverNode>();
  rclcpp::spin(node);
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}
