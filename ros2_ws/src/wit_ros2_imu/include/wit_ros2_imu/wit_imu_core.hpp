#ifndef WIT_ROS2_IMU__WIT_IMU_CORE_HPP_
#define WIT_ROS2_IMU__WIT_IMU_CORE_HPP_

#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <deque>
#include <functional>
#include <mutex>
#include <stdexcept>
#include <string>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "imu_msg/msg/imu_data.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "wit_ros2_imu/serial_port.hpp"

namespace wit_ros2_imu
{

enum class ProtocolType
{
  TTL_STD = 1,
  TTL_HIGH = 2,
  CAN_STD = 3,
  CAN_HIGH = 4,
  RS485_STD = 5,
  RS485_HIGH = 6
};

inline ProtocolType parse_protocol(const std::string & s)
{
  if (s == "TTL_STD") { return ProtocolType::TTL_STD; }
  if (s == "TTL_HIGH") { return ProtocolType::TTL_HIGH; }
  if (s == "CAN_STD") { return ProtocolType::CAN_STD; }
  if (s == "CAN_HIGH") { return ProtocolType::CAN_HIGH; }
  if (s == "RS485_STD") { return ProtocolType::RS485_STD; }
  if (s == "RS485_HIGH") { return ProtocolType::RS485_HIGH; }
  throw std::invalid_argument("Unknown protocol: " + s);
}

inline bool is_ttl_or_can(ProtocolType p)
{
  return p == ProtocolType::TTL_STD || p == ProtocolType::TTL_HIGH ||
    p == ProtocolType::CAN_STD || p == ProtocolType::CAN_HIGH;
}

inline bool is_high_precision(ProtocolType p)
{
  return p == ProtocolType::TTL_HIGH || p == ProtocolType::CAN_HIGH ||
    p == ProtocolType::RS485_HIGH;
}

inline int16_t read_be16_s(const uint8_t * p)
{
  return static_cast<int16_t>((static_cast<uint16_t>(p[0]) << 8) | p[1]);
}

inline int16_t read_le16_s(const uint8_t * p)
{
  return static_cast<int16_t>((static_cast<uint16_t>(p[1]) << 8) | p[0]);
}

inline uint16_t read_le16_u(const uint8_t * p)
{
  return static_cast<uint16_t>((static_cast<uint16_t>(p[1]) << 8) | p[0]);
}

inline uint16_t modbus_crc(const uint8_t * data, size_t len)
{
  uint16_t crc = 0xFFFF;
  for (size_t i = 0; i < len; ++i) {
    crc ^= data[i];
    for (int bit = 0; bit < 8; ++bit) {
      if (crc & 0x0001) {
        crc = static_cast<uint16_t>((crc >> 1) ^ 0xA001);
      } else {
        crc >>= 1;
      }
    }
  }
  return crc;
}

inline std::array<uint8_t, 8> build_modbus_read_cmd(uint8_t modbus_id, uint16_t addr, uint16_t length)
{
  std::array<uint8_t, 8> frame{};
  frame[0] = modbus_id;
  frame[1] = 0x03;
  frame[2] = static_cast<uint8_t>((addr >> 8) & 0xFF);
  frame[3] = static_cast<uint8_t>(addr & 0xFF);
  frame[4] = static_cast<uint8_t>((length >> 8) & 0xFF);
  frame[5] = static_cast<uint8_t>(length & 0xFF);
  const uint16_t crc = modbus_crc(frame.data(), 6);
  frame[6] = static_cast<uint8_t>(crc & 0xFF);         // CRC_L
  frame[7] = static_cast<uint8_t>((crc >> 8) & 0xFF);  // CRC_H
  return frame;
}

inline bool ttl_checksum(const uint8_t * frame)
{
  uint32_t sum = 0;
  for (int i = 0; i < 10; ++i) {
    sum += frame[i];
  }
  return (sum & 0xFFu) == frame[10];
}

inline std::array<double, 3> decode_high_angles(const uint8_t * data)
{
  // 每轴为低 16 位寄存器在前，每个寄存器内部为大端序。
  std::array<double, 3> out{};
  for (int axis = 0; axis < 3; ++axis) {
    const size_t base = static_cast<size_t>(axis) * 4;
    const uint16_t low16 = static_cast<uint16_t>((static_cast<uint16_t>(data[base]) << 8) | data[base + 1]);
    const uint16_t high16 = static_cast<uint16_t>((static_cast<uint16_t>(data[base + 2]) << 8) | data[base + 3]);
    const uint32_t combined = (static_cast<uint32_t>(high16) << 16) | low16;
    out[axis] = static_cast<double>(static_cast<int32_t>(combined));
  }
  return out;
}

inline std::array<double, 4> euler_to_quaternion(double roll, double pitch, double yaw)
{
  const double cy = std::cos(yaw * 0.5);
  const double sy = std::sin(yaw * 0.5);
  const double cp = std::cos(pitch * 0.5);
  const double sp = std::sin(pitch * 0.5);
  const double cr = std::cos(roll * 0.5);
  const double sr = std::sin(roll * 0.5);

  const double qx = sr * cp * cy - cr * sp * sy;
  const double qy = cr * sp * cy + sr * cp * sy;
  const double qz = cr * cp * sy - sr * sp * cy;
  const double qw = cr * cp * cy + sr * sp * sy;
  return {qx, qy, qz, qw};
}

class WitImuCore
{
public:
  using ClockFn = std::function<builtin_interfaces::msg::Time()>;
  using MonoFn = std::function<double()>;
  using WarnFn = std::function<void(const std::string &)>;

  WitImuCore(
    ProtocolType protocol,
    uint8_t modbus_id,
    bool rs485_batch_read,
    std::string frame_id,
    ClockFn ros_now,
    MonoFn mono_now,
    WarnFn warn_cb)
  : protocol_(protocol),
    modbus_id_(modbus_id),
    rs485_batch_read_(rs485_batch_read),
    frame_id_(std::move(frame_id)),
    ros_now_(std::move(ros_now)),
    mono_now_(std::move(mono_now)),
    warn_cb_(std::move(warn_cb))
  {}

  void stop_reader() { reader_running_.store(false, std::memory_order_relaxed); }
  bool is_reader_running() const { return reader_running_.load(std::memory_order_relaxed); }

  void read_ttl_can_loop(ISerialPort & port)
  {
    std::array<uint8_t, 256> buf{};
    while (reader_running_.load(std::memory_order_relaxed)) {
      const ssize_t n = port.read_some(buf.data(), buf.size(), -1);
      if (n < 0) {
        if (reader_running_.load(std::memory_order_relaxed)) {
          throw std::runtime_error("Serial error in TTL/CAN reader");
        }
        break;
      }
      if (n == 0) {
        continue;
      }
      rx_buffer_.insert(rx_buffer_.end(), buf.begin(), buf.begin() + n);
      parse_buffer();
    }
  }

  void read_rs485_loop(ISerialPort & port)
  {
    bool batch_read = rs485_batch_read_;
    int batch_failures = 0;

    while (reader_running_.load(std::memory_order_relaxed)) {
      const uint16_t addr = batch_read ? 0x34 : kModbusAddrList[modbus_index_];
      current_request_addr_ = addr;

      uint16_t register_count = 3;
      if (batch_read) {
        register_count = (protocol_ == ProtocolType::RS485_HIGH) ? 15 : 12;
      } else if (protocol_ == ProtocolType::RS485_HIGH && addr == 0x3D) {
        register_count = 6;
      }

      const auto cmd = build_modbus_read_cmd(modbus_id_, addr, register_count);
      if (!port.write_all(cmd.data(), cmd.size())) {
        if (reader_running_.load(std::memory_order_relaxed)) {
          throw std::runtime_error("Serial write error in RS485 reader");
        }
        break;
      }

      bool valid_response = false;
      std::array<uint8_t, 3> header{};
      const ssize_t hdr_n = port.read_exact(header.data(), 3, 50);
      if (hdr_n < 0) {
        if (reader_running_.load(std::memory_order_relaxed)) {
          throw std::runtime_error("Serial read error in RS485 header");
        }
        break;
      }
      if (hdr_n < 3) {
        modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
      } else if (header[0] != modbus_id_ || header[1] != 0x03) {
        port.reset_input_buffer();
        modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
      } else {
        const uint8_t byte_count = header[2];
        if (byte_count != static_cast<uint8_t>(register_count * 2)) {
          port.reset_input_buffer();
          modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
        } else {
          const size_t remaining = static_cast<size_t>(byte_count) + 2;
          std::vector<uint8_t> frame(3 + remaining);
          frame[0] = header[0];
          frame[1] = header[1];
          frame[2] = header[2];

          const ssize_t tail_n = port.read_exact(frame.data() + 3, remaining, 50);
          if (tail_n < 0) {
            if (reader_running_.load(std::memory_order_relaxed)) {
              throw std::runtime_error("Serial read error in RS485 tail");
            }
            break;
          }
          if (static_cast<size_t>(tail_n) < remaining) {
            modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
          } else {
            const uint16_t recv_crc = static_cast<uint16_t>(
              (static_cast<uint16_t>(frame[frame.size() - 2]) << 8) | frame[frame.size() - 1]);
            uint16_t calc_crc = modbus_crc(frame.data(), frame.size() - 2);
            calc_crc = static_cast<uint16_t>(((calc_crc & 0xFFu) << 8) | ((calc_crc >> 8) & 0xFFu));

            if (recv_crc == calc_crc) {
              handle_modbus_frame(frame.data(), frame.size());
              valid_response = true;
            } else {
              modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
            }
          }
        }
      }

      if (batch_read) {
        batch_failures = valid_response ? 0 : (batch_failures + 1);
        if (batch_failures >= 3) {
          batch_read = false;
          modbus_index_ = 0;
          port.reset_input_buffer();
          if (warn_cb_) {
            warn_cb_("RS485 batch read failed; falling back to grouped reads");
          }
        }
      }
    }
  }

  void parse_buffer()
  {
    while (true) {
      if (protocol_ == ProtocolType::TTL_STD || protocol_ == ProtocolType::TTL_HIGH) {
        if (rx_buffer_.size() < 11) {
          return;
        }
        if (rx_buffer_.front() != 0x55) {
          rx_buffer_.pop_front();
          continue;
        }
        std::array<uint8_t, 11> frame{};
        for (size_t i = 0; i < 11; ++i) {
          frame[i] = rx_buffer_.front();
          rx_buffer_.pop_front();
        }
        if (!ttl_checksum(frame.data())) {
          continue;
        }
        handle_ttl_or_can_frame(frame.data(), protocol_ == ProtocolType::TTL_STD);
      } else if (protocol_ == ProtocolType::CAN_STD || protocol_ == ProtocolType::CAN_HIGH) {
        if (rx_buffer_.size() < 8) {
          return;
        }
        if (rx_buffer_.front() != 0x55) {
          rx_buffer_.pop_front();
          continue;
        }
        std::array<uint8_t, 8> frame{};
        for (size_t i = 0; i < 8; ++i) {
          frame[i] = rx_buffer_.front();
          rx_buffer_.pop_front();
        }
        handle_ttl_or_can_frame(frame.data(), protocol_ == ProtocolType::CAN_STD);
      } else {
        return;
      }
    }
  }

  void handle_modbus_frame(const uint8_t * frame, size_t frame_len)
  {
    if (frame_len < 5) {
      modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
      return;
    }

    const size_t byte_count = frame[2];
    if (3 + byte_count > frame_len) {
      modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
      return;
    }
    const uint8_t * data = frame + 3;
    const uint16_t addr = current_request_addr_;

    const size_t expected_batch_bytes = (protocol_ == ProtocolType::RS485_HIGH) ? 30 : 24;
    if (addr == 0x34 && byte_count == expected_batch_bytes) {
      const std::array<double, 3> acc = {
        static_cast<double>(read_be16_s(data + 0)),
        static_cast<double>(read_be16_s(data + 2)),
        static_cast<double>(read_be16_s(data + 4))
      };
      const std::array<double, 3> gyro = {
        static_cast<double>(read_be16_s(data + 6)),
        static_cast<double>(read_be16_s(data + 8)),
        static_cast<double>(read_be16_s(data + 10))
      };
      const std::array<double, 3> mag = {
        static_cast<double>(read_be16_s(data + 12)),
        static_cast<double>(read_be16_s(data + 14)),
        static_cast<double>(read_be16_s(data + 16))
      };
      std::array<double, 3> angle{};
      if (protocol_ == ProtocolType::RS485_HIGH) {
        angle = decode_high_angles(data + 18);
      } else {
        angle = {
          static_cast<double>(read_be16_s(data + 18)),
          static_cast<double>(read_be16_s(data + 20)),
          static_cast<double>(read_be16_s(data + 22))
        };
      }

      std::lock_guard<std::mutex> lock(data_mutex_);
      acc_data_ = acc;
      gyro_data_ = gyro;
      mag_data_ = mag;
      angle_data_ = angle;
      const double received = mono_now_();
      last_acc_update_ = received;
      last_gyro_update_ = received;
      last_angle_update_ = received;
      gyro_stamp_ = ros_now_();
      has_gyro_stamp_ = true;
      return;
    }

    if (protocol_ == ProtocolType::RS485_STD) {
      if (byte_count != 6) {
        modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
        return;
      }
      const std::array<double, 3> values = {
        static_cast<double>(read_be16_s(data + 0)),
        static_cast<double>(read_be16_s(data + 2)),
        static_cast<double>(read_be16_s(data + 4))
      };
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (addr == 0x34) {
        acc_data_ = values;
        last_acc_update_ = mono_now_();
      } else if (addr == 0x37) {
        gyro_data_ = values;
        last_gyro_update_ = mono_now_();
        gyro_stamp_ = ros_now_();
        has_gyro_stamp_ = true;
      } else if (addr == 0x3A) {
        mag_data_ = values;
      } else if (addr == 0x3D) {
        angle_data_ = values;
        last_angle_update_ = mono_now_();
      }
    } else {
      if (addr == 0x3D) {
        if (byte_count != 12) {
          modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
          return;
        }
        std::lock_guard<std::mutex> lock(data_mutex_);
        angle_data_ = decode_high_angles(data);
        last_angle_update_ = mono_now_();
      } else {
        if (byte_count != 6) {
          modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
          return;
        }
        const std::array<double, 3> values = {
          static_cast<double>(read_be16_s(data + 0)),
          static_cast<double>(read_be16_s(data + 2)),
          static_cast<double>(read_be16_s(data + 4))
        };
        std::lock_guard<std::mutex> lock(data_mutex_);
        if (addr == 0x34) {
          acc_data_ = values;
          last_acc_update_ = mono_now_();
        } else if (addr == 0x37) {
          gyro_data_ = values;
          last_gyro_update_ = mono_now_();
          gyro_stamp_ = ros_now_();
          has_gyro_stamp_ = true;
        } else if (addr == 0x3A) {
          mag_data_ = values;
        }
      }
    }

    modbus_index_ = (modbus_index_ + 1) % kModbusAddrList.size();
  }

  bool build_publish_messages(
    sensor_msgs::msg::Imu & imu_msg,
    imu_msg::msg::ImuData & imu_rpy_msg)
  {
    constexpr double kAccScale = 16.0 / 32768.0 * 9.80665;
    constexpr double kGyroScale = 2000.0 / 32768.0;
    constexpr double kDegToRad = M_PI / 180.0;
    constexpr double kRadToDeg = 180.0 / M_PI;

    std::array<double, 3> acc_raw{};
    std::array<double, 3> gyro_raw{};
    std::array<double, 3> angle_raw{};
    std::array<double, 3> mag_raw{};
    builtin_interfaces::msg::Time sample_stamp{};
    bool orientation_valid = false;

    {
      std::lock_guard<std::mutex> lock(data_mutex_);
      const double now = mono_now_();
      if ((now - last_acc_update_ > 0.2) || (now - last_gyro_update_ > 0.2) ||
          (last_gyro_update_ == last_published_gyro_) || !has_gyro_stamp_)
      {
        return false;
      }
      last_published_gyro_ = last_gyro_update_;
      sample_stamp = gyro_stamp_;
      orientation_valid = (now - last_angle_update_ <= 0.2);
      acc_raw = acc_data_;
      gyro_raw = gyro_data_;
      angle_raw = angle_data_;
      mag_raw = mag_data_;
    }

    const double ax = acc_raw[0] * kAccScale;
    const double ay = acc_raw[1] * kAccScale;
    const double az = acc_raw[2] * kAccScale;

    const double gx = gyro_raw[0] * kGyroScale * kDegToRad;
    const double gy = gyro_raw[1] * kGyroScale * kDegToRad;
    const double gz = gyro_raw[2] * kGyroScale * kDegToRad;

    double roll = 0.0;
    double pitch = 0.0;
    double yaw = 0.0;
    if (is_high_precision(protocol_)) {
      roll = (angle_raw[0] / 1000.0) * kDegToRad;
      pitch = (angle_raw[1] / 1000.0) * kDegToRad;
      yaw = (angle_raw[2] / 1000.0) * kDegToRad;
    } else {
      constexpr double kAngleScale = 180.0 / 32768.0;
      roll = (angle_raw[0] * kAngleScale) * kDegToRad;
      pitch = (angle_raw[1] * kAngleScale) * kDegToRad;
      yaw = (angle_raw[2] * kAngleScale) * kDegToRad;
    }

    acc_ = {ax, ay, az};
    gyro_ = {gx, gy, gz};
    angle_ = {roll, pitch, yaw};
    mag_ = mag_raw;

    const auto quat = euler_to_quaternion(roll, pitch, yaw);

    imu_msg = sensor_msgs::msg::Imu();
    imu_msg.header.stamp = sample_stamp;
    imu_msg.header.frame_id = frame_id_;
    imu_msg.linear_acceleration.x = ax;
    imu_msg.linear_acceleration.y = ay;
    imu_msg.linear_acceleration.z = az;
    imu_msg.angular_velocity.x = gx;
    imu_msg.angular_velocity.y = gy;
    imu_msg.angular_velocity.z = gz;
    imu_msg.orientation.x = quat[0];
    imu_msg.orientation.y = quat[1];
    imu_msg.orientation.z = quat[2];
    imu_msg.orientation.w = quat[3];

    if (!orientation_valid) {
      imu_msg.orientation_covariance[0] = -1.0;
    } else {
      imu_msg.orientation_covariance[0] = 0.0004;
      imu_msg.orientation_covariance[4] = 0.0004;
      imu_msg.orientation_covariance[8] = 0.01;
    }

    imu_msg.angular_velocity_covariance[0] = 0.02;
    imu_msg.angular_velocity_covariance[4] = 0.02;
    imu_msg.angular_velocity_covariance[8] = 0.02;

    imu_rpy_msg = imu_msg::msg::ImuData();
    imu_rpy_msg.header = imu_msg.header;
    imu_rpy_msg.imu = imu_msg;
    imu_rpy_msg.roll = roll * kRadToDeg;
    imu_rpy_msg.pitch = pitch * kRadToDeg;
    imu_rpy_msg.yaw = yaw * kRadToDeg;
    return true;
  }

  void set_current_request_addr(uint16_t addr) { current_request_addr_ = addr; }
  size_t modbus_index() const { return modbus_index_; }
  std::array<double, 3> acc_data() const { std::lock_guard<std::mutex> l(data_mutex_); return acc_data_; }
  std::array<double, 3> gyro_data() const { std::lock_guard<std::mutex> l(data_mutex_); return gyro_data_; }
  std::array<double, 3> mag_data() const { std::lock_guard<std::mutex> l(data_mutex_); return mag_data_; }
  std::array<double, 3> angle_data() const { std::lock_guard<std::mutex> l(data_mutex_); return angle_data_; }
  double last_acc_update() const { std::lock_guard<std::mutex> l(data_mutex_); return last_acc_update_; }
  double last_gyro_update() const { std::lock_guard<std::mutex> l(data_mutex_); return last_gyro_update_; }
  double last_angle_update() const { std::lock_guard<std::mutex> l(data_mutex_); return last_angle_update_; }
  bool has_gyro_stamp() const { std::lock_guard<std::mutex> l(data_mutex_); return has_gyro_stamp_; }
  builtin_interfaces::msg::Time gyro_stamp() const { std::lock_guard<std::mutex> l(data_mutex_); return gyro_stamp_; }

  std::array<double, 3> latest_acc() const { return acc_; }
  std::array<double, 3> latest_gyro() const { return gyro_; }
  std::array<double, 3> latest_angle() const { return angle_; }
  std::array<double, 3> latest_mag() const { return mag_; }

private:
  void handle_ttl_or_can_frame(const uint8_t * frame, bool is_std)
  {
    const uint8_t data_type = frame[1];
    if (is_std) {
      const std::array<double, 3> values = {
        static_cast<double>(read_le16_s(frame + 2)),
        static_cast<double>(read_le16_s(frame + 4)),
        static_cast<double>(read_le16_s(frame + 6))
      };
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (data_type == 0x51) {
        acc_data_ = values;
        last_acc_update_ = mono_now_();
      } else if (data_type == 0x52) {
        gyro_data_ = values;
        last_gyro_update_ = mono_now_();
        gyro_stamp_ = ros_now_();
        has_gyro_stamp_ = true;
      } else if (data_type == 0x53) {
        angle_data_ = values;
        last_angle_update_ = mono_now_();
      } else if (data_type == 0x54) {
        mag_data_ = values;
      }
      return;
    }

    if (data_type == 0x51 || data_type == 0x52 || data_type == 0x54) {
      const std::array<double, 3> values = {
        static_cast<double>(read_le16_s(frame + 2)),
        static_cast<double>(read_le16_s(frame + 4)),
        static_cast<double>(read_le16_s(frame + 6))
      };
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (data_type == 0x51) {
        acc_data_ = values;
        last_acc_update_ = mono_now_();
      } else if (data_type == 0x52) {
        gyro_data_ = values;
        last_gyro_update_ = mono_now_();
        gyro_stamp_ = ros_now_();
        has_gyro_stamp_ = true;
      } else if (data_type == 0x54) {
        mag_data_ = values;
      }
    } else if (data_type == 0x53) {
      const uint16_t low16 = read_le16_u(frame + 4);
      const uint16_t high16 = read_le16_u(frame + 6);
      const uint32_t combined = (static_cast<uint32_t>(high16) << 16) | low16;
      const double angle32 = static_cast<double>(static_cast<int32_t>(combined));
      const uint8_t axis = frame[2];
      std::lock_guard<std::mutex> lock(data_mutex_);
      if (axis == 0x01) {
        angle_data_[0] = angle32;
        last_angle_update_ = mono_now_();
      } else if (axis == 0x02) {
        angle_data_[1] = angle32;
        last_angle_update_ = mono_now_();
      } else if (axis == 0x03) {
        angle_data_[2] = angle32;
        last_angle_update_ = mono_now_();
      }
    }
  }

  static constexpr std::array<uint16_t, 4> kModbusAddrList = {0x34, 0x37, 0x3A, 0x3D};

  ProtocolType protocol_;
  uint8_t modbus_id_;
  bool rs485_batch_read_;
  std::string frame_id_;
  ClockFn ros_now_;
  MonoFn mono_now_;
  WarnFn warn_cb_;

  size_t modbus_index_{0};
  uint16_t current_request_addr_{0x34};
  std::deque<uint8_t> rx_buffer_;
  std::atomic<bool> reader_running_{true};

  mutable std::mutex data_mutex_;
  std::array<double, 3> acc_data_{0.0, 0.0, 0.0};
  std::array<double, 3> gyro_data_{0.0, 0.0, 0.0};
  std::array<double, 3> angle_data_{0.0, 0.0, 0.0};
  std::array<double, 3> mag_data_{0.0, 0.0, 0.0};
  double last_acc_update_{0.0};
  double last_gyro_update_{0.0};
  double last_angle_update_{0.0};
  double last_published_gyro_{0.0};
  builtin_interfaces::msg::Time gyro_stamp_{};
  bool has_gyro_stamp_{false};

  std::array<double, 3> acc_{0.0, 0.0, 0.0};
  std::array<double, 3> gyro_{0.0, 0.0, 0.0};
  std::array<double, 3> angle_{0.0, 0.0, 0.0};
  std::array<double, 3> mag_{0.0, 0.0, 0.0};
};

}  // namespace wit_ros2_imu

#endif  // WIT_ROS2_IMU__WIT_IMU_CORE_HPP_
