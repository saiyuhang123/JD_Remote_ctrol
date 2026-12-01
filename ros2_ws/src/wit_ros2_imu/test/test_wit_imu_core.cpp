#include <gtest/gtest.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <deque>
#include <vector>

#include "wit_ros2_imu/wit_imu_core.hpp"

using namespace wit_ros2_imu;

namespace
{

std::vector<uint8_t> make_modbus_response(const std::vector<uint8_t> & payload, uint8_t id = 0x50)
{
  std::vector<uint8_t> frame;
  frame.push_back(id);
  frame.push_back(0x03);
  frame.push_back(static_cast<uint8_t>(payload.size()));
  frame.insert(frame.end(), payload.begin(), payload.end());
  const uint16_t crc = modbus_crc(frame.data(), frame.size());
  frame.push_back(static_cast<uint8_t>(crc & 0xFF));
  frame.push_back(static_cast<uint8_t>((crc >> 8) & 0xFF));
  return frame;
}

void append_be16(std::vector<uint8_t> & out, int16_t val)
{
  const uint16_t u = static_cast<uint16_t>(val);
  out.push_back(static_cast<uint8_t>((u >> 8) & 0xFF));
  out.push_back(static_cast<uint8_t>(u & 0xFF));
}

void append_high_angles(std::vector<uint8_t> & out, const std::array<int32_t, 3> & angles)
{
  for (int32_t v : angles) {
    const uint32_t u = static_cast<uint32_t>(v);
    const uint16_t low16 = static_cast<uint16_t>(u & 0xFFFFu);
    const uint16_t high16 = static_cast<uint16_t>((u >> 16) & 0xFFFFu);
    out.push_back(static_cast<uint8_t>((low16 >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(low16 & 0xFF));
    out.push_back(static_cast<uint8_t>((high16 >> 8) & 0xFF));
    out.push_back(static_cast<uint8_t>(high16 & 0xFF));
  }
}

class ScriptedSerial : public ISerialPort
{
public:
  ScriptedSerial(WitImuCore & core, std::vector<std::vector<uint8_t>> responses)
  : core_(core), responses_(responses.begin(), responses.end()), stop_after_(responses.size()) {}

  bool is_open() const override { return true; }

  bool write_all(const uint8_t * data, size_t len) override
  {
    commands.emplace_back(data, data + len);
    if (!responses_.empty()) {
      pending_ = responses_.front();
      responses_.pop_front();
    } else {
      pending_.clear();
    }
    return true;
  }

  ssize_t read_some(uint8_t * buf, size_t max_bytes, int) override
  {
    return read_exact(buf, std::min(max_bytes, pending_.size()), 0);
  }

  ssize_t read_exact(uint8_t * buf, size_t count, int) override
  {
    const size_t n = std::min(count, pending_.size());
    if (n > 0) {
      std::memcpy(buf, pending_.data(), n);
      pending_.erase(pending_.begin(), pending_.begin() + static_cast<ptrdiff_t>(n));
    }
    if (pending_.empty() && commands.size() >= stop_after_) {
      core_.stop_reader();
    }
    return static_cast<ssize_t>(n);
  }

  void reset_input_buffer() override { pending_.clear(); }
  void request_stop() override {}
  void close() override {}

  std::vector<std::vector<uint8_t>> commands;

private:
  WitImuCore & core_;
  std::deque<std::vector<uint8_t>> responses_;
  std::vector<uint8_t> pending_;
  size_t stop_after_;
};

WitImuCore make_core(
  ProtocolType protocol,
  bool batch,
  double & mono_time,
  std::vector<std::string> & warnings)
{
  return WitImuCore(
    protocol, 0x50, batch, "imu_link",
    []() {
      builtin_interfaces::msg::Time t;
      t.sec = 42;
      t.nanosec = 123;
      return t;
    },
    [&]() { return mono_time; },
    [&](const std::string & w) { warnings.push_back(w); });
}

}  // namespace

TEST(WitImuCoreTest, HighBatchDecodesSignedLowWordFirstAngles)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);

  std::vector<uint8_t> payload;
  const std::array<int16_t, 9> meas = {2048, -1024, 0, 100, -200, 32767, 1, 2, -3};
  for (int16_t v : meas) { append_be16(payload, v); }
  const std::array<int32_t, 3> angles = {123456, -234567, -2147483648};
  append_high_angles(payload, angles);

  const auto frame = make_modbus_response(payload);
  core.handle_modbus_frame(frame.data(), frame.size());

  EXPECT_EQ(core.acc_data(), (std::array<double, 3>{2048, -1024, 0}));
  EXPECT_EQ(core.gyro_data(), (std::array<double, 3>{100, -200, 32767}));
  EXPECT_EQ(core.mag_data(), (std::array<double, 3>{1, 2, -3}));
  EXPECT_EQ(core.angle_data(), (std::array<double, 3>{123456.0, -234567.0, -2147483648.0}));
  EXPECT_DOUBLE_EQ(core.last_acc_update(), 10.0);
  EXPECT_DOUBLE_EQ(core.last_gyro_update(), 10.0);
  EXPECT_DOUBLE_EQ(core.last_angle_update(), 10.0);
  EXPECT_TRUE(core.has_gyro_stamp());
  EXPECT_EQ(core.gyro_stamp().sec, 42);
}

TEST(WitImuCoreTest, StandardBatchKeeps16BitAngles)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_STD, true, now, warnings);

  std::vector<uint8_t> payload;
  const std::array<int16_t, 12> vals = {0, 0, 2048, -12, 34, 56, 7, 8, 9, -16384, 8192, 32767};
  for (int16_t v : vals) { append_be16(payload, v); }

  const auto frame = make_modbus_response(payload);
  core.handle_modbus_frame(frame.data(), frame.size());
  EXPECT_EQ(core.angle_data(), (std::array<double, 3>{-16384, 8192, 32767}));
  EXPECT_EQ(core.gyro_data(), (std::array<double, 3>{-12, 34, 56}));
}

TEST(WitImuCoreTest, HighAngleGroupWorks)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);
  core.set_current_request_addr(0x3D);

  std::vector<uint8_t> payload;
  append_high_angles(payload, {-1000, 90000, 2147483647});
  const auto frame = make_modbus_response(payload);
  core.handle_modbus_frame(frame.data(), frame.size());

  EXPECT_EQ(core.angle_data(), (std::array<double, 3>{-1000.0, 90000.0, 2147483647.0}));
  EXPECT_EQ(core.modbus_index(), 1u);
}

TEST(WitImuCoreTest, BatchUsesOneRequestAndChecksCrc)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);

  ScriptedSerial serial(core, {make_modbus_response(std::vector<uint8_t>(30, 0))});
  core.read_rs485_loop(serial);

  ASSERT_EQ(serial.commands.size(), 1u);
  const auto & cmd = serial.commands[0];
  ASSERT_EQ(cmd.size(), 8u);
  EXPECT_EQ(cmd[0], 0x50);
  EXPECT_EQ(cmd[1], 0x03);
  EXPECT_EQ(cmd[2], 0x00);
  EXPECT_EQ(cmd[3], 0x34);
  EXPECT_EQ(cmd[4], 0x00);
  EXPECT_EQ(cmd[5], 0x0F);
  const uint16_t cmd_crc = static_cast<uint16_t>(cmd[6] | (static_cast<uint16_t>(cmd[7]) << 8));
  EXPECT_EQ(cmd_crc, modbus_crc(cmd.data(), 6));
  EXPECT_TRUE(core.has_gyro_stamp());
}

TEST(WitImuCoreTest, TimeoutFallsBackToLegacyAfterThreeFailures)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);

  std::vector<uint8_t> acc_payload;
  append_be16(acc_payload, 0);
  append_be16(acc_payload, 0);
  append_be16(acc_payload, 2048);

  ScriptedSerial serial(core, {{}, {}, {}, make_modbus_response(acc_payload)});
  core.read_rs485_loop(serial);

  ASSERT_EQ(serial.commands.size(), 4u);
  std::vector<uint16_t> lengths;
  for (const auto & cmd : serial.commands) {
    lengths.push_back(static_cast<uint16_t>((cmd[4] << 8) | cmd[5]));
  }
  EXPECT_EQ(lengths, (std::vector<uint16_t>{15, 15, 15, 3}));
  EXPECT_EQ(warnings.size(), 1u);
  EXPECT_EQ(core.acc_data(), (std::array<double, 3>{0, 0, 2048}));
  EXPECT_FALSE(core.has_gyro_stamp());
}

TEST(WitImuCoreTest, BadCrcAndShortResponseDoNotUpdate)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  {
    auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);
    auto frame = make_modbus_response(std::vector<uint8_t>(30, 0));
    frame.back() ^= 1;
    ScriptedSerial serial(core, {frame});
    core.read_rs485_loop(serial);
    EXPECT_DOUBLE_EQ(core.last_gyro_update(), 0.0);
    EXPECT_FALSE(core.has_gyro_stamp());
  }
  {
    auto core = make_core(ProtocolType::RS485_HIGH, true, now, warnings);
    auto frame = make_modbus_response(std::vector<uint8_t>(30, 0));
    frame.resize(frame.size() - 4);
    ScriptedSerial serial(core, {frame});
    core.read_rs485_loop(serial);
    EXPECT_DOUBLE_EQ(core.last_gyro_update(), 0.0);
  }
}

TEST(WitImuCoreTest, BatchCanBeDisabledAndPublishDedupWorks)
{
  double now = 10.0;
  std::vector<std::string> warnings;
  auto core = make_core(ProtocolType::RS485_HIGH, false, now, warnings);

  ScriptedSerial serial(core, {make_modbus_response(std::vector<uint8_t>(6, 0))});
  core.read_rs485_loop(serial);
  ASSERT_EQ(serial.commands.size(), 1u);
  EXPECT_EQ(serial.commands[0][5], 0x03);
  EXPECT_EQ(core.modbus_index(), 1u);

  auto core2 = make_core(ProtocolType::RS485_HIGH, true, now, warnings);
  std::vector<uint8_t> payload(30, 0);
  auto frame = make_modbus_response(payload);
  core2.handle_modbus_frame(frame.data(), frame.size());

  sensor_msgs::msg::Imu imu_msg;
  imu_msg::msg::ImuData rpy_msg;
  EXPECT_TRUE(core2.build_publish_messages(imu_msg, rpy_msg));
  EXPECT_DOUBLE_EQ(imu_msg.orientation_covariance[0], 0.0004);
  EXPECT_DOUBLE_EQ(imu_msg.orientation_covariance[8], 0.01);
  EXPECT_DOUBLE_EQ(imu_msg.angular_velocity_covariance[0], 0.02);
  EXPECT_FALSE(core2.build_publish_messages(imu_msg, rpy_msg));
}
