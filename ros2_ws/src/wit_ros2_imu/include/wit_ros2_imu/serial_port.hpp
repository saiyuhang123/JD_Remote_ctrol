#ifndef WIT_ROS2_IMU__SERIAL_PORT_HPP_
#define WIT_ROS2_IMU__SERIAL_PORT_HPP_

#include <cstddef>
#include <cstdint>
#include <string>
#include <sys/types.h>

namespace wit_ros2_imu
{

class ISerialPort
{
public:
  virtual ~ISerialPort() = default;
  virtual bool is_open() const = 0;
  virtual bool write_all(const uint8_t * data, size_t len) = 0;
  // Reads up to max_bytes; returns >0 bytes read, 0 on timeout/stop, <0 on fatal error.
  virtual ssize_t read_some(uint8_t * buf, size_t max_bytes, int timeout_ms) = 0;
  // Reads exactly count bytes within total timeout_ms (or blocking if timeout_ms < 0).
  // Returns number of bytes actually read (< count on timeout/stop), or <0 on fatal error.
  virtual ssize_t read_exact(uint8_t * buf, size_t count, int timeout_ms) = 0;
  virtual void reset_input_buffer() = 0;
  virtual void request_stop() = 0;
  virtual void close() = 0;
};

class PosixSerialPort : public ISerialPort
{
public:
  PosixSerialPort();
  ~PosixSerialPort() override;

  PosixSerialPort(const PosixSerialPort &) = delete;
  PosixSerialPort & operator=(const PosixSerialPort &) = delete;

  void open(const std::string & port, int baudrate);
  bool is_open() const override;
  bool write_all(const uint8_t * data, size_t len) override;
  ssize_t read_some(uint8_t * buf, size_t max_bytes, int timeout_ms) override;
  ssize_t read_exact(uint8_t * buf, size_t count, int timeout_ms) override;
  void reset_input_buffer() override;
  void request_stop() override;
  void close() override;

private:
  int fd_{-1};
  int wakeup_fd_{-1};
};

}  // namespace wit_ros2_imu

#endif  // WIT_ROS2_IMU__SERIAL_PORT_HPP_
