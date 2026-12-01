#include "wit_ros2_imu/serial_port.hpp"

#include <asm/termbits.h>
#include <cerrno>
#include <chrono>
#include <cstring>
#include <fcntl.h>
#include <poll.h>
#include <stdexcept>
#include <sys/eventfd.h>
#include <sys/ioctl.h>
#include <unistd.h>

namespace wit_ros2_imu
{

PosixSerialPort::PosixSerialPort()
{
  wakeup_fd_ = ::eventfd(0, EFD_NONBLOCK | EFD_CLOEXEC);
  if (wakeup_fd_ < 0) {
    throw std::runtime_error(std::string("Failed to create eventfd: ") + std::strerror(errno));
  }
}

PosixSerialPort::~PosixSerialPort()
{
  close();
  if (wakeup_fd_ >= 0) {
    ::close(wakeup_fd_);
    wakeup_fd_ = -1;
  }
}

void PosixSerialPort::open(const std::string & port, int baudrate)
{
  close();
  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    throw std::runtime_error(
      "Failed to open serial port " + port + ": " + std::strerror(errno));
  }

  struct termios2 tio {};
  if (::ioctl(fd_, TCGETS2, &tio) != 0) {
    const int err = errno;
    close();
    throw std::runtime_error(
      "TCGETS2 failed on " + port + ": " + std::strerror(err));
  }

  // Raw 8N1 mode with arbitrary baudrate via BOTHER
  tio.c_cflag &= ~CBAUD;
  tio.c_cflag |= BOTHER;
  tio.c_cflag = (tio.c_cflag & ~CSIZE) | CS8 | CLOCAL | CREAD;
  tio.c_cflag &= ~(PARENB | PARODD | CSTOPB | CRTSCTS);

  tio.c_iflag &= ~(IGNBRK | BRKINT | PARMRK | ISTRIP | INLCR | IGNCR | ICRNL |
    IXON | IXOFF | IXANY);
  tio.c_lflag = 0;
  tio.c_oflag = 0;
  tio.c_cc[VMIN] = 0;
  tio.c_cc[VTIME] = 0;

  tio.c_ispeed = static_cast<speed_t>(baudrate);
  tio.c_ospeed = static_cast<speed_t>(baudrate);

  if (::ioctl(fd_, TCSETS2, &tio) != 0) {
    const int err = errno;
    close();
    throw std::runtime_error(
      "TCSETS2 failed on " + port + " @ " + std::to_string(baudrate) + ": " +
      std::strerror(err));
  }

  reset_input_buffer();
}

bool PosixSerialPort::is_open() const
{
  return fd_ >= 0;
}

bool PosixSerialPort::write_all(const uint8_t * data, size_t len)
{
  if (fd_ < 0) {
    return false;
  }
  size_t written = 0;
  while (written < len) {
    const ssize_t n = ::write(fd_, data + written, len - written);
    if (n > 0) {
      written += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && errno == EINTR) {
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK)) {
      struct pollfd pfd {};
      pfd.fd = fd_;
      pfd.events = POLLOUT;
      const int pr = ::poll(&pfd, 1, 50);
      if (pr <= 0) {
        return false;
      }
      continue;
    }
    return false;
  }
  return true;
}

ssize_t PosixSerialPort::read_some(uint8_t * buf, size_t max_bytes, int timeout_ms)
{
  if (fd_ < 0 || max_bytes == 0) {
    return -1;
  }
  struct pollfd pfds[2] {};
  pfds[0].fd = fd_;
  pfds[0].events = POLLIN;
  pfds[1].fd = wakeup_fd_;
  pfds[1].events = POLLIN;

  while (true) {
    const int pr = ::poll(pfds, 2, timeout_ms);
    if (pr < 0) {
      if (errno == EINTR) {
        continue;
      }
      return -1;
    }
    if (pr == 0) {
      return 0;  // timeout
    }
    if (pfds[1].revents & POLLIN) {
      return 0;  // stop requested
    }
    if (pfds[0].revents & (POLLERR | POLLHUP | POLLNVAL)) {
      return -1;
    }
    if (pfds[0].revents & POLLIN) {
      const ssize_t n = ::read(fd_, buf, max_bytes);
      if (n < 0) {
        if (errno == EINTR || errno == EAGAIN || errno == EWOULDBLOCK) {
          continue;
        }
        return -1;
      }
      return n;
    }
  }
}

ssize_t PosixSerialPort::read_exact(uint8_t * buf, size_t count, int timeout_ms)
{
  if (fd_ < 0) {
    return -1;
  }
  if (count == 0) {
    return 0;
  }

  size_t total = 0;
  const auto start = std::chrono::steady_clock::now();

  while (total < count) {
    int remaining_ms = timeout_ms;
    if (timeout_ms >= 0) {
      const auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(
        std::chrono::steady_clock::now() - start).count();
      remaining_ms = timeout_ms - static_cast<int>(elapsed);
      if (remaining_ms <= 0) {
        break;
      }
    }
    const ssize_t n = read_some(buf + total, count - total, remaining_ms);
    if (n < 0) {
      return -1;
    }
    if (n == 0) {
      break;  // timeout or stop
    }
    total += static_cast<size_t>(n);
  }
  return static_cast<ssize_t>(total);
}

void PosixSerialPort::reset_input_buffer()
{
  if (fd_ >= 0) {
    ::ioctl(fd_, TCFLSH, TCIFLUSH);
  }
}

void PosixSerialPort::request_stop()
{
  if (wakeup_fd_ >= 0) {
    const uint64_t one = 1;
    const ssize_t ignored = ::write(wakeup_fd_, &one, sizeof(one));
    (void)ignored;
  }
}

void PosixSerialPort::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
}

}  // namespace wit_ros2_imu
