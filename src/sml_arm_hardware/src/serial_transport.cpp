#include "sml_arm_hardware/serial_transport.hpp"
#include "sml_arm_hardware/sml_arm_protocol.h"

#include <cerrno>
#include <cstring>
#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>

namespace sml_arm_hardware
{

namespace
{

speed_t baud_to_speed_t(int baud_rate)
{
  switch (baud_rate) {
    case 9600:
      return B9600;
    case 57600:
      return B57600;
    case 115200:
      return B115200;
    case 230400:
      return B230400;
    case 460800:
      return B460800;
    case 921600:
      return B921600;
    case 1000000:
      return B1000000;
    case 2000000:
      return B2000000;
    default:
      return B0;
  }
}

}  // namespace

SerialTransport::~SerialTransport()
{
  close();
}

void SerialTransport::reset_parser()
{
  rx_state_ = RxState::WAIT_MAGIC_0;
  rx_idx_ = 0;
  rx_expected_ = 0;
  chunk_pos_ = 0;
  chunk_len_ = 0;
}

bool SerialTransport::is_open() const
{
  return fd_ >= 0;
}

bool SerialTransport::open(const std::string & port, int baud_rate, std::string & err_out)
{
  close();

  const speed_t spd = baud_to_speed_t(baud_rate);
  if (spd == B0) {
    err_out = "Unsupported baud rate: " + std::to_string(baud_rate);
    return false;
  }

  fd_ = ::open(port.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd_ < 0) {
    err_out = "Failed to open serial port '" + port + "': " + std::strerror(errno);
    return false;
  }

  struct termios tty {};
  if (::tcgetattr(fd_, &tty) != 0) {
    err_out = "tcgetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  ::cfmakeraw(&tty);
  tty.c_cflag |= (CLOCAL | CREAD | CS8);
  tty.c_cflag &= ~PARENB;
  tty.c_cflag &= ~CSTOPB;
  tty.c_cflag &= ~CRTSCTS;
  // Avoid toggling DTR/RTS on open/close so ESP32-S3 is not reset mid-session.
  tty.c_cflag &= ~HUPCL;
  tty.c_cc[VMIN] = 0;
  tty.c_cc[VTIME] = 0;

  ::cfsetispeed(&tty, spd);
  ::cfsetospeed(&tty, spd);

  if (::tcsetattr(fd_, TCSANOW, &tty) != 0) {
    err_out = "tcsetattr failed: " + std::string(std::strerror(errno));
    close();
    return false;
  }

  // Request low-latency USB-UART FTDI/CP210x flush when supported (harmlessly skipped on PTYs).
  struct serial_struct ser_info {};
  if (::ioctl(fd_, TIOCGSERIAL, &ser_info) == 0) {
    ser_info.flags |= ASYNC_LOW_LATENCY;
    ::ioctl(fd_, TIOCSSERIAL, &ser_info);
  }

  ::tcflush(fd_, TCIOFLUSH);
  reset_parser();
  return true;
}

void SerialTransport::close()
{
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
  reset_parser();
}

void SerialTransport::flush_input()
{
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
  reset_parser();
}

bool SerialTransport::write_all(const uint8_t * data, size_t len, std::string & err_out)
{
  if (fd_ < 0) {
    err_out = "Serial port not open";
    return false;
  }

  size_t written = 0;
  while (written < len) {
    const ssize_t n = ::write(fd_, data + written, len - written);
    if (n > 0) {
      written += static_cast<size_t>(n);
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) {
      struct pollfd pfd {fd_, POLLOUT, 0};
      const int pr = ::poll(&pfd, 1, 20);
      if (pr <= 0) {
        err_out = "Serial write timeout";
        return false;
      }
      continue;
    }
    err_out = "Serial write failed: " + std::string(std::strerror(errno));
    return false;
  }
  return true;
}

int SerialTransport::read_frame(
  uint8_t * out_buf, size_t max_len, uint8_t & msg_type_out, size_t & frame_len_out,
  int timeout_ms, uint64_t & crc_error_count, std::string & err_out)
{
  if (fd_ < 0) {
    err_out = "Serial port not open";
    return -1;
  }

  if (chunk_pos_ >= chunk_len_) {
    struct pollfd pfd {fd_, POLLIN, 0};
    const int pr = ::poll(&pfd, 1, timeout_ms);
    if (pr < 0) {
      if (errno == EINTR) {
        return 0;
      }
      err_out = "Serial poll failed: " + std::string(std::strerror(errno));
      return -1;
    }
    if (pr == 0) {
      return 0;
    }

    const ssize_t n = ::read(fd_, chunk_buf_, sizeof(chunk_buf_));
    if (n < 0) {
      if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
        return 0;
      }
      err_out = "Serial read failed: " + std::string(std::strerror(errno));
      return -1;
    }
    if (n == 0) {
      return 0;
    }
    chunk_pos_ = 0;
    chunk_len_ = static_cast<size_t>(n);
  }

  while (chunk_pos_ < chunk_len_) {
    const uint8_t b = chunk_buf_[chunk_pos_++];
    switch (rx_state_) {
      case RxState::WAIT_MAGIC_0:
        if (b == SML_PROTOCOL_MAGIC_0) {
          rx_buf_[0] = b;
          rx_state_ = RxState::WAIT_MAGIC_1;
        }
        break;
      case RxState::WAIT_MAGIC_1:
        if (b == SML_PROTOCOL_MAGIC_1) {
          rx_buf_[1] = b;
          rx_state_ = RxState::WAIT_VERSION;
        } else if (b != SML_PROTOCOL_MAGIC_0) {
          rx_state_ = RxState::WAIT_MAGIC_0;
        }
        break;
      case RxState::WAIT_VERSION:
        if (b == SML_PROTOCOL_VERSION) {
          rx_buf_[2] = b;
          rx_state_ = RxState::WAIT_TYPE;
        } else {
          rx_state_ = RxState::WAIT_MAGIC_0;
        }
        break;
      case RxState::WAIT_TYPE: {
        const size_t expected = sml_protocol_frame_size(b);
        if (expected >= 6U && expected <= sizeof(rx_buf_) && expected <= max_len) {
          rx_buf_[3] = b;
          rx_idx_ = 4U;
          rx_expected_ = expected;
          rx_state_ = RxState::READ_PAYLOAD;
        } else {
          rx_state_ = RxState::WAIT_MAGIC_0;
        }
        break;
      }
      case RxState::READ_PAYLOAD:
        rx_buf_[rx_idx_++] = b;
        if (rx_idx_ >= rx_expected_) {
          const bool crc_ok = sml_protocol_verify_crc(rx_buf_, rx_expected_) != 0;
          const size_t flen = rx_expected_;
          const uint8_t mtype = rx_buf_[3];
          rx_state_ = RxState::WAIT_MAGIC_0;
          rx_idx_ = 0;
          rx_expected_ = 0;
          if (crc_ok) {
            std::memcpy(out_buf, rx_buf_, flen);
            msg_type_out = mtype;
            frame_len_out = flen;
            return 1;
          }
          ++crc_error_count;
        }
        break;
    }
  }
  return 0;
}

}  // namespace sml_arm_hardware
