#include "sml_arm_hardware/serial_transport.hpp"
#include "sml_arm_hardware/sml_arm_protocol.h"

#include <cstring>

#ifdef _WIN32
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>
#else
#include <cerrno>
#include <fcntl.h>
#include <linux/serial.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <unistd.h>
#endif

namespace sml_arm_hardware
{

namespace
{

#ifdef _WIN32
std::string format_win32_error(DWORD err)
{
  char buf[256] = {};
  const DWORD n = ::FormatMessageA(
    FORMAT_MESSAGE_FROM_SYSTEM | FORMAT_MESSAGE_IGNORE_INSERTS,
    nullptr, err, MAKELANGID(LANG_NEUTRAL, SUBLANG_DEFAULT),
    buf, static_cast<DWORD>(sizeof(buf) - 1), nullptr);
  if (n == 0) {
    return "Win32 error " + std::to_string(err);
  }
  while (n > 0 && (buf[strlen(buf) - 1] == '\n' || buf[strlen(buf) - 1] == '\r')) {
    buf[strlen(buf) - 1] = '\0';
  }
  return std::string(buf);
}

std::string normalize_win32_port(const std::string & port)
{
  if (port.rfind("\\\\.\\", 0) == 0) {
    return port;
  }
  if (port.rfind("COM", 0) == 0 || port.rfind("com", 0) == 0) {
    return "\\\\.\\" + port;
  }
  return port;
}
#else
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
#endif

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
#ifdef _WIN32
  return handle_ != nullptr && handle_ != INVALID_HANDLE_VALUE;
#else
  return fd_ >= 0;
#endif
}

bool SerialTransport::open(const std::string & port, int baud_rate, std::string & err_out)
{
  close();

#ifdef _WIN32
  if (baud_rate <= 0) {
    err_out = "Unsupported baud rate: " + std::to_string(baud_rate);
    return false;
  }
  const std::string win_port = normalize_win32_port(port);
  HANDLE h = ::CreateFileA(
    win_port.c_str(), GENERIC_READ | GENERIC_WRITE, 0, nullptr,
    OPEN_EXISTING, FILE_ATTRIBUTE_NORMAL | FILE_FLAG_OVERLAPPED, nullptr);
  if (h == INVALID_HANDLE_VALUE) {
    err_out = "Failed to open serial port '" + port + "': " + format_win32_error(::GetLastError());
    return false;
  }
  handle_ = h;
  rx_event_ = ::CreateEventA(nullptr, TRUE, FALSE, nullptr);
  tx_event_ = ::CreateEventA(nullptr, TRUE, FALSE, nullptr);
  if (rx_event_ == nullptr || tx_event_ == nullptr) {
    err_out = "CreateEventA failed: " + format_win32_error(::GetLastError());
    close();
    return false;
  }

  ::SetupComm(h, 4096, 4096);

  DCB dcb {};
  dcb.DCBlength = sizeof(dcb);
  if (!::GetCommState(h, &dcb)) {
    err_out = "GetCommState failed: " + format_win32_error(::GetLastError());
    close();
    return false;
  }
  dcb.BaudRate = static_cast<DWORD>(baud_rate);
  dcb.ByteSize = 8;
  dcb.Parity = NOPARITY;
  dcb.StopBits = ONESTOPBIT;
  dcb.fBinary = TRUE;
  dcb.fParity = FALSE;
  dcb.fOutxCtsFlow = FALSE;
  dcb.fOutxDsrFlow = FALSE;
  dcb.fDtrControl = DTR_CONTROL_DISABLE;
  dcb.fRtsControl = RTS_CONTROL_DISABLE;
  dcb.fOutX = FALSE;
  dcb.fInX = FALSE;
  if (!::SetCommState(h, &dcb)) {
    err_out = "SetCommState failed: " + format_win32_error(::GetLastError());
    close();
    return false;
  }

  COMMTIMEOUTS timeouts {};
  timeouts.ReadIntervalTimeout = MAXDWORD;
  timeouts.ReadTotalTimeoutMultiplier = MAXDWORD;
  timeouts.ReadTotalTimeoutConstant = 10;
  timeouts.WriteTotalTimeoutMultiplier = 0;
  timeouts.WriteTotalTimeoutConstant = 20;
  if (!::SetCommTimeouts(h, &timeouts)) {
    err_out = "SetCommTimeouts failed: " + format_win32_error(::GetLastError());
    close();
    return false;
  }

  ::PurgeComm(h, PURGE_RXCLEAR | PURGE_TXCLEAR);
  reset_parser();
  return true;
#else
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
#endif
}

void SerialTransport::close()
{
#ifdef _WIN32
  if (is_open()) {
    HANDLE h = static_cast<HANDLE>(handle_);
    ::CancelIoEx(h, nullptr);
    ::CloseHandle(h);
    handle_ = nullptr;
  }
  if (rx_event_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(rx_event_));
    rx_event_ = nullptr;
  }
  if (tx_event_ != nullptr) {
    ::CloseHandle(static_cast<HANDLE>(tx_event_));
    tx_event_ = nullptr;
  }
#else
  if (fd_ >= 0) {
    ::close(fd_);
    fd_ = -1;
  }
#endif
  reset_parser();
}

void SerialTransport::flush_input()
{
#ifdef _WIN32
  if (is_open()) {
    ::PurgeComm(static_cast<HANDLE>(handle_), PURGE_RXCLEAR);
  }
#else
  if (fd_ >= 0) {
    ::tcflush(fd_, TCIFLUSH);
  }
#endif
  reset_parser();
}

bool SerialTransport::write_all(const uint8_t * data, size_t len, std::string & err_out)
{
#ifdef _WIN32
  if (!is_open()) {
    err_out = "Serial port not open";
    return false;
  }
  HANDLE h = static_cast<HANDLE>(handle_);
  HANDLE ev = static_cast<HANDLE>(tx_event_);
  size_t written = 0;
  while (written < len) {
    OVERLAPPED ov {};
    ov.hEvent = ev;
    ::ResetEvent(ev);
    DWORD n = 0;
    if (!::WriteFile(h, data + written, static_cast<DWORD>(len - written), &n, &ov)) {
      const DWORD err = ::GetLastError();
      if (err != ERROR_IO_PENDING) {
        err_out = "Serial write failed: " + format_win32_error(err);
        return false;
      }
      const DWORD w = ::WaitForSingleObject(ev, 20);
      if (w == WAIT_TIMEOUT) {
        ::CancelIoEx(h, &ov);
        ::GetOverlappedResult(h, &ov, &n, TRUE);
        if (n == 0) {
          err_out = "Serial write timeout";
          return false;
        }
      } else if (w == WAIT_OBJECT_0) {
        if (!::GetOverlappedResult(h, &ov, &n, FALSE)) {
          err_out = "Serial write failed: " + format_win32_error(::GetLastError());
          return false;
        }
      } else {
        ::CancelIoEx(h, &ov);
        err_out = "Serial write wait failed";
        return false;
      }
    }
    if (n == 0) {
      err_out = "Serial write timeout";
      return false;
    }
    written += static_cast<size_t>(n);
  }
  return true;
#else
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
#endif
}

int SerialTransport::read_frame(
  uint8_t * out_buf, size_t max_len, uint8_t & msg_type_out, size_t & frame_len_out,
  int timeout_ms, uint64_t & crc_error_count, std::string & err_out)
{
#ifdef _WIN32
  if (!is_open()) {
    err_out = "Serial port not open";
    return -1;
  }
  if (chunk_pos_ >= chunk_len_) {
    HANDLE h = static_cast<HANDLE>(handle_);
    HANDLE ev = static_cast<HANDLE>(rx_event_);
    OVERLAPPED ov {};
    ov.hEvent = ev;
    ::ResetEvent(ev);

    DWORD n = 0;
    if (!::ReadFile(h, chunk_buf_, static_cast<DWORD>(sizeof(chunk_buf_)), &n, &ov)) {
      const DWORD err = ::GetLastError();
      if (err == ERROR_OPERATION_ABORTED) {
        return 0;
      }
      if (err != ERROR_IO_PENDING) {
        err_out = "Serial read failed: " + format_win32_error(err);
        return -1;
      }
      const DWORD wait_ms = (timeout_ms > 0) ? static_cast<DWORD>(timeout_ms) : 1U;
      const DWORD w = ::WaitForSingleObject(ev, wait_ms);
      if (w == WAIT_TIMEOUT) {
        ::CancelIoEx(h, &ov);
        if (!::GetOverlappedResult(h, &ov, &n, TRUE)) {
          const DWORD rerr = ::GetLastError();
          if (rerr == ERROR_OPERATION_ABORTED) {
            return 0;
          }
          err_out = "Serial read failed: " + format_win32_error(rerr);
          return -1;
        }
      } else if (w == WAIT_OBJECT_0) {
        if (!::GetOverlappedResult(h, &ov, &n, FALSE)) {
          const DWORD rerr = ::GetLastError();
          if (rerr == ERROR_OPERATION_ABORTED) {
            return 0;
          }
          err_out = "Serial read failed: " + format_win32_error(rerr);
          return -1;
        }
      } else {
        ::CancelIoEx(h, &ov);
        return 0;
      }
    }
    if (n == 0) {
      return 0;
    }
    chunk_pos_ = 0;
    chunk_len_ = static_cast<size_t>(n);
  }
#else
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
#endif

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
